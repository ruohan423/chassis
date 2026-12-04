#include "world_heading.h"

#include <math.h>

#include "angle.h"
#include "can_commun.h"
#include "chassis.h"
#include "cmsis_os2.h"
#include "pid.h"
#include "uart_commun.h"
#include "world_heading_config.h"

#define IMU_HISTORY_CAPACITY     (WORLD_HEADING_HISTORY_MS + 4U)
#define IMU_HISTORY_MAX_SPAN_MS  10U  /* IMU 1 kHz 历史相邻样本允许的最大间隔，防止异常卡顿后跨大段插值。 */

_Static_assert(WORLD_HEADING_HISTORY_MS > 0U, "航向历史窗口时长须大于 0");
_Static_assert(WORLD_HEADING_HISTORY_MS >= WORLD_HEADING_MAX_AGE_MS, "历史窗口时长须不小于融合允许的最大雷达年龄");
_Static_assert(WORLD_HEADING_TAU_S > 0.0f, "互补滤波时间常数须大于 0");
_Static_assert(IMU_HISTORY_CAPACITY <= 255U, "IMU 历史容量须适合 uint8 索引");

typedef struct
{
    uint32_t tick;
    float yaw_rad;
    bool valid;
} imu_history_sample_t;

/* 历史缓存与内部状态均位于默认主 SRAM .bss，仅 CPU 访问，不用于 DMA、不占任务栈。 */
static imu_history_sample_t imu_history[IMU_HISTORY_CAPACITY];
static uint8_t imu_history_head;
static uint8_t imu_history_count;
static can_commun_gimbal_sample_t gimbal_history_copy[CAN_COMMUN_GIMBAL_HISTORY_CAPACITY];

static bool nav_online_flag;
static bool prev_imu_valid;
static float prev_imu_yaw_rad;
static uint32_t prev_imu_tick;

static bool aligned;
static bool radar_active;
static float bias_b_b_rad;
static bool static_timing;
static uint32_t static_start_tick;
static bool has_accepted_radar;
static uint32_t last_accepted_timestamp;
static uint32_t last_radar_ok_tick;
static uint32_t last_consumed_radar_seq;

static bool interpolate_imu_history(uint32_t target_tick, float *out_yaw_rad);
static bool gimbal_sample_is_valid(const can_commun_gimbal_sample_t *samples, uint8_t index);
static bool interpolate_gimbal_history(uint32_t target_tick, float *out_theta_bg_rad);

void world_heading_set_nav_online(bool nav_online)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    nav_online_flag = nav_online;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
}

void world_heading_update(uint32_t now_tick, float raw_imu_yaw_rad, float yaw_rate_rad_s,
                          bool raw_imu_valid, world_heading_snapshot_t *snapshot)
{
    bool imu_valid = raw_imu_valid && isfinite(raw_imu_yaw_rad) && isfinite(yaw_rate_rad_s);
    float imu_yaw = imu_valid ? angle_wrap(raw_imu_yaw_rad) : 0.0f;

    /* VQF 跳变/复位检测：相邻 1 kHz 样本角差超物理上限时清零世界系偏置并标记本周期无效。 */
    if (imu_valid && prev_imu_valid)
    {
        const uint32_t dt_ms = now_tick - prev_imu_tick;
        if (dt_ms <= WORLD_HEADING_HISTORY_MS)
        {
            const float dt_s = (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f;
            const float max_delta = WORLD_HEADING_MAX_IMU_RATE_RAD_S * dt_s + WORLD_HEADING_IMU_JUMP_MARGIN_RAD;
            if (fabsf(angle_diff(imu_yaw, prev_imu_yaw_rad)) > max_delta)
            {
                imu_valid = false;
                /* 保留跳变后的基线供下一拍恢复本地 IMU，并清空旧历史防止跨跳变插值。 */
                prev_imu_yaw_rad = imu_yaw;
                prev_imu_tick = now_tick;
                imu_history_count = 0U;
            }
        }
    }

    if (imu_valid)
    {
        prev_imu_valid = true;
        prev_imu_yaw_rad = imu_yaw;
        prev_imu_tick = now_tick;

        imu_history[imu_history_head].tick = now_tick;
        imu_history[imu_history_head].yaw_rad = imu_yaw;
        imu_history[imu_history_head].valid = true;
        imu_history_head = (uint8_t)((imu_history_head + 1U) % IMU_HISTORY_CAPACITY);
        if (imu_history_count < IMU_HISTORY_CAPACITY)
        {
            imu_history_count++;
        }
    }
    else
    {
        if (!raw_imu_valid || !isfinite(raw_imu_yaw_rad) || !isfinite(yaw_rate_rad_s))
        {
            prev_imu_valid = false;
            imu_history_count = 0U;
        }
        imu_yaw = 0.0f;
    }

    /* 模式仲裁：仅 CHASSIS_AUTO 且导航控制在线时激活世界系标定与滤波，其余模式直接复位并跳过插值/滤波。 */
    bool nav_world_active = false;
    const int32_t previous_lock = osKernelLock();
    if (previous_lock >= 0)
    {
        nav_world_active = (actChassis == CHASSIS_AUTO) && nav_online_flag;
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
    }

    if (!nav_world_active || !imu_valid)
    {
        aligned = false;
        radar_active = false;
        bias_b_b_rad = 0.0f;
        static_timing = false;
        has_accepted_radar = false;

        snapshot->tick = now_tick;
        snapshot->imu_yaw_rad = imu_yaw;
        snapshot->world_yaw_rad = imu_yaw;
        snapshot->yaw_rate_rad_s = imu_valid ? yaw_rate_rad_s : 0.0f;
        snapshot->imu_valid = imu_valid;
        snapshot->aligned = false;
        snapshot->radar_active = false;
        return;
    }

    /* 自动导航未对齐期间维护底盘准静态计时，防止瞬时角速度过零触发误对齐。 */
    bool quasi_static_ready = false;
    if (!aligned)
    {
        if (fabsf(yaw_rate_rad_s) <= WORLD_HEADING_ALIGN_RATE_RAD_S)
        {
            if (!static_timing)
            {
                static_start_tick = now_tick;
                static_timing = true;
            }
            quasi_static_ready = (now_tick - static_start_tick >= WORLD_HEADING_ALIGN_STATIC_MS);
        }
        else
        {
            static_timing = false;
        }
    }
    else if (radar_active && (now_tick - last_radar_ok_tick > WORLD_HEADING_RADAR_TIMEOUT_MS))
    {
        /* 保持自动导航期间雷达短时失效只退回 W 系 IMU-only，保留 b_B 与 aligned，不跳回本地系。 */
        radar_active = false;
    }

    /* 消费导航雷达观测单槽；按写序号去重，每个 0x1004 仅处理一次。 */
    uart_radar_obs_t radar_obs;
    if (uart_read_radar_obs(&radar_obs) && radar_obs.seq != last_consumed_radar_seq)
    {
        last_consumed_radar_seq = radar_obs.seq;
        const bool radar_calibrated = WORLD_HEADING_RADAR_CALIBRATED != 0U;
        const uint32_t age_ms = now_tick - radar_obs.timestamp;
        const bool monotonic_ok = !has_accepted_radar
            || ((int32_t)(radar_obs.timestamp - last_accepted_timestamp) > 0);
        const bool rate_ok = aligned
            ? (fabsf(yaw_rate_rad_s) <= WORLD_HEADING_CORR_RATE_GATE_RAD_S)
            : quasi_static_ready;

        if (radar_calibrated && radar_obs.valid && isfinite(radar_obs.yaw_rad)
            && age_ms <= WORLD_HEADING_MAX_AGE_MS && monotonic_ok && rate_ok)
        {
            float psi_ib_tr;
            float theta_bg_tr;
            if (interpolate_imu_history(radar_obs.timestamp, &psi_ib_tr)
                && interpolate_gimbal_history(radar_obs.timestamp, &theta_bg_tr))
            {
                const float r_rad = angle_wrap(radar_obs.yaw_rad);
                const float psi_wb_radar = angle_wrap(r_rad - theta_bg_tr - WORLD_HEADING_RADAR_OFFSET_RAD);

                if (!aligned)
                {
                    bias_b_b_rad = angle_diff(psi_wb_radar, psi_ib_tr);
                    aligned = true;
                    radar_active = true;
                    has_accepted_radar = true;
                    last_accepted_timestamp = radar_obs.timestamp;
                    last_radar_ok_tick = now_tick;
                }
                else
                {
                    const float psi_pred = angle_wrap(psi_ib_tr + bias_b_b_rad);
                    const float residual = angle_diff(psi_wb_radar, psi_pred);
                    if (fabsf(residual) <= WORLD_HEADING_RESIDUAL_GATE_RAD)
                    {
                        const float dt_s = (float)(radar_obs.timestamp - last_accepted_timestamp) * 0.001f;
                        const float gain = 1.0f - expf(-dt_s / WORLD_HEADING_TAU_S);
                        const float correction = float_constrain(gain * residual,
                            -WORLD_HEADING_MAX_CORRECTION_RAD, WORLD_HEADING_MAX_CORRECTION_RAD);
                        bias_b_b_rad = angle_wrap(bias_b_b_rad + correction);
                        last_accepted_timestamp = radar_obs.timestamp;
                        last_radar_ok_tick = now_tick;
                        radar_active = true;
                    }
                }
            }
        }
    }

    snapshot->tick = now_tick;
    snapshot->imu_yaw_rad = imu_yaw;
    snapshot->world_yaw_rad = aligned ? angle_wrap(imu_yaw + bias_b_b_rad) : imu_yaw;
    snapshot->yaw_rate_rad_s = yaw_rate_rad_s;
    snapshot->imu_valid = true;
    snapshot->aligned = aligned;
    snapshot->radar_active = radar_active;
}

static bool interpolate_imu_history(uint32_t target_tick, float *out_yaw_rad)
{
    if (imu_history_count == 0U)
    {
        return false;
    }

    const uint8_t oldest_idx = (uint8_t)((imu_history_head + IMU_HISTORY_CAPACITY - imu_history_count)
        % IMU_HISTORY_CAPACITY);
    const uint8_t newest_idx = (uint8_t)((imu_history_head + IMU_HISTORY_CAPACITY - 1U)
        % IMU_HISTORY_CAPACITY);
    if ((int32_t)(target_tick - imu_history[oldest_idx].tick) < 0
        || (int32_t)(imu_history[newest_idx].tick - target_tick) < 0)
    {
        return false;
    }

    for (uint8_t step = 0U; step < imu_history_count; step++)
    {
        const uint8_t cur_idx = (uint8_t)((imu_history_head + IMU_HISTORY_CAPACITY - 1U - step)
            % IMU_HISTORY_CAPACITY);
        const imu_history_sample_t *cur = &imu_history[cur_idx];
        const int32_t diff = (int32_t)(cur->tick - target_tick);
        if (diff == 0)
        {
            if (!cur->valid)
            {
                return false;
            }
            *out_yaw_rad = cur->yaw_rad;
            return true;
        }
        if (diff < 0)
        {
            const uint8_t next_idx = (uint8_t)((cur_idx + 1U) % IMU_HISTORY_CAPACITY);
            const imu_history_sample_t *next = &imu_history[next_idx];
            if (!cur->valid || !next->valid)
            {
                return false;
            }
            const uint32_t span = next->tick - cur->tick;
            if (span == 0U || span > IMU_HISTORY_MAX_SPAN_MS)
            {
                return false;
            }
            const float lambda = (float)(target_tick - cur->tick) / (float)span;
            *out_yaw_rad = angle_interp(cur->yaw_rad, next->yaw_rad, lambda);
            return true;
        }
    }
    return false;
}

static bool gimbal_sample_is_valid(const can_commun_gimbal_sample_t *samples, uint8_t index)
{
    if (!samples[index].angle_valid)
    {
        return false;
    }

    /* 首帧及超时恢复后的首帧不做前序差分；存在未超时前序有效样本时按物理角速度上限拒绝跳变。 */
    if (index > 0U && samples[index - 1U].angle_valid)
    {
        const uint32_t dt_ms = samples[index].tick - samples[index - 1U].tick;
        if ((int32_t)dt_ms < 0)
        {
            return false;
        }
        if (dt_ms <= CAN_COMMUN_GIMBAL_TIMEOUT_MS)
        {
            const float dt_s = (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f;
            const float max_step = WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S * dt_s
                + WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD;
            const float step = fabsf(angle_diff(angle_wrap(samples[index].theta_bg_rad),
                angle_wrap(samples[index - 1U].theta_bg_rad)));
            if (step > max_step)
            {
                return false;
            }
        }
    }
    return true;
}

static bool interpolate_gimbal_history(uint32_t target_tick, float *out_theta_bg_rad)
{
    uint32_t gimbal_now_tick;
    const uint8_t count = can_commun_read_gimbal_history(gimbal_history_copy,
        CAN_COMMUN_GIMBAL_HISTORY_CAPACITY, &gimbal_now_tick);
    if (count == 0U)
    {
        return false;
    }

    const uint8_t last = (uint8_t)(count - 1U);
    if (gimbal_now_tick - gimbal_history_copy[last].tick > CAN_COMMUN_GIMBAL_TIMEOUT_MS
        || !gimbal_sample_is_valid(gimbal_history_copy, last))
    {
        return false;
    }
    if ((int32_t)(target_tick - gimbal_history_copy[0].tick) < 0)
    {
        return false;
    }

    /* 雷达延迟小于单个 0x301 周期时，允许在最大插值年龄内采用最新有效样本，避免误拒低延迟观测。 */
    if ((int32_t)(target_tick - gimbal_history_copy[last].tick) >= 0)
    {
        if (target_tick - gimbal_history_copy[last].tick > WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS)
        {
            return false;
        }
        *out_theta_bg_rad = angle_wrap(gimbal_history_copy[last].theta_bg_rad);
        return true;
    }

    for (uint8_t i = last; i > 0U; i--)
    {
        const uint8_t prev = (uint8_t)(i - 1U);
        if ((int32_t)(gimbal_history_copy[prev].tick - target_tick) <= 0)
        {
            if (!gimbal_sample_is_valid(gimbal_history_copy, prev)
                || !gimbal_sample_is_valid(gimbal_history_copy, i))
            {
                return false;
            }
            const uint32_t span = gimbal_history_copy[i].tick - gimbal_history_copy[prev].tick;
            if (span > CAN_COMMUN_GIMBAL_TIMEOUT_MS)
            {
                return false;
            }
            const uint32_t dist_prev = target_tick - gimbal_history_copy[prev].tick;
            const uint32_t dist_next = gimbal_history_copy[i].tick - target_tick;
            const uint32_t nearest = dist_prev < dist_next ? dist_prev : dist_next;
            if (nearest > WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS)
            {
                return false;
            }
            const float a = angle_wrap(gimbal_history_copy[prev].theta_bg_rad);
            const float b = angle_wrap(gimbal_history_copy[i].theta_bg_rad);
            *out_theta_bg_rad = (span == 0U) ? b : angle_interp(a, b, (float)dist_prev / (float)span);
            return true;
        }
    }
    return false;
}
