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
#define IMU_HISTORY_MAX_SPAN_MS  20U  /* IMU 1 kHz 历史相邻样本最大间隔，容忍短时抢占同时防跨大段插值。 */

_Static_assert(WORLD_HEADING_HISTORY_MS > 0U, "航向历史窗口时长须大于 0");
_Static_assert(WORLD_HEADING_HISTORY_MS >= WORLD_HEADING_MAX_AGE_MS, "历史窗口时长须不小于融合允许的最大雷达年龄");
_Static_assert(CAN_COMMUN_GIMBAL_TIMEOUT_MS <= WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS * 2U,
               "云台相邻样本超时须不超过最大插值年龄的两倍");
_Static_assert(WORLD_HEADING_TAU_S > 0.0f, "互补滤波时间常数须大于 0");
_Static_assert(IMU_HISTORY_CAPACITY <= 255U, "IMU 历史容量须适合 uint8 索引");

typedef struct
{
    uint32_t tick;
    float yaw_rad;
} imu_history_sample_t;

imu_data_t imu_data;
world_heading_t world_heading_data;

static imu_history_sample_t imu_history[IMU_HISTORY_CAPACITY];
static uint8_t imu_history_head;
static uint8_t imu_history_count;
static gimbal_sample_t gimbal_history_copy[CAN_COMMUN_GIMBAL_HISTORY_CAPACITY];

static bool nav_online_state;
static bool prev_imu_valid;
static float prev_imu_yaw;
static uint32_t prev_imu_tick;

static bool aligned;
static float yaw_offset_rad;
static bool static_timing;
static uint32_t static_start_tick;
static bool has_accepted_radar;
static uint32_t last_accepted_tick;
static uint32_t last_radar_seq;

static void fuse_radar_observation(uint32_t now_tick, float yaw_rate, bool align_ready);
static bool interpolate_imu_history(uint32_t target_tick, float *out_yaw_rad);
static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur);
static bool interpolate_gimbal_history(uint32_t target_tick, float *out_theta_bg);

bool imu_is_fresh(uint32_t now_tick)
{
    return imu_data.valid && now_tick - imu_data.tick < IMU_SAMPLE_TIMEOUT_MS;
}

void world_heading_nav(bool nav_online)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    nav_online_state = nav_online;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
}

void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick)
{
    bool imu_valid = isfinite(raw_yaw_rad) && isfinite(yaw_rate);
    const float imu_yaw = imu_valid ? angle_wrap(raw_yaw_rad) : 0.0f;

    if (!imu_valid)
    {
        prev_imu_valid = false;
        imu_history_count = 0U;
    }
    else
    {
        const uint32_t dt_ms = now_tick - prev_imu_tick;
        const float max_delta = WORLD_HEADING_MAX_IMU_RATE_RAD_S * (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f
            + WORLD_HEADING_IMU_JUMP_MARGIN_RAD;

        if (prev_imu_valid && dt_ms <= WORLD_HEADING_HISTORY_MS
            && fabsf(angle_diff(imu_yaw, prev_imu_yaw)) > max_delta)
        {
            /* 异常跳变：本拍按无效处理并清空旧历史，保留新基线供下拍恢复。 */
            imu_valid = false;
            imu_history_count = 0U;
        }
        else
        {
            prev_imu_valid = true;
            imu_history[imu_history_head].tick = now_tick;
            imu_history[imu_history_head].yaw_rad = imu_yaw;
            imu_history_head = (uint8_t)((imu_history_head + 1U) % IMU_HISTORY_CAPACITY);
            if (imu_history_count < IMU_HISTORY_CAPACITY)
            {
                imu_history_count++;
            }
        }
        prev_imu_yaw = imu_yaw;
        prev_imu_tick = now_tick;
    }

    bool nav_world_active = false;
    const int32_t previous_lock = osKernelLock();
    if (previous_lock >= 0)
    {
        nav_world_active = (actChassis == CHASSIS_AUTO) && nav_online_state;
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
    }

    if (!nav_world_active || !imu_valid)
    {
        aligned = false;
        yaw_offset_rad = 0.0f;
        static_timing = false;
        has_accepted_radar = false;
    }
    else
    {
        bool align_ready = false;
        if (!aligned)
        {
            if (fabsf(yaw_rate) <= WORLD_HEADING_ALIGN_RATE_RAD_S)
            {
                if (!static_timing)
                {
                    static_start_tick = now_tick;
                    static_timing = true;
                }
                align_ready = (now_tick - static_start_tick >= WORLD_HEADING_ALIGN_STATIC_MS);
            }
            else
            {
                static_timing = false;
            }
        }
        fuse_radar_observation(now_tick, yaw_rate, align_ready);
    }

    const float out_world_yaw = aligned ? angle_wrap(imu_yaw + yaw_offset_rad) : 0.0f;
    const int32_t publish_lock = osKernelLock();
    if (publish_lock >= 0)
    {
        /* 最终校验结果、样本时刻和世界系结果一次交接，消费者不读取校验前的姿态。 */
        imu_data.yaw_rad = imu_valid ? imu_yaw : 0.0f;
        imu_data.yaw_rate = imu_valid ? yaw_rate : 0.0f;
        imu_data.tick = now_tick;
        imu_data.valid = imu_valid;
        world_heading_data.world_yaw_rad = out_world_yaw;
        world_heading_data.aligned = aligned;
        if (publish_lock == 0)
        {
            (void)osKernelRestoreLock(publish_lock);
        }
    }
}

static void fuse_radar_observation(uint32_t now_tick, float yaw_rate, bool align_ready)
{
    uart_radar_obs_t obs;
    if (!uart_read_radar(&obs) || obs.seq == last_radar_seq)
    {
        return;
    }
    last_radar_seq = obs.seq;

    if (!obs.valid || now_tick - obs.timestamp > WORLD_HEADING_MAX_AGE_MS
        || (has_accepted_radar && (int32_t)(obs.timestamp - last_accepted_tick) <= 0)
        || (aligned ? (fabsf(yaw_rate) > WORLD_HEADING_CORR_RATE_GATE_RAD_S) : !align_ready))
    {
        return;
    }

    float psi_ib;
    float theta_bg;
    if (!interpolate_imu_history(obs.timestamp, &psi_ib) || !interpolate_gimbal_history(obs.timestamp, &theta_bg))
    {
        return;
    }

    const float psi_wb_radar = angle_wrap(angle_wrap(obs.yaw_rad) - theta_bg - WORLD_HEADING_RADAR_OFFSET_RAD);
    if (!aligned)
    {
        yaw_offset_rad = angle_diff(psi_wb_radar, psi_ib);
        aligned = true;
        has_accepted_radar = true;
        last_accepted_tick = obs.timestamp;
        return;
    }

    const float residual = angle_diff(psi_wb_radar, angle_wrap(psi_ib + yaw_offset_rad));
    if (fabsf(residual) > WORLD_HEADING_RESIDUAL_GATE_RAD)
    {
        return;
    }

    const float dt_s = (float)(obs.timestamp - last_accepted_tick) * 0.001f;
    const float gain = 1.0f - expf(-dt_s / WORLD_HEADING_TAU_S);
    yaw_offset_rad = angle_wrap(yaw_offset_rad + float_constrain(gain * residual,
        -WORLD_HEADING_MAX_CORRECTION_RAD, WORLD_HEADING_MAX_CORRECTION_RAD));
    last_accepted_tick = obs.timestamp;
}

static bool interpolate_imu_history(uint32_t target_tick, float *out_yaw_rad)
{
    if (imu_history_count == 0U)
    {
        return false;
    }

    const uint8_t oldest = (uint8_t)((imu_history_head + IMU_HISTORY_CAPACITY - imu_history_count) % IMU_HISTORY_CAPACITY);
    const uint8_t newest = (uint8_t)((imu_history_head + IMU_HISTORY_CAPACITY - 1U) % IMU_HISTORY_CAPACITY);
    if ((int32_t)(target_tick - imu_history[oldest].tick) < 0 || (int32_t)(imu_history[newest].tick - target_tick) < 0)
    {
        return false;
    }

    uint8_t idx = newest;
    for (uint8_t step = 0U; step < imu_history_count; step++)
    {
        const int32_t diff = (int32_t)(imu_history[idx].tick - target_tick);
        if (diff == 0)
        {
            *out_yaw_rad = imu_history[idx].yaw_rad;
            return true;
        }
        if (diff < 0)
        {
            const uint8_t next = (uint8_t)((idx + 1U) % IMU_HISTORY_CAPACITY);
            const uint32_t span = imu_history[next].tick - imu_history[idx].tick;
            if (span == 0U || span > IMU_HISTORY_MAX_SPAN_MS)
            {
                return false;
            }
            *out_yaw_rad = angle_interp(imu_history[idx].yaw_rad, imu_history[next].yaw_rad,
                (float)(target_tick - imu_history[idx].tick) / (float)span);
            return true;
        }
        idx = (idx == 0U) ? (uint8_t)(IMU_HISTORY_CAPACITY - 1U) : (uint8_t)(idx - 1U);
    }
    return false;
}

static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur)
{
    const uint32_t dt_ms = cur->tick - prev->tick;
    if (!prev->angle_valid || dt_ms > CAN_COMMUN_GIMBAL_TIMEOUT_MS)
    {
        return true;
    }

    const float max_step = WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S * (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f
        + WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD;
    return fabsf(angle_diff(cur->theta_bg_rad, prev->theta_bg_rad)) <= max_step;
}

static bool interpolate_gimbal_history(uint32_t target_tick, float *out_theta_bg)
{
    uint32_t gimbal_now_tick;
    const uint8_t count = can_read_history(gimbal_history_copy,
        CAN_COMMUN_GIMBAL_HISTORY_CAPACITY, &gimbal_now_tick);
    if (count == 0U)
    {
        return false;
    }

    const uint8_t last = (uint8_t)(count - 1U);
    const gimbal_sample_t *newest = &gimbal_history_copy[last];
    if (gimbal_now_tick - newest->tick > CAN_COMMUN_GIMBAL_TIMEOUT_MS
        || !newest->angle_valid
        || (int32_t)(target_tick - gimbal_history_copy[0].tick) < 0)
    {
        return false;
    }

    if ((int32_t)(target_tick - newest->tick) >= 0)
    {
        if (target_tick - newest->tick > WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS
            || (last > 0U && !gimbal_step_ok(&gimbal_history_copy[last - 1U], newest)))
        {
            return false;
        }
        *out_theta_bg = angle_wrap(newest->theta_bg_rad);
        return true;
    }

    for (uint8_t i = last; i > 0U; i--)
    {
        const gimbal_sample_t *prev = &gimbal_history_copy[i - 1U];
        const gimbal_sample_t *next = &gimbal_history_copy[i];
        if ((int32_t)(prev->tick - target_tick) > 0)
        {
            continue;
        }

        const uint32_t span = next->tick - prev->tick;
        if (!prev->angle_valid || !next->angle_valid || span > CAN_COMMUN_GIMBAL_TIMEOUT_MS
            || !gimbal_step_ok(prev, next)
            || (i > 1U && !gimbal_step_ok(&gimbal_history_copy[i - 2U], prev)))
        {
            return false;
        }

        *out_theta_bg = (span == 0U)
            ? angle_wrap(next->theta_bg_rad)
            : angle_interp(prev->theta_bg_rad, next->theta_bg_rad, (float)(target_tick - prev->tick) / (float)span);
        return true;
    }
    return false;
}
