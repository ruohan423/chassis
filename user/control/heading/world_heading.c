#include "world_heading.h"

#include <math.h>

#include "angle.h"
#include "can_commun.h"
#include "chassis.h"
#include "cmsis_os2.h"
#include "uart_commun.h"
#include "world_heading_config.h"

_Static_assert(IMU_SAMPLE_TIMEOUT_MS > 0U, "本地 IMU 样本超时门限须大于 0");
_Static_assert(WORLD_HEADING_RADAR_TIMEOUT_MS > 0U, "世界航向雷达超时门限须大于 0");
_Static_assert(WORLD_HEADING_MAX_AGE_MS > 0U, "雷达最大观测年龄门限须大于 0");
_Static_assert(WORLD_HEADING_GIMBAL_EXTRAP_MIN_SPAN_MS > 0U, "云台外推最小帧间隔须大于 0");
_Static_assert(WORLD_HEADING_GIMBAL_EXTRAP_MIN_SPAN_MS <= WORLD_HEADING_GIMBAL_EXTRAP_MAX_SPAN_MS,
               "云台外推最小帧间隔须不大于最大帧间隔");
_Static_assert(WORLD_HEADING_GIMBAL_EXTRAP_MAX_MS <= CAN_COMMUN_GIMBAL_TIMEOUT_MS,
               "云台外推时长上限须不超过云台链路超时");
_Static_assert(CAN_COMMUN_GIMBAL_HISTORY_CAPACITY >= 2U, "云台历史容量须至少为 2 以支持两帧外推");

imu_data_t imu_data;
world_heading_t world_heading_data;

static bool nav_online_state;
static bool prev_imu_valid;
static float prev_imu_yaw;
static uint32_t prev_imu_tick;

static bool has_accepted_radar;
static uint32_t last_accepted_tick;
static uint32_t last_radar_seq;
static bool has_radar_yaw;
static float last_radar_yaw_rad;
static uint32_t last_radar_rx_tick;

static void update_radar_observation(uint32_t now_tick);
static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur);
static bool read_latest_gimbal_angle(float *out_theta_bg);

bool imu_is_fresh(uint32_t now_tick)
{
    return imu_data.valid && now_tick - imu_data.tick < IMU_SAMPLE_TIMEOUT_MS;
}

bool world_heading_is_fresh(uint32_t now_tick)
{
    return world_heading_data.aligned && now_tick - world_heading_data.tick < WORLD_HEADING_RADAR_TIMEOUT_MS;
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
    }
    else
    {
        const uint32_t dt_ms = now_tick - prev_imu_tick;
        const float max_delta = WORLD_HEADING_MAX_IMU_RATE_RAD_S * (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f
            + WORLD_HEADING_IMU_JUMP_MARGIN_RAD;

        if (prev_imu_valid && dt_ms <= IMU_SAMPLE_TIMEOUT_MS
            && fabsf(angle_diff(imu_yaw, prev_imu_yaw)) > max_delta)
        {
            /* 本地 IMU 异常跳变：仅令本地姿态当拍无效，不影响自动导航世界系输出。 */
            imu_valid = false;
        }
        else
        {
            prev_imu_valid = true;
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

    bool out_aligned = false;
    float out_world_yaw = 0.0f;
    if (!nav_world_active)
    {
        has_accepted_radar = false;
        has_radar_yaw = false;
        last_radar_yaw_rad = 0.0f;
    }
    else
    {
        update_radar_observation(now_tick);
        if (has_radar_yaw && now_tick - last_radar_rx_tick < WORLD_HEADING_RADAR_TIMEOUT_MS)
        {
            float theta_bg_now;
            if (read_latest_gimbal_angle(&theta_bg_now))
            {
                out_aligned = true;
                out_world_yaw = angle_wrap(last_radar_yaw_rad - theta_bg_now - WORLD_HEADING_RADAR_OFFSET_RAD);
            }
        }
    }

    const int32_t publish_lock = osKernelLock();
    if (publish_lock >= 0)
    {
        /* 最终校验结果、样本时刻和世界系结果一次交接，消费者不读取校验前的姿态。 */
        imu_data.yaw_rad = imu_valid ? imu_yaw : 0.0f;
        imu_data.yaw_rate = imu_valid ? yaw_rate : 0.0f;
        imu_data.tick = now_tick;
        imu_data.valid = imu_valid;
        world_heading_data.world_yaw_rad = out_aligned ? out_world_yaw : 0.0f;
        world_heading_data.tick = now_tick;
        world_heading_data.aligned = out_aligned;
        if (publish_lock == 0)
        {
            (void)osKernelRestoreLock(publish_lock);
        }
    }
}

static void update_radar_observation(uint32_t now_tick)
{
    uart_radar_obs_t obs;
    if (!uart_read_radar(&obs) || obs.seq == last_radar_seq)
    {
        return;
    }
    last_radar_seq = obs.seq;

    if (!obs.valid || !isfinite(obs.yaw_rad)
        || now_tick - obs.timestamp > WORLD_HEADING_MAX_AGE_MS
        || (has_accepted_radar && (int32_t)(obs.timestamp - last_accepted_tick) <= 0))
    {
        return;
    }

    has_accepted_radar = true;
    last_accepted_tick = obs.timestamp;
    has_radar_yaw = true;
    last_radar_yaw_rad = angle_wrap(obs.yaw_rad);
    last_radar_rx_tick = now_tick;
}

static bool gimbal_step_ok(const gimbal_sample_t *prev, const gimbal_sample_t *cur)
{
    const uint32_t dt_ms = cur->tick - prev->tick;
    if (!prev->angle_valid || !isfinite(prev->theta_bg_rad) || dt_ms > CAN_COMMUN_GIMBAL_TIMEOUT_MS)
    {
        return true;
    }

    const float max_step = WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S * (float)(dt_ms > 0U ? dt_ms : 1U) * 0.001f
        + WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD;
    return fabsf(angle_diff(cur->theta_bg_rad, prev->theta_bg_rad)) <= max_step;
}

static bool read_latest_gimbal_angle(float *out_theta_bg)
{
    gimbal_sample_t recent[2];
    uint32_t gimbal_now_tick;
    const uint8_t count = can_read_history(recent, 2U, &gimbal_now_tick);
    if (count == 0U)
    {
        return false;
    }

    const gimbal_sample_t *newest = &recent[count - 1U];
    if (gimbal_now_tick - newest->tick > CAN_COMMUN_GIMBAL_TIMEOUT_MS
        || !newest->angle_valid || !isfinite(newest->theta_bg_rad)
        || (count > 1U && !gimbal_step_ok(&recent[0], newest)))
    {
        return false;
    }

    float theta_bg = angle_wrap(newest->theta_bg_rad);
    if (count == 2U)
    {
        const gimbal_sample_t *prev = &recent[0];
        const uint32_t span_ms = newest->tick - prev->tick;
        const uint32_t age_ms = gimbal_now_tick - newest->tick;
        if (prev->angle_valid && isfinite(prev->theta_bg_rad)
            && span_ms >= WORLD_HEADING_GIMBAL_EXTRAP_MIN_SPAN_MS
            && span_ms <= WORLD_HEADING_GIMBAL_EXTRAP_MAX_SPAN_MS
            && age_ms > 0U)
        {
            const uint32_t dt_extrap_ms = age_ms <= WORLD_HEADING_GIMBAL_EXTRAP_MAX_MS
                ? age_ms : WORLD_HEADING_GIMBAL_EXTRAP_MAX_MS;
            float omega_bg = angle_diff(newest->theta_bg_rad, prev->theta_bg_rad) / ((float)span_ms * 0.001f);
            if (omega_bg > WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S)
            {
                omega_bg = WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S;
            }
            else if (omega_bg < -WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S)
            {
                omega_bg = -WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S;
            }
            theta_bg = angle_wrap(theta_bg + omega_bg * ((float)dt_extrap_ms * 0.001f));
        }
    }

    *out_theta_bg = theta_bg;
    return true;
}
