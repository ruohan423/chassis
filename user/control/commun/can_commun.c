#include "can_commun.h"

#include "angle.h"
#include "can.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "world_heading.h"
#include "judge.h"
#include "remote.h"
#include "super_capacitor.h"
#include "task.h"
#include "user_can.h"
#include "watchdog_control.h"

#include <math.h>
#include <string.h>

#define CAN_COMMUN_ANGLE_MAX_LSB      31416L
#define CAN_COMMUN_RADAR_AGE_MAX      65534U
#define CAN_COMMUN_RADAR_AGE_INVALID  0xFFFFU
#define CAN_REMOTE_ATTEMPTS          2U    /* 每次遥控通知最多尝试两次提交，新通知重新计数。 */
#define CAN_REMOTE_TX_TIMEOUT_MS     100U  /* 在途邮箱的最长保留时间，ms；沿用总线检查量级，未上板验证。 */

gimbal_data_t gimbal_data;
static gimbal_sample_t gimbal_history[CAN_COMMUN_GIMBAL_HISTORY_CAPACITY];
static uint8_t gimbal_history_head;
static uint8_t gimbal_history_count;
static user_can_tx_t remote_tx;
static bool remote_pending;
static uint8_t remote_attempts;
static uint32_t remote_tx_tick;
static uint16_t judge_robot_id;    /* CAN 发送端最近一次有效裁判来源 ID，用于己方颜色。 */
static bool judge_robot_id_valid;  /* 裁判来源有效后保持颜色，不因单项超时回退。 */
static gimbal_active_t gimbal_active;
static uint32_t gimbal_active_tick;

static void can_on_rx(CAN_HandleTypeDef *handle, const user_can_frame_t *frame)
{
    (void)handle;
    if (frame->extended)
    {
        return;
    }

    switch (frame->id)
    {
        case SUPERCAP_LEGACY_ID:
        {
            if (frame->length != SUPER_CAPACITOR_STATUS_LENGTH)
            {
                return;
            }

            supercap_mark_legacy();
            break;
        }

        case SUPER_CAPACITOR_RX_ID:
        {
            if (frame->length != SUPER_CAPACITOR_STATUS_LENGTH)
            {
                return;
            }

            supercap_update_status(frame->data);
            break;
        }

        case CAN_COMMUN_GIMBAL_FEEDBACK_ID:
        {
            if (frame->length != CAN_COMMUN_GIMBAL_FEEDBACK_LENGTH)
            {
                return;
            }

            int16_t yaw_angle;
            memcpy(&yaw_angle, &frame->data[0], sizeof(yaw_angle));
            const bool angle_valid = (frame->data[4] != 0U)
                && yaw_angle >= -CAN_COMMUN_ANGLE_MAX_LSB && yaw_angle <= CAN_COMMUN_ANGLE_MAX_LSB;
            const float yaw_angle_rad = angle_valid ? ((float)yaw_angle * CAN_COMMUN_ANGLE_LSB_RAD) : 0.0f;
            /* CAN2_RX1_IRQn 优先级为 5，等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY。 */
            const uint32_t tick = osKernelGetTickCount();
            const UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
            gimbal_data.yaw_angle_rad = yaw_angle_rad;
            /* Data[2] 为完整 Pitch_Status 枚举；Data[3]/Data[4] 为独立的 uint8 标志。 */
            gimbal_data.pitch_status = frame->data[2];
            gimbal_data.energy_mechanis_done = frame->data[3] != 0U;
            gimbal_data.angle_valid = angle_valid;
            gimbal_data.tick = tick;
            gimbal_data.online = true;

            gimbal_history[gimbal_history_head].tick = tick;
            gimbal_history[gimbal_history_head].theta_bg_rad = yaw_angle_rad;
            gimbal_history[gimbal_history_head].angle_valid = angle_valid;
            gimbal_history_head = (uint8_t)((gimbal_history_head + 1U) % CAN_COMMUN_GIMBAL_HISTORY_CAPACITY);
            if (gimbal_history_count < CAN_COMMUN_GIMBAL_HISTORY_CAPACITY)
            {
                gimbal_history_count++;
            }
            taskEXIT_CRITICAL_FROM_ISR(saved_mask);
            break;
        }

        default:
            break;
    }
}

bool can_commun_init(void)
{
    user_can_callback(&hcan2, can_on_rx);
    return user_can_start(&hcan2);
}

uint8_t can_read_history(gimbal_sample_t *samples, uint8_t capacity, uint32_t *now_tick)
{
    taskENTER_CRITICAL();
    *now_tick = osKernelGetTickCount();
    const uint8_t count = gimbal_history_count <= capacity ? gimbal_history_count : capacity;
    if (count > 0U)
    {
        const uint8_t oldest = (uint8_t)((gimbal_history_head + CAN_COMMUN_GIMBAL_HISTORY_CAPACITY - count)
            % CAN_COMMUN_GIMBAL_HISTORY_CAPACITY);
        const uint8_t first_chunk = (uint8_t)(CAN_COMMUN_GIMBAL_HISTORY_CAPACITY - oldest);
        if (count <= first_chunk)
        {
            memcpy(samples, &gimbal_history[oldest], (size_t)count * sizeof(samples[0]));
        }
        else
        {
            memcpy(samples, &gimbal_history[oldest], (size_t)first_chunk * sizeof(samples[0]));
            memcpy(&samples[first_chunk], &gimbal_history[0], (size_t)(count - first_chunk) * sizeof(samples[0]));
        }
    }
    taskEXIT_CRITICAL();
    return count;
}

void can_update_gimbal(const gimbal_active_t *active)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    gimbal_active = *active;
    gimbal_active_tick = osKernelGetTickCount();
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
}

void can_send_remote(bool updated)
{
    user_can_poll(&hcan2, &remote_tx);
    if (updated)
    {
        remote_pending = true;
        remote_attempts = 0U;
    }
    else if (remote_tx.state == USER_CAN_TX_FAILED && remote_attempts < CAN_REMOTE_ATTEMPTS)
    {
        remote_pending = true;
    }

    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }
    if (HAL_CAN_GetState(&hcan2) != HAL_CAN_STATE_LISTENING || (hcan2.Instance->ESR & CAN_ESR_BOFF) != 0U)
    {
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
        return;
    }
    const uint32_t now_tick = osKernelGetTickCount();
    const Remote *remote = &rc_data.rc;
    /* 过期时只允许 remote_clear() 已发布的中立状态，不能重放尚未清理的旧运动。 */
    const bool usable = !watchdog_is_expired(WATCH_REMOTE)
        || (remote->ch0 == RC_STICK_OFFSET && remote->ch1 == RC_STICK_OFFSET
            && remote->ch2 == RC_STICK_OFFSET && remote->ch3 == RC_STICK_OFFSET
            && remote->s1 == 1 && remote->s2 == 1);
    if (!usable)
    {
        remote_pending = false;
    }
    if (remote_tx.state == USER_CAN_TX_SUBMITTED)
    {
        if (remote_pending || !usable || now_tick - remote_tx_tick >= CAN_REMOTE_TX_TIMEOUT_MS)
        {
            /* 旧帧可能已经上总线；提出中止后须确认邮箱释放，不能让新停止被旧运动覆盖。 */
            (void)user_can_abort(&hcan2, &remote_tx);
        }
    }
    else if (remote_tx.state != USER_CAN_TX_ABORTING && remote_pending && remote_attempts < CAN_REMOTE_ATTEMPTS)
    {
        uint8_t remote_data[CAN_COMMUN_REMOTE_LENGTH];
        remote_data[0] = (uint8_t)((uint16_t)remote->ch0 & 0x07FFU);
        remote_data[1] = (uint8_t)(((uint16_t)remote->ch0 >> 8U)
            | (((uint16_t)remote->ch1 & 0x07FFU) << 3U));
        remote_data[2] = (uint8_t)((((uint16_t)remote->ch1 & 0x07FFU) >> 5U)
            | (((uint16_t)remote->ch2 & 0x07FFU) << 6U));
        remote_data[3] = (uint8_t)(((uint16_t)remote->ch2 & 0x07FFU) >> 2U);
        remote_data[4] = (uint8_t)((((uint16_t)remote->ch2 & 0x07FFU) >> 10U)
            | (((uint16_t)remote->ch3 & 0x07FFU) << 1U));
        remote_data[5] = (uint8_t)((((uint16_t)remote->ch3 & 0x07FFU) >> 7U)
            | (((uint8_t)remote->s2 & 0x03U) << 4U)
            | (((uint8_t)remote->s1 & 0x03U) << 6U));
/* 收到过有效 0x0201 后保持最后己方颜色，从未收到才用配置值。 */
        if ((judge_data.valid_mask & (1UL << JUDGE_DATA_ROBOT_STATUS)) != 0U)
        {
            judge_robot_id = judge_data.robot_status.robot_id;
            judge_robot_id_valid = true;
        }
        remote_data[6] = judge_robot_id_valid
            ? (uint8_t)((judge_robot_id == 7U) ? 0U : 1U)
            : (uint8_t)CAN_COMMUN_OFFLINE_COLOR;
        const HAL_StatusTypeDef status = user_can_submit(&hcan2, CAN_COMMUN_REMOTE_ID, remote_data, CAN_COMMUN_REMOTE_LENGTH, &remote_tx);
        /* 检查后总线仍可能异步 bus-off，离线拒绝不消耗恢复后的尝试预算。 */
        if (status != HAL_ERROR || (HAL_CAN_GetState(&hcan2) == HAL_CAN_STATE_LISTENING
            && (hcan2.Instance->ESR & CAN_ESR_BOFF) == 0U))
        {
            remote_attempts++;
        }
        if (status == HAL_OK)
        {
            remote_pending = false;
            remote_tx_tick = now_tick;
        }
        else if (remote_attempts == CAN_REMOTE_ATTEMPTS)
        {
            remote_pending = false;
            remote_tx.state = USER_CAN_TX_FAILED;
        }
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
}

void can_send_imu(void)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    const uint32_t now_tick = osKernelGetTickCount();
    if (!imu_is_fresh(now_tick))
    {
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
        /* 0x312 无姿态有效位，不补发无效或过期样本。 */
        return;
    }
    /* 0x312 恒为底盘本地去零偏偏航角速度，不发送会随时间累积漂移的本地 yaw。 */
    const float yaw_rate_rad_s = imu_data.yaw_rate;
    const bool heat_valid = judge_is_fresh(&judge_data, JUDGE_DATA_ROBOT_STATUS, now_tick)
        && judge_is_fresh(&judge_data, JUDGE_DATA_POWER_HEAT, now_tick);
    const uint16_t heat_now = heat_valid ? judge_data.power_heat.shooter_17mm_barrel_heat : 0U;
    const uint16_t heat_limit = heat_valid ? judge_data.robot_status.shooter_barrel_heat_limit : 0U;
    /* 0x0207 仅发弹时更新，按 valid_mask 判断有效性。 */
    const float bullet_mps = ((judge_data.valid_mask & (1UL << JUDGE_DATA_SHOOT)) != 0U)
        ? judge_data.shoot.initial_speed : 0.0f;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }

    uint8_t imu_frame[CAN_COMMUN_IMU_LENGTH];
    const float rate_scaled = isfinite(yaw_rate_rad_s)
        ? (yaw_rate_rad_s / CAN_COMMUN_YAW_RATE_LSB_RAD_S) : 0.0f;
    const int16_t yaw_rate = (int16_t)lroundf(fminf(fmaxf(rate_scaled, -32767.0f), 32767.0f));
    memcpy(&imu_frame[0], &yaw_rate, sizeof(yaw_rate));
    memcpy(&imu_frame[2], &heat_now, sizeof(heat_now));
    memcpy(&imu_frame[4], &heat_limit, sizeof(heat_limit));
    const float speed_scaled = bullet_mps / CAN_COMMUN_BULLET_SPEED_LSB_M_S;
    const int16_t bullet_speed = (speed_scaled > 0.0f)
        ? (int16_t)((speed_scaled < 32767.0f) ? lroundf(speed_scaled) : 32767L) : 0;
    memcpy(&imu_frame[6], &bullet_speed, sizeof(bullet_speed));
    /* 邮箱同步复制载荷；忙时丢弃本拍，下次只构造最新样本。 */
    (void)user_can_send(&hcan2, CAN_COMMUN_IMU_ID, imu_frame, CAN_COMMUN_IMU_LENGTH);
}

void can_send_gimbal(void)
{
    uint8_t active_frame[CAN_COMMUN_GIMBAL_ACTIVE_LENGTH];
    gimbal_active_t active = {0};
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    if (osKernelGetTickCount() - gimbal_active_tick <= CAN_COMMUN_GIMBAL_ACTIVE_TIMEOUT_MS)
    {
        active = gimbal_active;
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }

    const int16_t target_angle = (int16_t)lroundf(remainderf(active.gimabal_tar_angle, 6.28318530718f)
        / CAN_COMMUN_ANGLE_LSB_RAD);
    const uint16_t patrol_angle = (uint16_t)lroundf(fmaxf(0.0f,
        fminf(active.gimabal_pat_angle / CAN_COMMUN_ANGLE_LSB_RAD, 65535.0f)));
    active_frame[0] = active.pitch_cmd;
    active_frame[1] = active.gimabal_model;
    memcpy(&active_frame[2], &target_angle, sizeof(target_angle));
    memcpy(&active_frame[4], &patrol_angle, sizeof(patrol_angle));
    (void)user_can_send(&hcan2, CAN_COMMUN_GIMBAL_ACTIVE_ID, active_frame, CAN_COMMUN_GIMBAL_ACTIVE_LENGTH);
}

void can_send_radar(uint32_t timestamp, float yaw_rad, bool valid)
{
    uint8_t radar_frame[CAN_COMMUN_RADAR_LENGTH];
    int16_t yaw_1e4 = 0;
    uint16_t age_ms = CAN_COMMUN_RADAR_AGE_INVALID;
    uint8_t valid_byte = 0U;

    if (valid && isfinite(yaw_rad))
    {
        long scaled = lroundf(angle_wrap(yaw_rad) / CAN_COMMUN_ANGLE_LSB_RAD);
        if (scaled > CAN_COMMUN_ANGLE_MAX_LSB)
        {
            scaled = CAN_COMMUN_ANGLE_MAX_LSB;
        }
        else if (scaled < -CAN_COMMUN_ANGLE_MAX_LSB)
        {
            scaled = -CAN_COMMUN_ANGLE_MAX_LSB;
        }
        yaw_1e4 = (int16_t)scaled;

        const uint32_t elapsed = osKernelGetTickCount() - timestamp;
        if ((int32_t)elapsed >= 0)
        {
            age_ms = elapsed >= CAN_COMMUN_RADAR_AGE_MAX ? CAN_COMMUN_RADAR_AGE_MAX : (uint16_t)elapsed;
        }
        valid_byte = 1U;
    }

    memcpy(&radar_frame[0], &yaw_1e4, sizeof(yaw_1e4));
    memcpy(&radar_frame[2], &age_ms, sizeof(age_ms));
    radar_frame[4] = valid_byte;
    /* 邮箱忙或 bus-off 时丢弃本次转发，不排队、不补发。 */
    (void)user_can_send(&hcan2, CAN_COMMUN_RADAR_ID, radar_frame, CAN_COMMUN_RADAR_LENGTH);
}
