#include "can_commun.h"

#include "angle.h"
#include "can.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "judge.h"
#include "remote.h"
#include "super_capacitor.h"
#include "task.h"
#include "user_can.h"

#include <math.h>
#include <string.h>

#define CAN_COMMUN_ANGLE_MAX_LSB      31416L
#define CAN_COMMUN_RADAR_AGE_MAX      65534U
#define CAN_COMMUN_RADAR_AGE_INVALID  0xFFFFU

static gimbal_data_t gimbal_data;
static gimbal_sample_t gimbal_history[CAN_COMMUN_GIMBAL_HISTORY_CAPACITY];
static uint8_t gimbal_history_head;
static uint8_t gimbal_history_count;
static uint8_t remote_data[CAN_COMMUN_REMOTE_LENGTH];
static bool remote_pending;
static float imu_yaw_rad;
static uint8_t imu_data[CAN_COMMUN_IMU_LENGTH];
static bool imu_pending;
static gimbal_active_t gimbal_active;
static uint32_t gimbal_active_tick;

static void can_on_rx(CAN_HandleTypeDef *handle, const user_can_frame_t *frame)
{
    (void)handle;
    if (frame->extended)
    {
        return;
    }

    if (frame->id == SUPER_CAPACITOR_RX_ID && frame->length == SUPER_CAPACITOR_STATUS_LENGTH)
    {
        supercap_update_status(frame->data);
        return;
    }

    if (frame->id != CAN_COMMUN_GIMBAL_FEEDBACK_ID || frame->length != CAN_COMMUN_GIMBAL_FEEDBACK_LENGTH)
    {
        return;
    }

    int16_t yaw_angle;
    memcpy(&yaw_angle, &frame->data[0], sizeof(yaw_angle));
    const bool angle_valid = ((frame->data[2] & 0x04U) != 0U)
        && yaw_angle >= -CAN_COMMUN_ANGLE_MAX_LSB && yaw_angle <= CAN_COMMUN_ANGLE_MAX_LSB;
    const float yaw_angle_rad = angle_valid ? ((float)yaw_angle * CAN_COMMUN_ANGLE_LSB_RAD) : 0.0f;
    /* CAN1_RX0_IRQn 优先级为 5，等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY。 */
    const uint32_t tick = osKernelGetTickCount();
    const UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
    gimbal_data.yaw_angle_rad = yaw_angle_rad;
    gimbal_data.pitch_status = (frame->data[2] & 0x01U) != 0U;
    gimbal_data.energy_mechanis_done = (frame->data[2] & 0x02U) != 0U;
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
}

bool can_commun_init(void)
{
    user_can_callback(&hcan1, can_on_rx);
    return user_can_start(&hcan1);
}

bool can_read_gimbal(gimbal_data_t *data)
{
    taskENTER_CRITICAL();
    const uint32_t now_tick = osKernelGetTickCount();
    *data = gimbal_data;
    taskEXIT_CRITICAL();
    data->online = data->online && now_tick - data->tick <= CAN_COMMUN_GIMBAL_TIMEOUT_MS;
    if (!data->online)
    {
        data->angle_valid = false;
    }
    return data->online;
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

void can_update_imu(float yaw_rad)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    imu_yaw_rad = yaw_rad;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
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

void can_send_remote(void)
{
    if (!remote_pending)
    {
        static RC_Ctl_t remote_snapshot;
        const int32_t previous_lock = osKernelLock();

        if (previous_lock < 0)
        {
            return;
        }

        remote_snapshot = rc_data;
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }

        remote_data[0] = (uint8_t)((uint16_t)remote_snapshot.rc.ch0 & 0x07FFU);
        remote_data[1] = (uint8_t)(((uint16_t)remote_snapshot.rc.ch0 >> 8U)
            | (((uint16_t)remote_snapshot.rc.ch1 & 0x07FFU) << 3U));
        remote_data[2] = (uint8_t)((((uint16_t)remote_snapshot.rc.ch1 & 0x07FFU) >> 5U)
            | (((uint16_t)remote_snapshot.rc.ch2 & 0x07FFU) << 6U));
        remote_data[3] = (uint8_t)(((uint16_t)remote_snapshot.rc.ch2 & 0x07FFU) >> 2U);
        remote_data[4] = (uint8_t)((((uint16_t)remote_snapshot.rc.ch2 & 0x07FFU) >> 10U)
            | (((uint16_t)remote_snapshot.rc.ch3 & 0x07FFU) << 1U));
        remote_data[5] = (uint8_t)((((uint16_t)remote_snapshot.rc.ch3 & 0x07FFU) >> 7U)
            | (((uint8_t)remote_snapshot.rc.s2 & 0x03U) << 4U)
            | (((uint8_t)remote_snapshot.rc.s1 & 0x03U) << 6U));
        remote_pending = true;
    }

    if (user_can_send(&hcan1, CAN_COMMUN_REMOTE_ID, remote_data, CAN_COMMUN_REMOTE_LENGTH) == HAL_OK)
    {
        remote_pending = false;
    }
}

void can_send_imu(void)
{
    if (!imu_pending)
    {
        const int32_t previous_lock = osKernelLock();

        if (previous_lock < 0)
        {
            return;
        }

        const float yaw_rad = imu_yaw_rad;
        const uint32_t now_tick = osKernelGetTickCount();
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

        const int16_t yaw = (int16_t)lroundf(yaw_rad / CAN_COMMUN_ANGLE_LSB_RAD);
        memcpy(&imu_data[0], &yaw, sizeof(yaw));
        memcpy(&imu_data[2], &heat_now, sizeof(heat_now));
        memcpy(&imu_data[4], &heat_limit, sizeof(heat_limit));
        const float speed_scaled = bullet_mps / CAN_COMMUN_BULLET_SPEED_LSB_M_S;
        const int16_t bullet_speed = (speed_scaled > 0.0f)
            ? (int16_t)((speed_scaled < 32767.0f) ? lroundf(speed_scaled) : 32767L) : 0;
        memcpy(&imu_data[6], &bullet_speed, sizeof(bullet_speed));
        imu_pending = true;
    }

    if (user_can_send(&hcan1, CAN_COMMUN_IMU_ID, imu_data, CAN_COMMUN_IMU_LENGTH) == HAL_OK)
    {
        imu_pending = false;
    }
}

void can_send_gimbal(void)
{
    static uint8_t active_frame[CAN_COMMUN_GIMBAL_ACTIVE_LENGTH];
    static gimbal_active_t active_snapshot;
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return;
    }

    active_snapshot = gimbal_active;
    const bool timed_out = osKernelGetTickCount() - gimbal_active_tick > CAN_COMMUN_GIMBAL_ACTIVE_TIMEOUT_MS;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }

    if (timed_out)
    {
        active_snapshot = (gimbal_active_t){0};
    }

    const int16_t target_angle = (int16_t)lroundf(remainderf(active_snapshot.gimabal_tar_angle, 6.28318530718f)
        / CAN_COMMUN_ANGLE_LSB_RAD);
    const uint16_t patrol_angle = (uint16_t)lroundf(fmaxf(0.0f,
        fminf(active_snapshot.gimabal_pat_angle / CAN_COMMUN_ANGLE_LSB_RAD, 65535.0f)));
    active_frame[0] = active_snapshot.pitch_cmd;
    active_frame[1] = active_snapshot.gimabal_model;
    memcpy(&active_frame[2], &target_angle, sizeof(target_angle));
    memcpy(&active_frame[4], &patrol_angle, sizeof(patrol_angle));
    (void)user_can_send(&hcan1, CAN_COMMUN_GIMBAL_ACTIVE_ID, active_frame, CAN_COMMUN_GIMBAL_ACTIVE_LENGTH);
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
    (void)user_can_send(&hcan1, CAN_COMMUN_RADAR_ID, radar_frame, CAN_COMMUN_RADAR_LENGTH);
}
