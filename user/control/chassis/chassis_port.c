/* 2027 协议的 0x0202 无底盘实测功率，不能把保留字段或占位零值当成测量。 */
//power_message.chassisPower = 0.0f;
//power_message.chassisPowerValid = 0U;
#include "chassis_port.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include "can.h"
#include "can_commun.h"
#include "world_heading.h"
#include "judge.h"
#include "motor.h"
#include "pid.h"
#include "super_capacitor.h"
#include "user_can.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f

#define SUPERCAP_PROBE_MS    500U   /* 电容离线时的探测窗口，单位 ms；窗口内按转发周期发送，之后停发，避免无节点时 CAN2 反复错误。 */

_Static_assert(configTICK_RATE_HZ == 1000U, "底盘超时毫秒参数要求内核时钟为 1000 Hz");
_Static_assert(CHASSIS_MOTOR_COUNT == 4U, "底盘控制器按四轮实现");
_Static_assert(CHASSIS_LF_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_LF_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "左前轮电机编号不在控制组内");
_Static_assert(CHASSIS_LB_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_LB_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "左后轮电机编号不在控制组内");
_Static_assert(CHASSIS_RB_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_RB_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "右后轮电机编号不在控制组内");
_Static_assert(CHASSIS_RF_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_RF_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "右前轮电机编号不在控制组内");
_Static_assert(CHASSIS_RF_MOTOR_ID != CHASSIS_LF_MOTOR_ID && CHASSIS_RF_MOTOR_ID != CHASSIS_LB_MOTOR_ID
    && CHASSIS_RF_MOTOR_ID != CHASSIS_RB_MOTOR_ID && CHASSIS_LF_MOTOR_ID != CHASSIS_LB_MOTOR_ID
    && CHASSIS_LF_MOTOR_ID != CHASSIS_RB_MOTOR_ID && CHASSIS_LB_MOTOR_ID != CHASSIS_RB_MOTOR_ID, "底盘电机编号重复");

typedef struct
{
    RM3508_TypeDef raw;
    uint32_t feedback_tick;
    bool has_feedback;
} motor_state_t;

static const uint8_t motor_ids[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_LF_MOTOR_ID, CHASSIS_LB_MOTOR_ID, CHASSIS_RB_MOTOR_ID, CHASSIS_RF_MOTOR_ID,
};
static const float motor_directions[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_LF_MOTOR_DIRECTION, CHASSIS_LB_MOTOR_DIRECTION, CHASSIS_RB_MOTOR_DIRECTION, CHASSIS_RF_MOTOR_DIRECTION,
};
static motor_state_t motor_state[CHASSIS_MOTOR_COUNT];
static float last_send_output[CHASSIS_MOTOR_COUNT];
static uint32_t last_send_tick;
static uint32_t send_seq;
static bool supercap_enable_sent;
static user_can_tx_t supercap_enable_tx;
static bool supercap_offline_timed;
static uint32_t supercap_offline_tick;

static void on_can_frame(CAN_HandleTypeDef *can_handle, const user_can_frame_t *frame);

bool chassis_port_init(void)
{
    user_can_callback(&hcan1, on_can_frame);
    return user_can_start(&hcan1);
}

bool chassis_port_send(const float output[CHASSIS_MOTOR_COUNT])
{
    int16_t commands[CHASSIS_MOTOR_COUNT] = {0};
    uint8_t frame[USER_CAN_DATA_LENGTH];
    bool online[CHASSIS_MOTOR_COUNT];

    taskENTER_CRITICAL();
    const uint32_t now_tick = osKernelGetTickCount();
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        online[i] = motor_state[i].has_feedback
            && now_tick - motor_state[i].feedback_tick <= CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS;
        last_send_output[i] = output[i];
    }
    last_send_tick = now_tick;
    send_seq++;
    taskEXIT_CRITICAL();

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const float value = (online[i] && isfinite(output[i])) ? output[i] : 0.0f;
        commands[motor_ids[i] - CHASSIS_MOTOR_FIRST_ID] = (int16_t)float_rounding(
            float_constrain(value * motor_directions[i], -CHASSIS_MOTOR_OUTPUT_LIMIT, CHASSIS_MOTOR_OUTPUT_LIMIT));
    }

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const uint16_t command = (uint16_t)commands[i];
        frame[i * 2U] = (uint8_t)(command >> 8U);
        frame[i * 2U + 1U] = (uint8_t)command;
    }

    return user_can_send(&hcan1, CHASSIS_MOTOR_COMMAND_ID, frame, sizeof(frame)) == HAL_OK;
}

void chassis_port_supercap(uint16_t power_limit_w, uint16_t buffer_energy_j,
                           bool supercap_online, bool enable_dcdc)
{
    uint8_t frame[SUPER_CAPACITOR_COMMAND_LENGTH];
    const uint32_t now_tick = osKernelGetTickCount();

    if (!supercap_online)
    {
        if (supercap_enable_tx.state == USER_CAN_TX_SUBMITTED || supercap_enable_tx.state == USER_CAN_TX_ABORTING)
        {
            (void)user_can_abort(&hcan2, &supercap_enable_tx);
        }
        user_can_poll(&hcan2, &supercap_enable_tx);
        supercap_enable_sent = supercap_enable_sent || supercap_enable_tx.state == USER_CAN_TX_COMPLETE;
        if (!supercap_offline_timed)
        {
            supercap_offline_tick = now_tick;
            supercap_offline_timed = true;
        }
        /* 仅在探测窗口内或近期收到 0x051 时发新版请求，避免无节点时总线反复报错。 */
        bool send_probe = now_tick - supercap_offline_tick < SUPERCAP_PROBE_MS;
        if (!send_probe)
        {
            supercap_data_t supercap;
            supercap_get_data(&supercap);
            send_probe = supercap.legacy_seen;
        }
        if (send_probe)
        {
            supercap_build_cmd(frame, power_limit_w, buffer_energy_j, SUPERCAP_NEW_FEEDBACK, 0U);
            (void)user_can_send(&hcan2, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
        }
        return;
    }

    supercap_offline_timed = false;
    user_can_poll(&hcan2, &supercap_enable_tx);
    if (supercap_enable_tx.state == USER_CAN_TX_SUBMITTED || supercap_enable_tx.state == USER_CAN_TX_ABORTING)
    {
        return;
    }
    supercap_enable_sent = supercap_enable_sent || supercap_enable_tx.state == USER_CAN_TX_COMPLETE;

    if (!supercap_enable_sent)
    {
        if (!enable_dcdc)
        {
            supercap_build_cmd(frame, power_limit_w, buffer_energy_j, SUPERCAP_NEW_FEEDBACK, 0U);
            (void)user_can_send(&hcan2, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
            return;
        }
        supercap_build_enable(frame);
        (void)user_can_submit(&hcan2, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH, &supercap_enable_tx);
        return;
    }

    supercap_build_cmd(frame, power_limit_w, buffer_energy_j,
                       SUPERCAP_NEW_FEEDBACK | (enable_dcdc ? SUPERCAP_ENABLE_DCDC : 0U), 0U);
    (void)user_can_send(&hcan2, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
}

void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback)
{
    gimbal_data_t gimbal;
    taskENTER_CRITICAL();
    const uint32_t gimbal_tick = osKernelGetTickCount();
    gimbal = gimbal_data;
    taskEXIT_CRITICAL();
    const bool gimbal_online = gimbal.online && gimbal.angle_valid
        && gimbal_tick - gimbal.tick <= CAN_COMMUN_GIMBAL_TIMEOUT_MS;
    supercap_data_t supercap;
    supercap_get_data(&supercap);

    memset(feedback, 0, sizeof(*feedback));

    const int32_t lock_state = osKernelLock();
    if (lock_state < 0)
    {
        return;
    }

    feedback->referee_online = judge_is_fresh(&judge_data, JUDGE_DATA_ROBOT_STATUS, tick)
        && judge_is_fresh(&judge_data, JUDGE_DATA_POWER_HEAT, tick);
    feedback->power_limit_w = (float)judge_data.robot_status.chassis_power_limit;
    feedback->buffer_energy_j = (float)judge_data.power_heat.buffer_energy;
    feedback->supercap_online = supercap.online;
    feedback->supercap_allow = supercap.online && !supercap.error;
    feedback->supercap_enabled = feedback->supercap_allow && supercap.output_on;
    feedback->chassis_power_w = supercap.chassis_power_w;
    feedback->cap_energy = supercap.cap_energy;
    feedback->imu_valid = imu_is_fresh(tick);
    feedback->heading_aligned = use_world_heading && world_heading_is_fresh(tick);
    feedback->chassis_yaw = feedback->heading_aligned
        ? world_heading_data.world_yaw_rad : (feedback->imu_valid ? imu_data.yaw_rad : 0.0f);
    feedback->yaw_rate = feedback->imu_valid ? imu_data.yaw_rate : 0.0f;
    feedback->gimbal_online = gimbal_online;
    if (gimbal_online)
    {
        feedback->gimbal_yaw_angle = fmodf(gimbal.yaw_angle_rad, TWO_PI);
        if (feedback->gimbal_yaw_angle < 0.0f)
        {
            feedback->gimbal_yaw_angle += TWO_PI;
        }
    }

    if (lock_state == 0)
    {
        (void)osKernelRestoreLock(lock_state);
    }

    const float rpm_to_rad_s = 3.14159265f / (30.0f * CHASSIS_MOTOR_REDUCTION_RATIO);
    feedback->position_valid = true;
    taskENTER_CRITICAL();
    const uint32_t motor_tick = osKernelGetTickCount();
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const int32_t torque = (motor_directions[i] < 0.0f)
            ? -(int32_t)motor_state[i].raw.TorqueCurrent
            : (int32_t)motor_state[i].raw.TorqueCurrent;
        feedback->motors[i].speed_rad_s = (float)motor_state[i].raw.Speed * motor_directions[i] * rpm_to_rad_s;
        feedback->motors[i].position = motor_directions[i] < 0.0f ? -motor_state[i].raw.Angle : motor_state[i].raw.Angle;
        if (motor_state[i].raw.MchanicalAngle >= 8192U)
        {
            feedback->position_valid = false;
        }
        feedback->motors[i].torque_current = (int16_t)(torque > 32767 ? 32767 : torque);
        feedback->motors[i].temperature_c = motor_state[i].raw.temp;
        feedback->motors[i].online = motor_state[i].has_feedback
            && motor_tick - motor_state[i].feedback_tick <= CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS;
    }
    taskEXIT_CRITICAL();
}

void chassis_port_get_snapshot(chassis_port_snapshot_t *out)
{
    if (out == NULL)
    {
        return;
    }
    const float rpm_to_rad_s = 3.14159265f / (30.0f * CHASSIS_MOTOR_REDUCTION_RATIO);
    uint32_t age_max = 0U;

    taskENTER_CRITICAL();
    const uint32_t motor_tick = osKernelGetTickCount();
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const int32_t torque = (motor_directions[i] < 0.0f)
            ? -(int32_t)motor_state[i].raw.TorqueCurrent
            : (int32_t)motor_state[i].raw.TorqueCurrent;
        out->motors[i].speed_rad_s = (float)motor_state[i].raw.Speed * motor_directions[i] * rpm_to_rad_s;
        out->motors[i].position = motor_directions[i] < 0.0f ? -motor_state[i].raw.Angle : motor_state[i].raw.Angle;
        out->motors[i].torque_current = (int16_t)(torque > 32767 ? 32767 : torque);
        out->motors[i].temperature_c = motor_state[i].raw.temp;
        out->motors[i].online = motor_state[i].has_feedback
            && motor_tick - motor_state[i].feedback_tick <= CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS;
        out->wheel_output[i] = last_send_output[i];
        const uint32_t age = motor_state[i].has_feedback ? (motor_tick - motor_state[i].feedback_tick) : 255U;
        if (age > age_max)
        {
            age_max = age;
        }
    }
    out->send_tick = last_send_tick;
    out->send_seq = send_seq;
    out->motor_age_max_ms = (uint8_t)(age_max > 255U ? 255U : age_max);
    taskEXIT_CRITICAL();
}

static void on_can_frame(CAN_HandleTypeDef *can_handle, const user_can_frame_t *frame)
{
    (void)can_handle;
    if (frame->extended || frame->length != 8U)
    {
        return;
    }

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        if (frame->id != CHASSIS_MOTOR_FEEDBACK_ID_BASE + motor_ids[i] - CHASSIS_MOTOR_FIRST_ID)
        {
            continue;
        }

        /* CAN1_RX0 优先级为 5，等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY。 */
        const uint32_t tick = osKernelGetTickCount();
        const UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
        RM3508_Receive(&motor_state[i].raw, frame->data);
        motor_state[i].feedback_tick = tick;
        motor_state[i].has_feedback = true;
        taskEXIT_CRITICAL_FROM_ISR(saved_mask);
        return;
    }
}
