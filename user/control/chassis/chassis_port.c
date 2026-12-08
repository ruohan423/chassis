/* 2027 协议的 0x0202 无底盘实测功率，不能把保留字段或占位零值当成测量。 */
//power_message.chassisPower = 0.0f;
//power_message.chassisPowerValid = 0U;
#include "chassis_port.h"

#include "cmsis_os2.h"

#include "can.h"
#include "can_commun.h"
#include "judge.h"
#include "motor.h"
#include "pid.h"
#include "super_capacitor.h"
#include "user_can.h"

#include <math.h>

#if CHASSIS_CAN_BUS == 1U
#define CHASSIS_CAN_HANDLE (&hcan1)
#elif CHASSIS_CAN_BUS == 2U
#define CHASSIS_CAN_HANDLE (&hcan2)
#else
#error 底盘电机总线只支持 CAN1 或 CAN2
#endif

#define TWO_PI 6.28318530718f

#define SUPERCAP_PROBE_MS    500U   /* 电容离线时的探测窗口，单位 ms；窗口内按转发周期发送，之后停发，避免无节点时 CAN1 反复错误。 */
#define SUPERCAP_REENABLE_MS 2000U  /* 电容持续离线超过该时间视为掉电重启，单位 ms；重新上线时重发使能与重启帧。 */

_Static_assert(CHASSIS_MOTOR_COUNT == 4U, "底盘控制器按四轮实现");
_Static_assert(CHASSIS_LF_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_LF_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "左前轮电机编号不在控制组内");
_Static_assert(CHASSIS_LB_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_LB_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "左后轮电机编号不在控制组内");
_Static_assert(CHASSIS_RB_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_RB_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "右后轮电机编号不在控制组内");
_Static_assert(CHASSIS_RF_MOTOR_ID >= CHASSIS_MOTOR_FIRST_ID && CHASSIS_RF_MOTOR_ID < CHASSIS_MOTOR_FIRST_ID + 4U, "右前轮电机编号不在控制组内");
_Static_assert(CHASSIS_RF_MOTOR_ID != CHASSIS_LF_MOTOR_ID && CHASSIS_RF_MOTOR_ID != CHASSIS_LB_MOTOR_ID
    && CHASSIS_RF_MOTOR_ID != CHASSIS_RB_MOTOR_ID && CHASSIS_LF_MOTOR_ID != CHASSIS_LB_MOTOR_ID
    && CHASSIS_LF_MOTOR_ID != CHASSIS_RB_MOTOR_ID && CHASSIS_LB_MOTOR_ID != CHASSIS_RB_MOTOR_ID, "底盘电机编号重复");

static const uint8_t motor_ids[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_LF_MOTOR_ID, CHASSIS_LB_MOTOR_ID, CHASSIS_RB_MOTOR_ID, CHASSIS_RF_MOTOR_ID,
};
static const float motor_directions[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_LF_MOTOR_DIRECTION, CHASSIS_LB_MOTOR_DIRECTION, CHASSIS_RB_MOTOR_DIRECTION, CHASSIS_RF_MOTOR_DIRECTION,
};
static RM3508_TypeDef motor_raw[CHASSIS_MOTOR_COUNT];
chassis_motor_t chassis_motors[CHASSIS_MOTOR_COUNT];
static bool supercap_enable_sent;
static bool supercap_offline_timed;
static uint32_t supercap_offline_tick;
static float imu_yaw_rad;
static float world_yaw_rad;
static float imu_yaw_rate;
static bool chassis_imu_valid;
static bool chassis_heading_aligned;

static void on_can_frame(CAN_HandleTypeDef *can_handle, const user_can_frame_t *frame);

bool chassis_port_init(void)
{
    user_can_callback(CHASSIS_CAN_HANDLE, on_can_frame);
    return user_can_start(CHASSIS_CAN_HANDLE);
}

void chassis_port_imu(float imu_yaw, float world_yaw, float yaw_rate,
                      bool imu_valid, bool heading_aligned)
{
    const int32_t lock_state = osKernelLock();
    if (lock_state < 0)
    {
        return;
    }

    imu_yaw_rad = imu_yaw;
    world_yaw_rad = world_yaw;
    imu_yaw_rate = yaw_rate;
    chassis_imu_valid = imu_valid;
    chassis_heading_aligned = imu_valid && heading_aligned;
    if (lock_state == 0)
    {
        (void)osKernelRestoreLock(lock_state);
    }
}

bool chassis_port_send(void)
{
    int16_t commands[CHASSIS_MOTOR_COUNT] = {0};
    uint8_t frame[USER_CAN_DATA_LENGTH];

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const float output = chassis_motor_online(&chassis_motors[i]) ? chassis_motors[i].output : 0.0f;
        commands[motor_ids[i] - CHASSIS_MOTOR_FIRST_ID] = (int16_t)float_rounding(
            float_constrain(output * motor_directions[i], -CHASSIS_MOTOR_OUTPUT_LIMIT, CHASSIS_MOTOR_OUTPUT_LIMIT));
    }

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const uint16_t command = (uint16_t)commands[i];
        frame[i * 2U] = (uint8_t)(command >> 8U);
        frame[i * 2U + 1U] = (uint8_t)command;
    }

    return user_can_send(CHASSIS_CAN_HANDLE, CHASSIS_MOTOR_COMMAND_ID, frame, sizeof(frame)) == HAL_OK;
}

void chassis_port_supercap(uint16_t power_limit_w, uint16_t buffer_energy_j,
                           bool supercap_online, bool enable_dcdc)
{
    uint8_t frame[SUPER_CAPACITOR_COMMAND_LENGTH];
    const uint32_t now_tick = osKernelGetTickCount();

    if (!supercap_online)
    {
        if (!supercap_offline_timed)
        {
            supercap_offline_tick = now_tick;
            supercap_offline_timed = true;
        }
        /* 持续离线较久视为掉电重启，重新上线时重发使能帧。 */
        if (supercap_enable_sent && now_tick - supercap_offline_tick >= SUPERCAP_REENABLE_MS)
        {
            supercap_enable_sent = false;
        }
        /* 仅在探测窗口内发帧，之后停发避免无节点时总线报错。 */
        if (now_tick - supercap_offline_tick < SUPERCAP_PROBE_MS)
        {
            supercap_build_cmd(frame, power_limit_w, buffer_energy_j, false);
            (void)user_can_send(&hcan1, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
        }
        return;
    }

    supercap_offline_timed = false;

    if (!supercap_enable_sent)
    {
        if (!enable_dcdc)
        {
            supercap_build_cmd(frame, power_limit_w, buffer_energy_j, false);
            (void)user_can_send(&hcan1, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
            return;
        }
        supercap_build_enable(frame);
        supercap_enable_sent = user_can_send(&hcan1, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH) == HAL_OK;
        return;
    }

    supercap_build_cmd(frame, power_limit_w, buffer_energy_j, enable_dcdc);
    (void)user_can_send(&hcan1, SUPER_CAPACITOR_TX_ID, frame, SUPER_CAPACITOR_COMMAND_LENGTH);
}

bool chassis_motor_online(const chassis_motor_t *motor)
{
    /* 先锁存中断写的时间戳再读当前时刻，避免差值回绕误判离线。 */
    const uint32_t feedback_tick = motor->feedback_tick;
    return motor->has_feedback && HAL_GetTick() - feedback_tick <= CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS;
}

void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback)
{
    static gimbal_data_t gimbal;
    const bool gimbal_online = can_read_gimbal(&gimbal) && gimbal.angle_valid;
    supercap_data_t supercap;
    supercap_get_data(&supercap);

    *feedback = (chassis_feedback_t){0};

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
    feedback->supercap_enabled = supercap.online && !supercap.error;
    feedback->chassis_power_w = supercap.chassis_power_w;
    feedback->cap_energy = supercap.cap_energy;
    feedback->imu_valid = chassis_imu_valid;
    feedback->heading_aligned = use_world_heading && chassis_imu_valid && chassis_heading_aligned;
    feedback->chassis_yaw = feedback->heading_aligned ? world_yaw_rad : imu_yaw_rad;
    feedback->yaw_rate = imu_yaw_rate;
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

        RM3508_Receive(&motor_raw[i], frame->data);
        chassis_motors[i].speed_rad_s = (float)motor_raw[i].Speed * motor_directions[i]
            / CHASSIS_MOTOR_REDUCTION_RATIO * (3.14159265f / 30.0f);
        chassis_motors[i].torque_current = (int16_t)((float)motor_raw[i].TorqueCurrent * motor_directions[i]);
        chassis_motors[i].temperature_c = motor_raw[i].temp;
        chassis_motors[i].feedback_tick = HAL_GetTick();
        chassis_motors[i].has_feedback = true;
        return;
    }
}
