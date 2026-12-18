#ifndef SENTRY_CHASSIS_CHASSIS_PORT_H
#define SENTRY_CHASSIS_CHASSIS_PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_port_config.h"
#include "chassis_power_config.h"

typedef struct
{
    float speed_rad_s;      /* 轮侧角速度，rad/s */
    int32_t position;       /* 归一化转子累计编码器计数，每转 8192，按 2^29 个计数回绕 */
    int16_t torque_current; /* 归一化转矩电流原始值 */
    uint8_t temperature_c;  /* 电机温度，℃ */
    bool online;            /* 电机反馈未超时 */
} chassis_motor_t;

typedef struct
{
    chassis_motor_t motors[CHASSIS_MOTOR_COUNT]; /* 四轮反馈快照，顺序：左前、左后、右后、右前 */
    float power_limit_w;     /* 裁判功率上限，W */
    float buffer_energy_j;   /* 裁判缓冲能量，J */
    float chassis_power_w;   /* 电容实测功率，W */
    uint8_t cap_energy;      /* 电容电量，额定满电 250 */
    float chassis_yaw;       /* 底盘航向，rad，[-π, π) */
    float yaw_rate;          /* 底盘 yaw 角速度，rad/s */
    float gimbal_yaw_angle;  /* 云台相对底盘 yaw 角，rad，[0, 2π) */
    float gimbal_yaw_offset; /* 云台目标角偏移，rad，当前为 0 */
    bool referee_online;
    bool supercap_online;    /* 电容 0x052 反馈未超时 */
    bool supercap_allow;     /* 电容在线且无错误，允许请求开启 DCDC */
    bool supercap_enabled;   /* 电容在线、无错误且 AB 输出已开启，允许 boost 助力 */
    bool imu_valid;
    bool heading_aligned;
    bool gimbal_online;
    bool position_valid;    /* 四轮编码器单圈值均有效 */
} chassis_feedback_t;

/* 通用只读底盘底层遥测快照（复用电机反馈与最近一次下发指令，供观测与独立标定任务使用）。 */
typedef struct
{
    chassis_motor_t motors[CHASSIS_MOTOR_COUNT];
    float wheel_output[CHASSIS_MOTOR_COUNT];
    uint32_t send_tick;
    uint32_t send_seq;
    uint8_t motor_age_max_ms;
} chassis_port_snapshot_t;

bool chassis_port_init(void);
bool chassis_port_send(const float output[CHASSIS_MOTOR_COUNT]);
void chassis_port_supercap(uint16_t power_limit_w, uint16_t buffer_energy_j,
                           bool supercap_online, bool enable_dcdc);
void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback);
void chassis_port_get_snapshot(chassis_port_snapshot_t *out);

#endif
