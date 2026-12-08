#ifndef SENTRY_CHASSIS_CHASSIS_PORT_H
#define SENTRY_CHASSIS_CHASSIS_PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_port_config.h"

typedef struct
{
    volatile float speed_rad_s;      /* 轮侧角速度，rad/s */
    volatile int16_t torque_current; /* 归一化转矩电流原始值 */
    float output;                    /* 归一化电流指令 */
    volatile uint32_t feedback_tick; /* 反馈时间戳，ms */
    volatile uint8_t temperature_c;  /* 电机温度，℃ */
    volatile bool has_feedback;
} chassis_motor_t;

extern chassis_motor_t chassis_motors[CHASSIS_MOTOR_COUNT];

bool chassis_port_init(void);
void chassis_port_imu(float imu_yaw_rad, float world_yaw_rad, float yaw_rate,
                      bool imu_valid, bool heading_aligned);
bool chassis_port_send(void);
void chassis_port_supercap(uint16_t power_limit_w, uint16_t buffer_energy_j,
                           bool supercap_online, bool enable_dcdc);
bool chassis_motor_online(const chassis_motor_t *motor);

typedef struct
{
    float power_limit_w;     /* 裁判功率上限，W */
    float buffer_energy_j;   /* 裁判缓冲能量，J */
    float chassis_power_w;   /* 电容实测功率，W */
    uint8_t cap_energy;      /* 电容电量，0～255 */
    float chassis_yaw;       /* 底盘航向，rad，[-π, π) */
    float yaw_rate;          /* 底盘 yaw 角速度，rad/s */
    float gimbal_yaw_angle;  /* 云台相对底盘 yaw 角，rad，[0, 2π) */
    float gimbal_yaw_offset; /* 云台目标角偏移，rad，当前为 0 */
    bool referee_online;
    bool supercap_online;
    bool supercap_enabled;
    bool imu_valid;
    bool heading_aligned;
    bool gimbal_online;
} chassis_feedback_t;

void chassis_port_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback);

#endif
