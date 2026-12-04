#ifndef SENTRY_CHASSIS_CHASSIS_PORT_H
#define SENTRY_CHASSIS_CHASSIS_PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_port_config.h"

/* 给控制器提供归一化电机反馈及输出通道。 按逻辑轮序（左前、左后、右后、右前）和安装方向归一化 */
typedef struct
{
    volatile float speed_rad_s;      /* 轮侧角速度 rad/s */
    volatile int16_t torque_current; /* 方向归一化后的实际转矩电流原始值，±16384 对应 ±20 A */
    float output;                    /* 方向归一化后的电流原始指令 */
    volatile uint32_t feedback_tick; /* HAL 毫秒时钟，仅 port 层解释 */
    volatile uint8_t temperature_c;  /* 电调反馈的电机温度 ℃ */
    volatile bool has_feedback;      /* 上电后收到过反馈帧 */
} chassis_motor_t;

extern chassis_motor_t chassis_motors[CHASSIS_MOTOR_COUNT];

bool chassis_port_init(void);
/* INS_Task 同拍发布底盘本地 IMU 航向、W 系航向、角速度与有效/对齐状态；imu_valid 随实时状态更新。 */
void chassis_port_update_imu(float imu_yaw_rad, float world_yaw_rad, float yaw_rate_rad_s,
                             bool imu_valid, bool heading_aligned);
/* 每个控制周期调用一次：下发四轮指令。离线电机的指令在此清零，各轮指令限幅到 CHASSIS_MOTOR_OUTPUT_LIMIT；发送失败返回 false。 */
bool chassis_port_send(void);
/* 转发电容指令：转发裁判功率上限和缓冲能量给电容板，充电由电容板自行闭环。
 * supercap_online 为电容状态帧在线；enable_dcdc 为电容允许放电（在线且无错误）。
 * 首次在线且允许放电时发送使能加重启帧；电容离线超过重使能门限后重新上线会再次使能。
 * 电容离线时的探测发送有窗口限制，窗口结束后停发，等待电容主动上报状态帧后恢复。 */
void chassis_port_send_supercap(uint16_t power_limit_w, uint16_t buffer_energy_j,
                                bool supercap_online, bool enable_dcdc);
/* motor 仅在调用期间只读借用，函数不会保存指针。 */
bool chassis_motor_is_online(const chassis_motor_t *motor);
/* 裁判、电容与姿态反馈快照，已做在线判断和单位换算。
 * 云台相对角约定：云台正前方与底盘正前方（x 轴）重合时为 0，俯视云台相对底盘逆时针转动为正；
 * 零位和方向由云台侧标定后下发，port 层只归一化到下列范围。 */
typedef struct
{
    float power_limit_w;          /* 裁判底盘功率上限 W，referee_online 为真时有效 */
    float buffer_energy_j;        /* 裁判缓冲能量 J，referee_online 为真时有效 */
    float chassis_power_w;        /* 电容实测底盘功率 W，supercap_online 为真时有效 */
    uint8_t cap_energy;           /* 电容电量，原始 0～255，supercap_online 为真时有效，量程待核对 */
    float chassis_yaw;            /* 底盘航向 rad，范围 [-π, π)；自动导航已对齐时为 W 系 ψ_WB，其余模式为底盘本地 IMU 系 ψ_IB */
    float yaw_rate_rad_s;         /* 底盘 IMU 的 yaw 角速度 rad/s，imu_valid 为真时有效 */
    float gimbal_yaw_angle;       /* 云台相对底盘的 yaw 角 rad，范围 0～2π；云台在线且 angle_valid 为真时有效 */
    float gimbal_yaw_target_offset_rad; /* 云台目标角相对实测角的偏移量 rad，正方向同相对角；来源未接入，当前为 0 */
    bool referee_online;          /* 机器人性能与功率热量数据均未超时 */
    bool supercap_online;         /* 电容在线，实测功率和电量可信 */
    bool supercap_enabled;        /* 电容允许放电：在线且无错误；同时作为 DCDC 使能请求，离线时为假 */
    bool imu_valid;               /* 本地 IMU 航向和角速度实时有效且有限 */
    bool heading_aligned;         /* 仅自动导航控制激活且已完成 W 系对齐时为真 */
    bool gimbal_online;           /* 云台 0x301 反馈未超时且 angle_valid 为真 */
} chassis_feedback_t;

/* 仅任务上下文调用；feedback 为调用方输出对象，仅在调用期间写入且不保存指针。
 * use_world_heading 仅在 CHASSIS_AUTO 且导航控制在线时置真，用于决定是否采用 W 系航向。
 * 裁判和姿态数据以调度锁保护，电容快照由电容模块在任务/ISR 临界区内复制，调用方不再加锁。 */
void chassis_port_read_feedback(uint32_t tick, bool use_world_heading, chassis_feedback_t *feedback);

#endif
