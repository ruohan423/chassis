//
// Created by mot on 2026/11/7.
//

#ifndef SENTRY_CHASSIS_CAN_COMMUN_H
#define SENTRY_CHASSIS_CAN_COMMUN_H

#include <stdbool.h>
#include <stdint.h>

/* CAN1 板间通信：每条消息使用独立的标准帧标识，帧内容直接为消息载荷，多字节量均为小端。 */
#define CAN_COMMUN_REMOTE_ID                  0x311U   /* 底盘板发往云台板的遥控器帧标识。 */
#define CAN_COMMUN_IMU_ID                     0x312U   /* 底盘板发往云台板的姿态帧标识。 */
#define CAN_COMMUN_GIMBAL_ACTIVE_ID           0x313U   /* 底盘板发往云台板的指令帧标识。 */
#define CAN_COMMUN_RADAR_ID                   0x314U   /* 底盘板发往云台板的导航原始雷达观测转发帧标识。 */
#define CAN_COMMUN_GIMBAL_FEEDBACK_ID         0x301U   /* 云台板发往底盘板的反馈帧标识。 */

#define CAN_COMMUN_REMOTE_LENGTH              6U       /* 遥控器载荷长度，单位：字节；ch0～ch3 各 11 位依次打包，随后 s2、s1 各 2 位。 */
#define CAN_COMMUN_IMU_LENGTH                 2U       /* 底盘姿态载荷长度，单位：字节；内容为 int16 yaw。 */
#define CAN_COMMUN_GIMBAL_ACTIVE_LENGTH       5U       /* 云台指令载荷长度，单位：字节；依次为状态位、int16 目标角和 uint16 巡逻范围。 */
#define CAN_COMMUN_RADAR_LENGTH               5U       /* 雷达转发载荷长度，单位：字节；依次为 int16 航向、uint16 年龄和 uint8 有效位。 */
#define CAN_COMMUN_GIMBAL_FEEDBACK_LENGTH     5U       /* 云台反馈载荷长度，单位：字节；依次为 int16 相对 yaw 角、2 字节保留和状态位（bit2 为 angle_valid）。 */

#define CAN_COMMUN_ANGLE_LSB_RAD              0.0001f  /* 角度量化单位，单位 rad/LSB。int16 角度由发送方归一化到 [-π, π)；uint16 巡逻范围表示 0～6.5535 rad，超出时饱和。 */
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS          20U      /* 云台 0x301 反馈超时时间，单位 ms；与云台 4 ms 周期匹配（约 5 倍周期）。 */
#define CAN_COMMUN_GIMBAL_ACTIVE_TIMEOUT_MS   200U     /* 上位机云台指令超时时间，单位 ms；超时后云台指令帧恢复为全零默认值。 */
#define CAN_COMMUN_GIMBAL_HISTORY_CAPACITY    32U      /* 云台 0x301 历史环形缓存容量；4 ms 周期下覆盖 128 ms（>100 ms 窗口）。 */

typedef struct
{
    float yaw_angle_rad;
    bool pitch_status;          /* 小云台当前状态，0 升起状态，1 降低云台 */
    bool energy_mechanis_done;  /* 是否完成开符动作，0 未完成，1 完成 */
    bool angle_valid;           /* 0x301 byte4 bit2：云台相对角是否有效且在合法量程内 */
    uint32_t tick;              /* osKernelGetTickCount() 到达时刻，单位 ms */
    bool online;                /* 0x301 链路未超时 */
} gimbal_data_t;

/* 云台 0x301 历史样本（12 字节/项），供自动导航世界系历史插值使用。 */
typedef struct
{
    uint32_t tick;              /* osKernelGetTickCount() 到达时刻，单位 ms */
    float theta_bg_rad;         /* 云台相对底盘 yaw 角，单位 rad */
    bool angle_valid;           /* 本样本相对角是否有效 */
} can_commun_gimbal_sample_t;

typedef struct
{
    bool pitch_cmd;             /* 0 升起云台，1 降低云台 */
    uint8_t gimabal_model;      /* 0 跟随底盘，1 固定目标角，2 目标角巡逻 */
    float gimabal_tar_angle;    /* 云台目标角度，单位 rad */
    float gimabal_pat_angle;    /* 云台巡逻范围，单位 rad */
    bool activate_energy;       /* 是否准备打能量机关，0 关闭，1 请求开启 */
} gimbal_active_t;

bool can_commun_init(void);
/* 任务上下文调用；data 为调用方输出对象，仅在调用期间写入且不保存指针。
 * 内部以任务/ISR 临界区复制快照，调用方不再加锁；云台反馈超时返回 false。 */
bool can_commun_read_gimbal_data(gimbal_data_t *data);
/* 任务上下文调用；按时间从旧到新复制 0x301 历史样本到 samples，同时在同临界区内输出 now_tick，返回复制项数。
 * samples 与 now_tick 仅在调用期间写入，不保存指针。 */
uint8_t can_commun_read_gimbal_history(can_commun_gimbal_sample_t *samples, uint8_t capacity, uint32_t *now_tick);
void can_commun_update_imu(float yaw_rad);
/* active 仅在调用期间只读借用并复制；内部以调度锁保护，调用方不再加锁。 */
void can_commun_update_gimbal_active(const gimbal_active_t *active);
/* 以下发送函数由 CanCom_Task 调用：遥控器帧与雷达转发帧随事件触发，底盘姿态帧和云台指令帧按周期触发。 */
void can_commun_send_remote(void);
void can_commun_send_imu(void);
void can_commun_send_gimbal_active(void);
/* 原样转发导航 0x1004 原始雷达观测为 CAN1 0x314（DLC=5），不叠加 δ、b_B 或底盘融合年龄门限；邮箱忙时丢弃。 */
void can_commun_send_radar(uint32_t timestamp, float yaw_rad, bool valid);

#endif //SENTRY_CHASSIS_CAN_COMMUN_H
