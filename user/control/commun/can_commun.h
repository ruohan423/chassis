#ifndef SENTRY_CHASSIS_CAN_COMMUN_H
#define SENTRY_CHASSIS_CAN_COMMUN_H

#include <stdbool.h>
#include <stdint.h>

/* CAN2 板间通信，协议定义见 can.md 与 COMMUN_PROTOCOL.md。 */
#define CAN_COMMUN_REMOTE_ID                  0x311U  /* 底盘 → 云台：遥控器帧 */
#define CAN_COMMUN_IMU_ID                     0x312U  /* 底盘 → 云台：本地角速度、热量与弹速帧 */
#define CAN_COMMUN_GIMBAL_ACTIVE_ID           0x313U  /* 底盘 → 云台：云台指令帧 */
#define CAN_COMMUN_RADAR_ID                   0x314U  /* 底盘 → 云台：雷达航向转发帧 */
#define CAN_COMMUN_GIMBAL_FEEDBACK_ID         0x320U  /* 云台 → 底盘：状态反馈帧 */

#define CAN_COMMUN_REMOTE_LENGTH              7U      /* 6 字节遥控数据 + 1 字节己方颜色 */
#define CAN_COMMUN_IMU_LENGTH                 8U
#define CAN_COMMUN_GIMBAL_ACTIVE_LENGTH       6U
#define CAN_COMMUN_RADAR_LENGTH               5U
#define CAN_COMMUN_GIMBAL_FEEDBACK_LENGTH     5U

#define CAN_COMMUN_OFFLINE_COLOR              1U      /* 裁判 0x0201 从未收到过有效数据时使用的己方颜色：0 红 / 1 蓝 */

#define CAN_COMMUN_ANGLE_LSB_RAD              0.0001f /* 角度量化单位，rad/LSB */
#define CAN_COMMUN_YAW_RATE_LSB_RAD_S         0.001f  /* 底盘偏航角速度量化单位，rad/s/LSB（int16 覆盖 ±32.767 rad/s） */
#define CAN_COMMUN_BULLET_SPEED_LSB_M_S       0.01f   /* 弹速量化单位，m/s/LSB */
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS          20U     /* 0x320 反馈超时，ms */
#define CAN_COMMUN_GIMBAL_ACTIVE_TIMEOUT_MS   200U    /* 上位机云台指令超时，ms */
#define CAN_COMMUN_GIMBAL_HISTORY_CAPACITY    48U     /* 0x320 历史样本容量 */

typedef struct
{
    float yaw_angle_rad;       /* 云台相对底盘 yaw 角，rad */
    uint8_t pitch_status;      /* 0x320 Data[2] 小云台升降状态原始枚举 */
    bool energy_mechanis_done; /* 0x320 Data[3] 是否开启裁判系统（0 关闭 / 1 开启） */
    bool angle_valid;          /* 0x320 Data[4] 相对角有效标志 */
    uint32_t tick;             /* 到达时刻，ms */
    bool online;               /* 已收到 0x320，读取方结合 tick 判断是否超时 */
} gimbal_data_t;

typedef struct
{
    uint32_t tick;      /* 到达时刻，ms */
    float theta_bg_rad; /* 云台相对底盘 yaw 角，rad */
    bool angle_valid;   /* 相对角有效标志 */
} gimbal_sample_t;

typedef struct
{
    uint8_t pitch_cmd;       /* 小云台：0 升起，1 保持高位，2 降低，3 保持低位 */
    uint8_t gimabal_model;   /* 0 跟随底盘，1 固定目标角，2 目标角巡逻 */
    float gimabal_tar_angle; /* 云台目标角，rad */
    float gimabal_pat_angle; /* 云台巡逻范围，rad */
} gimbal_active_t;

/* 仅 CAN2 RX ISR 写入，任务只读；在任务临界区内读取所需字段，超时只影响本次使用结果。 */
extern gimbal_data_t gimbal_data;

bool can_commun_init(void);
/* 任务侧调用；samples 容纳 capacity 项，接口内保护历史快照并返回同次读取的时间。 */
uint8_t can_read_history(gimbal_sample_t *samples, uint8_t capacity, uint32_t *now_tick);
void can_update_gimbal(const gimbal_active_t *active);
/* 仅 CanCom_Task 调用；updated 表示新状态通知，false 用于周期服务在途与有界重试。 */
void can_send_remote(bool updated);
void can_send_imu(void);
void can_send_gimbal(void);
void can_send_radar(uint32_t timestamp, float yaw_rad, bool valid);

#endif
