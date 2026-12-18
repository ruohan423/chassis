#ifndef SENTRY_CHASSIS_WORLD_HEADING_H
#define SENTRY_CHASSIS_WORLD_HEADING_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float yaw_rad;  /* 底盘本地 VQF 航向，rad，[-π, π) */
    float yaw_rate; /* 底盘偏航角速度，rad/s */
    uint32_t tick;  /* 本次样本的本地采样时刻，与姿态一起发布 */
    bool valid;     /* 本次样本通过有限值与跳变校验，消费时仍须检查新鲜度 */
} imu_data_t;

/* 自动导航世界航向状态（仅在 CHASSIS_AUTO 且导航在线时激活，由雷达 0x1004 与 0x320 相对角直接合成）。 */
typedef struct
{
    float world_yaw_rad; /* 已对齐时的世界系航向，rad，[-π, π) */
    uint32_t tick;       /* 本次世界系航向刷新时刻，ms */
    bool aligned;        /* 自动导航世界系有效对齐标志（仅依赖雷达 0x1004 与云台 0x320，与底盘本地 IMU 无关） */
} world_heading_t;

/* 唯一写入者为 INS_Task（经 world_heading_update）；其余任务在 osKernelLock() 内只读。 */
extern imu_data_t imu_data;
extern world_heading_t world_heading_data;

/* 调用方在调度锁内检查，并在同一保护边界读取姿态。 */
bool imu_is_fresh(uint32_t now_tick);
bool world_heading_is_fresh(uint32_t now_tick);
void world_heading_nav(bool nav_online);
void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick);

#endif
