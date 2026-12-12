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

/* 自动导航世界航向叠加状态（仅在 CHASSIS_AUTO 且导航在线时激活），详见 world_heading_chassis.md。 */
typedef struct
{
    float world_yaw_rad; /* 已对齐时的世界系航向，rad，[-π, π) */
    bool aligned;        /* 自动导航世界系对齐完成标志 */
} world_heading_t;

/* 唯一写入者为 INS_Task（经 world_heading_update）；其余任务在 osKernelLock() 内只读。 */
extern imu_data_t imu_data;
extern world_heading_t world_heading_data;

/* 调用方在调度锁内检查，并在同一保护边界读取姿态。 */
bool imu_is_fresh(uint32_t now_tick);
void world_heading_nav(bool nav_online);
void world_heading_update(float raw_yaw_rad, float yaw_rate, uint32_t now_tick);

#endif
