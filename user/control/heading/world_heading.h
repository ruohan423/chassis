#ifndef SENTRY_CHASSIS_WORLD_HEADING_H
#define SENTRY_CHASSIS_WORLD_HEADING_H

#include <stdbool.h>
#include <stdint.h>

/* 自动导航世界航向融合，算法详见 world_heading_chassis.md。 */
typedef struct
{
    float imu_yaw_rad;   /* 底盘本地 IMU 航向，rad，[-π, π) */
    float world_yaw_rad; /* 已对齐时为世界系航向，未对齐时等于 imu_yaw_rad */
    float yaw_rate;      /* 底盘偏航角速度，rad/s */
    bool imu_valid;      /* 本地 IMU 航向有效标志 */
    bool aligned;        /* 世界系对齐完成标志 */
} world_heading_snapshot_t;

void world_heading_nav(bool nav_online);
void world_heading_update(uint32_t now_tick, float raw_imu_yaw, float yaw_rate,
                          bool raw_imu_valid, world_heading_snapshot_t *snapshot);

#endif
