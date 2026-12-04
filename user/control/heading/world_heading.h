#ifndef SENTRY_CHASSIS_WORLD_HEADING_H
#define SENTRY_CHASSIS_WORLD_HEADING_H

#include <stdbool.h>
#include <stdint.h>

/* 自动导航世界航向快照：非自动导航模式一律发布本地 IMU 系（aligned=false、radar_active=false）；
 * 仅在 CHASSIS_AUTO 且导航控制在线时激活雷达上电零参考 W 系对齐与低频互补滤波。 */
typedef struct
{
    uint32_t tick;          /* osKernelGetTickCount()，ms */
    float imu_yaw_rad;      /* ψ_IB，底盘本地 IMU 系（全模式可用），范围 [-π, π) */
    float world_yaw_rad;    /* ψ_WB = wrap(ψ_IB + b_B)，仅 aligned==true 时为 W 系 */
    float yaw_rate_rad_s;   /* 底盘 IMU 偏航角速度，rad/s */
    bool imu_valid;         /* 本地 IMU 航向有效且有限，未发生异常跳变 */
    bool aligned;           /* 仅在自动导航模式激活且已完成 b_B 对齐时为 true */
    bool radar_active;      /* 自动导航模式下最近存在未超时的已接受雷达观测 */
} world_heading_snapshot_t;

/* 仅 Chassis_Task 调用；更新导航控制在线标志，内部以调度锁保护。 */
void world_heading_set_nav_online(bool nav_online);

/* 仅 INS_Task（1 kHz）调用，唯一写入者，不可重入；snapshot 由调用方持有并在每次调用时完整写入。 */
void world_heading_update(uint32_t now_tick, float raw_imu_yaw_rad, float yaw_rate_rad_s,
                          bool raw_imu_valid, world_heading_snapshot_t *snapshot);

#endif
