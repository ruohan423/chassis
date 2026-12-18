#ifndef SENTRY_CHASSIS_CHASSIS_H
#define SENTRY_CHASSIS_CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    CHASSIS_STOP = 0,         /* 停止 */
    CHASSIS_FREE,             /* 自由控制（限功率） */
    CHASSIS_AUTO,             /* 全自动（限功率） */
    CHASSIS_SPIN,             /* 小陀螺（限功率） */
    CHASSIS_FREE_UNLIMITED,   /* 自由控制（不限功率） */
    CHASSIS_FOLLOW_UNLIMITED, /* 原跟随档位，现为变速小陀螺（不限功率） */
    CHASSIS_SPIN_UNLIMITED,   /* 小陀螺（不限功率） */
} chassis_mode_t;

typedef enum
{
    CHASSIS_BEHAVIOR_STOP = 0,          /* 零目标、零 PID 输出 */
    CHASSIS_BEHAVIOR_DIRECT = 1,        /* 底盘系直控 */
    CHASSIS_BEHAVIOR_TRANSLATE = 2,     /* 世界系直控 */
    CHASSIS_BEHAVIOR_SPIN_SLOW = 3,     /* 慢速小陀螺 */
    CHASSIS_BEHAVIOR_SPIN_FAST = 4,     /* 快速小陀螺 */
    CHASSIS_BEHAVIOR_SPIN_VARIABLE = 5, /* 变速小陀螺 */
    CHASSIS_BEHAVIOR_LAUNCH_RAMP = 6,   /* 单面对齐 */
    CHASSIS_BEHAVIOR_GIMBAL_FOLLOW = 7, /* 跟随云台 */
    CHASSIS_BEHAVIOR_HOLD = 8,          /* 四轮位置驻车 */
} chassis_behavior_t;

extern volatile chassis_mode_t actChassis;

typedef struct
{
    float stick_x;                   /* 摇杆 x，-1～1 */
    float stick_y;                   /* 摇杆 y，-1～1 */
    float stick_wz;                  /* 摇杆自转，-1～1 */
    bool remote_lost;                /* 遥控失联，覆盖为 HOLD 行为；不覆盖 CHASSIS_STOP */
    bool nav_online;                 /* 上位机在线 */
    float nav_vx;                    /* 上位机 x 速度，m/s */
    float nav_vy;                    /* 上位机 y 速度，m/s */
    float nav_wz;                    /* 上位机自转，rad/s */
    chassis_behavior_t nav_behavior; /* 上位机子行为 */
} chassis_command_t;

typedef struct
{
    chassis_mode_t mode;
    chassis_behavior_t behavior;
    bool power_unlimited;
    bool zero_cmd_path;
} chassis_diag_t;

/* 完整模式、行为、坐标系与控制链路说明见 chassis.md。 */
bool chassis_init(float period_s);
bool chassis_update(const chassis_command_t *command, uint32_t tick);
/* 只读运行态快照，单字原子发布，供调试观测与独立标定任务读取。 */
void chassis_get_diag(chassis_diag_t *out);

#endif
