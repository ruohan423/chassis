#ifndef SENTRY_CHASSIS_WATCHDOG_CONTROL_H
#define SENTRY_CHASSIS_WATCHDOG_CONTROL_H

#include <stdbool.h>

/* 软件看门狗管理，超时策略详见 SUPER_CAPACITOR.md。 */
typedef enum
{
    WATCH_REMOTE = 0, /* 遥控链路，Remote_Task 喂狗 */
    WATCH_IMU,        /* 姿态任务活动，INS_Task 喂狗 */
    WATCH_JUDGE,      /* 裁判链路，Judge_Task 喂狗 */
    WATCH_NAV,        /* 导航指令，Chassis_Task 喂狗 */
    WATCH_HOST,       /* 上位机链路，UartCom_Task 喂狗 */
    WATCH_COUNT
} watchdog_source_t;

void watchdog_control_feed(watchdog_source_t source);
bool watchdog_is_expired(watchdog_source_t source);

#endif
