#ifndef SENTRY_CHASSIS_POWER_ID_TASK_H
#define SENTRY_CHASSIS_POWER_ID_TASK_H

#include <stdbool.h>

/* 仅 CHASSIS_POWER_ID_ENABLE != 0U 时动态创建独立功率标定线程（不占 CubeMX 正式线程槽）。 */
bool PowerId_TaskStart(float period_s);
void PowerId_Task(void *argument);

#endif
