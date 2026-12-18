#ifndef SENTRY_CHASSIS_THERMAL_ID_TASK_H
#define SENTRY_CHASSIS_THERMAL_ID_TASK_H

#include <stdbool.h>

/* 仅 IMU_THERMAL_ID_ENABLE != 0U 时动态创建独立温漂标定线程（不占 CubeMX 正式线程槽）。 */
bool ThermalId_TaskStart(void);
void ThermalId_Task(void *argument);

#endif
