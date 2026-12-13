#ifndef CALIB_TASK_H
#define CALIB_TASK_H

#include <stdbool.h>

#include "calibration.h"

void Calib_Task(void *argument);
/* INS 启动阶段只调用一次；失败返回 false，回退固定零偏。 */
bool Calib_TaskStart(void);
/* 状态查询仅在内核运行、未锁调度的 INS 启动上下文调用。 */
bool Calib_IsReady(void);
bool Calib_IsFailed(void);
void Calib_ReadImu(float *gyro, float *accel, float *temperature_c);
bool Calib_AccelReady(void);
/* 仅在 Calib_IsReady 为真后调用；bias 至少 CAL_AXES 项，sigma 指向有效 float。 */
void Calib_GetBias(float *bias, float *sigma);

#endif
