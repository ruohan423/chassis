#ifndef CALIB_TASK_H
#define CALIB_TASK_H

#include <stdbool.h>

#include "calibration.h"

void Calib_Task(void *argument);
bool Calib_TaskStart(void);
bool Calib_IsReady(void);
bool Calib_IsFailed(void);
void Calib_ReadImu(float *gyro, float *accel, float *temperature_c);
bool Calib_AccelReady(void);
void Calib_GetBias(float *bias, float *sigma);

#endif
