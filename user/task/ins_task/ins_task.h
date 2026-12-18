//
// Created by mot on 2026/11/6.
//

#ifndef SENTRY_CHASSIS_INS_TASK_H
#define SENTRY_CHASSIS_INS_TASK_H

#include <stdbool.h>
#include <stdint.h>

/* 通用只读 IMU 原始采样快照（由 INS_Task 独占 SPI 采集后更新，供观测与独立标定任务读取）。 */
typedef struct
{
    float gyro[3];      /* 最新原始陀螺三轴，rad/s */
    float accel[3];     /* 最新原始加速度三轴，m/s² */
    float temp_c;       /* 最新片上温度，°C */
    uint32_t gyro_tick; /* 最新陀螺采样 tick，ms */
    uint32_t temp_tick; /* 最新温度读取 tick，ms */
    uint32_t gyro_seq;  /* 陀螺有效采样序号 */
    uint32_t acc_seq;   /* 加速度有效采样序号 */
    uint32_t temp_seq;  /* 温控周期读取序号（含失败拍） */
    bool gyro_saturated;
    bool temp_valid;
} ins_raw_t;

void INS_Task(void *argument);
void ins_get_raw(ins_raw_t *out);

#endif //SENTRY_CHASSIS_INS_TASK_H
