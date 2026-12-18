#ifndef SENTRY_CHASSIS_IMU_THERMAL_ID_H
#define SENTRY_CHASSIS_IMU_THERMAL_ID_H

#include <stdbool.h>
#include <stdint.h>

#include "bias_config.h"
#include "calib_config.h"

#if IMU_THERMAL_ID_ENABLE

#define IMU_THERMAL_ID_MAGIC        0x44494D54UL /* "TMID" 小端魔数 */
#define IMU_THERMAL_ID_VERSION      1U
#define IMU_THERMAL_ID_CAPACITY     1400U /* 64 B + 1400 × 44 B = 61664 B < 64 KiB CCMRAM（1 s 窗可录 ~23.3 min） */

/* imu_thermal_id_sample_t.flags / imu_thermal_id_live_t.flags 位定义 */
#define IMU_THERMAL_ID_FLAG_TEMP_VALID    (1U << 0U) /* 窗内至少存在一次有效片上温度 */
#define IMU_THERMAL_ID_FLAG_TEMP_EDGE     (1U << 1U) /* 窗内捕捉到 1.28 s 温度数值跳变沿 */
#define IMU_THERMAL_ID_FLAG_HEATER_FAULT  (1U << 2U) /* 窗内加热器处于故障锁存态 */
#define IMU_THERMAL_ID_FLAG_GYRO_SAT      (1U << 3U) /* 窗内出现过陀螺饱和样本 */
#define IMU_THERMAL_ID_FLAG_ACC_MOTION    (1U << 4U) /* 窗内加速度模长偏离 g 超出 CAL_ACC_TOL_MS2 */
#define IMU_THERMAL_ID_FLAG_PASSIVE_COOL  (1U << 5U) /* 窗内处于主动降温模式（target_temp_c == 0） */
#define IMU_THERMAL_ID_FLAG_TEMP_IN_TOL   (1U << 6U) /* 窗口末拍满足 |T - target| <= TEMP_TOL_C */

typedef enum
{
    IMU_THERMAL_ID_IDLE      = 0U,
    IMU_THERMAL_ID_RECORDING = 1U, /* 正在向 CCMRAM 写入 */
    IMU_THERMAL_ID_DONE      = 2U  /* 已录满或手动冻结，数据稳定可安全导出 */
} imu_thermal_id_state_t;

typedef enum
{
    IMU_THERMAL_ID_CMD_NONE  = 0U,
    IMU_THERMAL_ID_CMD_START = 1U, /* 清空旧缓冲并立即开始录制 */
    IMU_THERMAL_ID_CMD_STOP  = 2U, /* 提前冻结录制到 DONE */
    IMU_THERMAL_ID_CMD_EXIT  = 3U  /* 冻结录制、恢复默认恒温目标并请求任务自删退出 */
} imu_thermal_id_cmd_t;

typedef struct
{
    uint32_t magic;            /* IMU_THERMAL_ID_MAGIC */
    uint32_t version;          /* IMU_THERMAL_ID_VERSION */
    uint32_t header_size;      /* 64 B */
    uint32_t sample_size;      /* 44 B */
    uint32_t capacity;         /* IMU_THERMAL_ID_CAPACITY = 1400 */
    uint32_t count;            /* 已写入窗口样本数（0..capacity） */
    uint32_t window_ms;        /* 本次录制实际聚合窗口长度（ms，默认 1000） */
    uint32_t state;            /* imu_thermal_id_state_t */
    uint32_t start_tick_ms;    /* 开始录制时刻 tick，ms */
    uint32_t stop_tick_ms;     /* 结束冻结时刻 tick，ms */
    uint32_t dropped_gyro;     /* 录制期间无效/饱和被丢弃的陀螺样本数 */
    uint32_t temp_edge_total;  /* 录制期间捕捉到的温度跳变沿总数 */
    float ref_temp_target_c;   /* 默认恒温目标 TEMP_TARGET_C */
    float heater_out_max;      /* HEATER_OUT_MAX */
    float gyro_rate_hz;        /* 名义陀螺采样率 1 / VQF_GYR_DT */
    uint32_t run_id;           /* 批次号，每次新录自增 */
} imu_thermal_id_header_t;

typedef struct
{
    uint32_t tick_start_ms;     /* 0..3   (4B): 窗口首拍 tick，ms */
    uint32_t temp_edge_tick_ms; /* 4..7   (4B): 窗内最近一次 1.28 s 温度跳变沿时刻（无跳变时为 0） */
    float gyr_mean_x;           /* 8..11  (4B): 窗内 1 kHz 原始陀螺 X 均值，rad/s */
    float gyr_mean_y;           /* 12..15 (4B): 窗内 1 kHz 原始陀螺 Y 均值，rad/s */
    float gyr_mean_z;           /* 16..19 (4B): 窗内 1 kHz 原始陀螺 Z 均值，rad/s */
    float gyr_std_x;            /* 20..23 (4B): 窗内 1 kHz 原始陀螺 X 样本标准差，rad/s（逐样本平方后聚合） */
    float gyr_std_y;            /* 24..27 (4B): 窗内 1 kHz 原始陀螺 Y 样本标准差，rad/s */
    float gyr_std_z;            /* 28..31 (4B): 窗内 1 kHz 原始陀螺 Z 样本标准差，rad/s */
    float temp_mean_c;          /* 32..35 (4B): 窗内有效片上温度均值，°C */
    uint16_t window_span_ms;    /* 36..37 (2B): tick_end - tick_start，ms */
    uint16_t gyr_count;         /* 38..39 (2B): 窗内有效参与统计的陀螺样本数 */
    uint16_t heater_out_mean;   /* 40..41 (2B): 窗内加热器 PWM 输出均值（0..HEATER_OUT_MAX） */
    uint8_t acc_dev_cmps2;      /* 42     (1B): 窗内 |‖acc‖ - g| 最大值 × 100（cm/s²，饱和 255） */
    uint8_t flags;              /* 43     (1B): IMU_THERMAL_ID_FLAG_* 位掩码 */
} imu_thermal_id_sample_t;

typedef struct
{
    imu_thermal_id_header_t header;
    imu_thermal_id_sample_t samples[IMU_THERMAL_ID_CAPACITY];
} imu_thermal_id_log_t;

/* 置于主 SRAM 的控制块：SWD/EmberProbe 写 cmd / window_ms / target_temp_c，其余由 INS_Task 写。 */
typedef struct
{
    volatile uint32_t cmd;           /* imu_thermal_id_cmd_t，消费后清零 */
    volatile uint32_t window_ms;     /* 窗口长度 100..10000 ms，下次 START 生效 */
    volatile float target_temp_c;    /* 扫温目标 °C：<0 恢复 TEMP_TARGET_C，0=关加热自然降温，[15,55]=受控恒温 */
    uint32_t state;                  /* 状态镜像 */
    uint32_t count;                  /* 已写入窗口数镜像 */
    uint32_t run_id;                 /* 批次号镜像 */
    uintptr_t log_addr;              /* imu_thermal_id_log 起始地址（CCMRAM 0x10000000） */
    uint32_t log_size_bytes;         /* sizeof(imu_thermal_id_log_t) */
} imu_thermal_id_ctrl_t;

/* 置于主 SRAM 的实时观测块：供 EmberProbe Live Watch / Chart 实时监看温漂扫温状态。 */
typedef struct
{
    float temp_c;               /* 最新有效片上温度，°C */
    float gyr_mean_x;           /* 最近一窗陀螺 X 均值，rad/s */
    float gyr_mean_y;           /* 最近一窗陀螺 Y 均值，rad/s */
    float gyr_mean_z;           /* 最近一窗陀螺 Z 均值，rad/s */
    float gyr_std_max;          /* 最近一窗三轴最大标准差，rad/s（振动判据） */
    float heater_out;           /* 最新加热器输出（0..HEATER_OUT_MAX） */
    float target_temp_c;        /* 当前生效的恒温目标，°C（0 表示被动降温） */
    uint32_t tick_ms;           /* 最新时刻 tick，ms */
    uint32_t temp_edge_count;   /* 累计捕捉的温度跳变沿数 */
    uint32_t progress_pct;      /* 录制进度 0..100 */
    uint8_t state;              /* 当前状态 */
    uint8_t flags;              /* 最新窗口状态标志 */
    uint8_t acc_dev_cmps2;      /* 最近一窗加速度模长最大偏差，cm/s² */
    uint8_t reserved;
} imu_thermal_id_live_t;

extern imu_thermal_id_log_t imu_thermal_id_log;
extern imu_thermal_id_ctrl_t imu_thermal_id_ctrl;
extern imu_thermal_id_live_t imu_thermal_id_live;

/* 仅 ThermalId_Task 单任务调用。 */
void imu_thermal_id_init(float gyro_rate_hz);
void imu_thermal_id_push_gyro(uint32_t tick_ms, const float gyr[3], bool saturated);
void imu_thermal_id_push_accel(const float acc[3]);
void imu_thermal_id_push_temp(uint32_t tick_ms, float temp_c, bool valid,
                              float heater_output, bool heater_fault, bool temp_in_tol);
bool imu_thermal_id_exit_requested(void);

#endif

#endif
