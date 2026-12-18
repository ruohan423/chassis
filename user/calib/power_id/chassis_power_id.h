#ifndef SENTRY_CHASSIS_CHASSIS_POWER_ID_H
#define SENTRY_CHASSIS_CHASSIS_POWER_ID_H

#include <stdbool.h>
#include <stdint.h>

#include "calib_config.h"
#include "chassis.h"
#include "chassis_port.h"
#include "chassis_power_config.h"

#if CHASSIS_POWER_ID_ENABLE

#define CHASSIS_POWER_ID_MAGIC         0x44495750UL /* "PWID" 小端魔数 */
#define CHASSIS_POWER_ID_VERSION       1U
#define CHASSIS_POWER_ID_CAPACITY      1600U /* 1600 × 40 B + 64 B = 64064 B < 64 KiB CCMRAM */

/* chassis_power_id_sample_t.flags 与 chassis_power_id_live_t.flags 位定义 */
#define CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE  (1U << 0U) /* 四轮均在线 */
#define CHASSIS_POWER_ID_FLAG_CAP_ONLINE     (1U << 1U) /* 超电 0x052 在线 */
#define CHASSIS_POWER_ID_FLAG_CAP_NO_ERROR   (1U << 2U) /* 超电无错误码 */
#define CHASSIS_POWER_ID_FLAG_CAP_OUTPUT_ON  (1U << 3U) /* 超电 AB 输出已开启 */
#define CHASSIS_POWER_ID_FLAG_UNLIMITED      (1U << 4U) /* 处于不限功率模式 */
#define CHASSIS_POWER_ID_FLAG_CAP_UPDATED    (1U << 5U) /* 收到新的 0x052 帧 */
#define CHASSIS_POWER_ID_FLAG_ZERO_CMD       (1U << 6U) /* STOP/离线/异常零指令路径 */
#define CHASSIS_POWER_ID_FLAG_CMD_SATURATED  (1U << 7U) /* 单轮电流指令触及限幅或非有限 */

typedef enum
{
    CHASSIS_POWER_ID_IDLE      = 0U, /* 空闲 */
    CHASSIS_POWER_ID_ARMED     = 1U, /* 已就绪，等待触发条件开始录制 */
    CHASSIS_POWER_ID_RECORDING = 2U, /* 正在向 CCMRAM 写入 */
    CHASSIS_POWER_ID_DONE      = 3U  /* 已录满或已停止，数据冻结可安全导出 */
} chassis_power_id_state_t;

typedef enum
{
    CHASSIS_POWER_ID_TRIG_AUTO_ACTIVE = 0U, /* 默认：离开 CHASSIS_STOP（拨杆解锁）即自动开始录满冻结 */
    CHASSIS_POWER_ID_TRIG_IMMEDIATE   = 1U, /* 立即开始录制（含 STOP 静止空载工况） */
    CHASSIS_POWER_ID_TRIG_MANUAL      = 2U  /* 仅当 SWD/EmberProbe 写入 CMD_START 时开始 */
} chassis_power_id_trigger_t;

typedef enum
{
    CHASSIS_POWER_ID_CMD_NONE  = 0U,
    CHASSIS_POWER_ID_CMD_START = 1U, /* 清空旧缓冲并立即开始录制（包含 STOP 静止测 P0） */
    CHASSIS_POWER_ID_CMD_ARM   = 2U, /* 清空旧缓冲并进入 ARMED（等待离开 STOP 自动触发） */
    CHASSIS_POWER_ID_CMD_STOP  = 3U, /* 提前冻结当前录制转 DONE，便于立即导出 */
    CHASSIS_POWER_ID_CMD_EXIT  = 4U  /* 冻结后请求独立录制任务自删退出（osThreadExit） */
} chassis_power_id_cmd_t;

/* 标定录制输入快照：由 PowerId_Task 从正式只读快照组装，避免正式头文件携带标定字段。 */
typedef struct
{
    chassis_motor_t motors[CHASSIS_MOTOR_COUNT];
    float chassis_power_w;
    float referee_power_w;
    uint32_t supercap_rx_tick;
    uint32_t supercap_rx_seq;
    uint8_t cap_energy;
    uint8_t motor_age_max_ms;
    bool supercap_online;
    bool supercap_allow;
    bool supercap_enabled;
} chassis_power_id_input_t;

typedef struct
{
    uint32_t magic;           /* CHASSIS_POWER_ID_MAGIC */
    uint32_t version;         /* CHASSIS_POWER_ID_VERSION */
    uint32_t header_size;     /* sizeof(chassis_power_id_header_t) = 64 */
    uint32_t sample_size;     /* sizeof(chassis_power_id_sample_t) = 40 */
    uint32_t capacity;        /* CHASSIS_POWER_ID_CAPACITY = 1600 */
    uint32_t count;           /* 已写入样本数（0..capacity） */
    uint32_t dropped_cycles;  /* 录制期间因电机/超电无效被跳过的控制拍数 */
    uint32_t total_cycles;    /* 录制期间经历的总控制拍数 */
    uint32_t decimation;      /* 本次录制实际使用的窗口聚合周期数（1..250） */
    uint32_t state;           /* chassis_power_id_state_t */
    uint32_t start_tick_ms;   /* 开始录制时刻 tick，ms */
    uint32_t stop_tick_ms;    /* 冻结结束时刻 tick，ms */
    float period_s;           /* Chassis_Task 控制周期，s */
    float raw_per_nm;         /* CHASSIS_MOTOR_RAW_PER_NM */
    float reduction_ratio;    /* CHASSIS_MOTOR_REDUCTION_RATIO */
    uint32_t run_id;          /* 录制批次号，每次新录自增 */
} chassis_power_id_header_t;

typedef struct
{
    uint32_t tick_start_ms;   /* 窗口首拍 Chassis_Task tick，ms */
    float p_cap_w;            /* 窗内有效拍超电实测底盘功率均值，W */
    float sum_tau_fdb_sq;     /* 窗内每拍 Σ(τ_fdb_i²) 均值，Nm²（逐样本平方后再求均） */
    float sum_tau_fdb_w;      /* 窗内每拍 Σ(τ_fdb_i·ω_i) 均值，W */
    float sum_tau_cmd_sq;     /* 窗内每拍 Σ(τ_cmd_i²) 均值，Nm²（逐样本平方后再求均） */
    float sum_tau_cmd_w;      /* 窗内每拍 Σ(τ_cmd_i·ω_i) 均值，W */
    float sum_w_sq;           /* 窗内每拍 Σ(ω_i²) 均值，(rad/s)²（逐样本平方后再求均） */
    int16_t p_ref_q5;         /* 窗内有效拍裁判侧功率均值，Q5（W × 32，±1024 W） */
    uint16_t cap_rx_seq;      /* 窗口末拍超电 0x052 帧号低 16 位 */
    uint8_t cap_age_ms;       /* 窗口末拍 (tick_end - supercap_rx_tick)，饱和 255 ms */
    uint8_t motor_age_max_ms; /* 窗内四轮最旧电机反馈年龄最大值，饱和 255 ms */
    uint8_t flags;            /* CHASSIS_POWER_ID_FLAG_* 位掩码 */
    uint8_t cap_energy;       /* 窗口末拍电容电量 0..250 */
    uint8_t window_span_ms;   /* tick_end - tick_start，饱和 255 ms（decimation=1 时为 0） */
    uint8_t valid_count;      /* 窗内有效参与聚合的控制拍数 */
    uint8_t peak_temp_c;      /* 窗内四轮最高电机温度，℃ */
    uint8_t mode_behavior;    /* 低 4 位 chassis_mode_t，高 4 位 chassis_behavior_t */
} chassis_power_id_sample_t;

typedef struct
{
    chassis_power_id_header_t header;
    chassis_power_id_sample_t samples[CHASSIS_POWER_ID_CAPACITY];
} chassis_power_id_log_t;

/* 置于主 SRAM 的控制块：SWD/EmberProbe 写 cmd/trigger_mode/decimation/preview_*，其余由 Chassis_Task 写。 */
typedef struct
{
    volatile uint32_t cmd;          /* 写入 chassis_power_id_cmd_t，Chassis_Task 消费后清零 */
    volatile uint32_t trigger_mode; /* chassis_power_id_trigger_t，默认 AUTO_ACTIVE */
    volatile uint32_t decimation;   /* 运行时抽帧周期 1..250（1=500Hz/3.2s, 2=250Hz/6.4s, 5=100Hz/16s），下次开始录制生效 */
    volatile float preview_k1;      /* 仅用于 live.p_model_w 实时曲线预览，不改动真实 QCP 控车参数 */
    volatile float preview_k2;      /* 仅用于 live.p_model_w 实时曲线预览 */
    volatile float preview_p0;      /* 仅用于 live.p_model_w 实时曲线预览 */
    uint32_t state;                 /* 当前录制状态镜像 */
    uint32_t count;                 /* 已写入样本数镜像 */
    uint32_t run_id;                /* 当前批次号镜像 */
    uintptr_t log_addr;             /* chassis_power_id_log 起始地址（STM32F407 CCMRAM 为 0x10000000） */
    uint32_t log_size_bytes;        /* sizeof(chassis_power_id_log_t)，可直接作为 dump 长度 */
} chassis_power_id_ctrl_t;

/* 置于主 SRAM 的 500 Hz 实时观测块：供 EmberProbe 曲线图与 PC Studio 实时看板无侵入读取。 */
typedef struct
{
    float p_cap_w;            /* 实测超电底盘功率，W */
    float p_ref_w;            /* 实测超电裁判侧功率，W */
    float p_model_w;          /* 按 preview_k1/k2/p0 实时计算的模型功率，W */
    float p_err_w;            /* 实时误差 p_cap_w - p_model_w，W */
    float p_mech_w;           /* 实时机械功率 Σ(τ_fdb·ω)，W */
    float sum_tau_sq;         /* 实时 Σ(τ_fdb²)，Nm² */
    float sum_w_sq;           /* 实时 Σ(ω²)，(rad/s)² */
    float cap_hz_est;         /* 0x052 实测帧率平滑估计，Hz */
    uint32_t tick_ms;         /* 最新控制拍 tick，ms */
    uint32_t cap_rx_seq;      /* 0x052 累计接收帧号 */
    uint32_t progress_pct;    /* 录制进度 0..100 */
    uint8_t cap_age_ms;       /* 超电最新帧年龄，ms（饱和 255） */
    uint8_t motor_age_max_ms; /* 四轮最旧反馈年龄，ms（饱和 255） */
    uint8_t peak_temp_c;      /* 四轮最高电机温度，℃ */
    uint8_t cap_energy;       /* 电容电量 0..250 */
    uint8_t flags;            /* CHASSIS_POWER_ID_FLAG_* 实时状态位 */
    uint8_t mode;             /* 当前 chassis_mode_t */
    uint8_t behavior;         /* 当前 chassis_behavior_t */
    uint8_t state;            /* 当前 chassis_power_id_state_t */
} chassis_power_id_live_t;

extern chassis_power_id_log_t chassis_power_id_log;
extern chassis_power_id_ctrl_t chassis_power_id_ctrl;
extern chassis_power_id_live_t chassis_power_id_live;

/* 仅 PowerId_Task 单任务调用。 */
void chassis_power_id_init(float period_s);
void chassis_power_id_record(uint32_t tick, chassis_mode_t mode, chassis_behavior_t behavior,
                             bool power_unlimited, bool zero_cmd_path,
                             const chassis_power_id_input_t *input,
                             const float wheel_output[CHASSIS_MOTOR_COUNT]);
void chassis_power_id_note_missed(uint32_t missed_cycles);
bool chassis_power_id_exit_requested(void);

#endif

#endif
