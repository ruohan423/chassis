#ifndef USER_PID_H
#define USER_PID_H

#include <stdbool.h>
#include <stdint.h>

/* 物理时间型 PID 算法库（全部参数采用 SI 物理单位，与控制频率解耦）：
 * - 设误差/反馈单位为 [X]、输出单位为 [U]，则：
 *   kp: [U]/[X]，ki: [U]/([X]·s)，kd: [U]·s/[X]，kf: [U]·s/[X]，dt_s: s；
 * - 位置类 PID 均直接以积分输出 i_out（单位 [U]）作为积分状态并限幅，在线调 ki 无阶跃；
 * - 全部结构体按“配置 / 观测（含 ref、fdb 及各分量）/ 状态诊断”排布，便于 SWD 画曲线调试；
 * - 复位后首拍历史状态置 NaN，避免微分/前馈首拍冲击；输入非有限值或 dt_s <= 0 返回 NaN 且不改状态。 */

/* 通用全功能 PID（含积分分离与内/外部双层抗饱和，支持固定/变步长、自定义误差与实测速率微分）。 */
typedef struct
{
    /* 配置区 */
    float kp;
    float ki;
    float kd;
    float dt_s;               /* 默认名义控制周期，单位 s */
    float i_out_min;          /* 积分输出下限，单位 [U] */
    float i_out_max;          /* 积分输出上限，单位 [U] */
    float integral_split_min; /* 积分分离误差下限，单位 [X]；超界时仅冻结同向增大、允许向 0 退饱和 */
    float integral_split_max; /* 积分分离误差上限，单位 [X]；超界时仅冻结同向增大、允许向 0 退饱和 */
    float output_min;         /* 总输出下限，单位 [U] */
    float output_max;         /* 总输出上限，单位 [U] */
    /* 观测区 */
    float ref;                /* 期望值（设定值），单位 [X] */
    float fdb;                /* 反馈值（测量值），单位 [X] */
    float error;              /* 当前误差，单位 [X] */
    float p_out;              /* 比例项输出，单位 [U] */
    float i_out;              /* 积分项输出（直接作为积分状态），单位 [U] */
    float d_out;              /* 微分项输出，单位 [U] */
    float output;             /* 限幅后的总输出，单位 [U] */
    /* 诊断/状态区 */
    float last_error;         /* 上拍误差；NaN 表示初态或复位后首拍不计误差差分 */
    int8_t ext_sat;           /* 外部执行器饱和方向：+1 正向饱和，-1 负向饱和，0 未饱和 */
    bool i_frozen;            /* 本拍积分是否被冻结 */
} pid_calculator_t;

/* 标准位置式 PID（误差微分 + i_out 限幅与输出饱和条件积分）。 */
typedef struct
{
    /* 配置区 */
    float kp;
    float ki;
    float kd;
    float dt_s;               /* 默认名义控制周期，单位 s */
    float i_out_min;          /* 积分输出下限，单位 [U] */
    float i_out_max;          /* 积分输出上限，单位 [U] */
    float output_min;         /* 总输出下限，单位 [U] */
    float output_max;         /* 总输出上限，单位 [U] */
    /* 观测区 */
    float ref;                /* 期望值，单位 [X] */
    float fdb;                /* 反馈值，单位 [X] */
    float error;              /* 当前误差 ref - fdb，单位 [X] */
    float p_out;              /* 比例项输出，单位 [U] */
    float i_out;              /* 积分项输出，单位 [U] */
    float d_out;              /* 微分项输出，单位 [U] */
    float output;             /* 限幅后的总输出，单位 [U] */
    /* 诊断/状态区 */
    float last_error;         /* 上拍误差；NaN 表示首拍不计微分 */
    bool i_frozen;            /* 本拍积分是否因输出饱和被冻结 */
} pid_position_t;

/* 设定值微分前馈 PID（在标准位置式基础上叠加 ff_out = kf * d(ref)/dt）。 */
typedef struct
{
    /* 配置区 */
    float kp;
    float ki;
    float kd;
    float kf;                 /* 设定值变化率前馈增益，单位 [U]·s/[X] */
    float dt_s;               /* 默认名义控制周期，单位 s */
    float i_out_min;          /* 积分输出下限，单位 [U] */
    float i_out_max;          /* 积分输出上限，单位 [U] */
    float output_min;         /* 总输出下限，单位 [U] */
    float output_max;         /* 总输出上限，单位 [U] */
    /* 观测区 */
    float ref;                /* 期望值，单位 [X] */
    float fdb;                /* 反馈值，单位 [X] */
    float error;              /* 当前误差 ref - fdb，单位 [X] */
    float p_out;              /* 比例项输出，单位 [U] */
    float i_out;              /* 积分项输出，单位 [U] */
    float d_out;              /* 微分项输出，单位 [U] */
    float ff_out;             /* 前馈项输出，单位 [U] */
    float output;             /* 限幅后的总输出，单位 [U] */
    /* 诊断/状态区 */
    float last_error;         /* 上拍误差；NaN 表示首拍不计微分 */
    float last_ref;           /* 上拍期望值；NaN 表示首拍不计前馈 */
    bool i_frozen;            /* 本拍积分是否因输出饱和被冻结 */
} pid_ffb_t;

/* 微分先行位置式 PID（Derivative on Measurement，d_out = -kd * d(fdb)/dt，消除设定值阶跃微分冲击）。 */
typedef struct
{
    /* 配置区 */
    float kp;
    float ki;
    float kd;
    float dt_s;               /* 默认名义控制周期，单位 s */
    float i_out_min;          /* 积分输出下限，单位 [U] */
    float i_out_max;          /* 积分输出上限，单位 [U] */
    float output_min;         /* 总输出下限，单位 [U] */
    float output_max;         /* 总输出上限，单位 [U] */
    /* 观测区 */
    float ref;                /* 期望值，单位 [X] */
    float fdb;                /* 反馈值，单位 [X] */
    float error;              /* 当前误差 ref - fdb，单位 [X] */
    float p_out;              /* 比例项输出，单位 [U] */
    float i_out;              /* 积分项输出，单位 [U] */
    float d_out;              /* 微分先行输出，单位 [U] */
    float output;             /* 限幅后的总输出，单位 [U] */
    /* 诊断/状态区 */
    float last_fdb;           /* 上拍反馈值；NaN 表示首拍不计微分 */
    bool i_frozen;            /* 本拍积分是否因输出饱和被冻结 */
} pid_dom_t;

/* 增量式 PID（输出本拍控制增量 increment；首拍/次拍递推与位置式等价且无微分冲击）。 */
typedef struct
{
    /* 配置区 */
    float kp;
    float ki;
    float kd;
    float dt_s;               /* 默认名义控制周期，单位 s */
    float output_min;         /* 单拍增量下限，单位 [U] */
    float output_max;         /* 单拍增量上限，单位 [U] */
    /* 观测区 */
    float ref;                /* 期望值，单位 [X] */
    float fdb;                /* 反馈值，单位 [X] */
    float error;              /* 当前误差 ref - fdb，单位 [X] */
    float p_out;              /* 比例增量项，单位 [U] */
    float i_out;              /* 积分增量项，单位 [U] */
    float d_out;              /* 微分增量项，单位 [U] */
    float increment;          /* 限幅后的单拍控制增量，单位 [U] */
    /* 诊断/状态区 */
    float last_error;         /* e_{k-1}；NaN 表示复位后首拍 */
    float prev_error;         /* e_{k-2}；NaN 表示复位后前两拍 */
} pid_increment_t;

/* --- pid_calculator_t 接口 --- */
/* 初始化增益与名义周期 dt_s（s），全部限幅设为 ±FLT_MAX 并清空运行状态。 */
void pid_calculator_init(pid_calculator_t *pid, float kp, float ki, float kd, float dt_s);
/* 配置积分输出限幅、积分分离区间与总输出限幅；每对须满足 min <= max。 */
void pid_calculator_set_limits(pid_calculator_t *pid, float i_out_min, float i_out_max,
                               float split_min, float split_max,
                               float output_min, float output_max);
/* 上报外部执行器饱和方向（如 QCP 裁剪或电调满额）：+1 正向、-1 负向、0 未饱和。 */
void pid_calculator_set_ext_sat(pid_calculator_t *pid, int8_t sat_dir);
/* 清空运行状态与饱和标志，保留参数与限幅配置。 */
void pid_calculator_reset(pid_calculator_t *pid);
/* 固定名义周期常规入口（error = ref - fdb，使用 pid->dt_s）。 */
float pid_calculator_calculate(pid_calculator_t *pid, float ref, float fdb);
/* 变步长常规入口（error = ref - fdb，使用传入 dt_s）。 */
float pid_calculator_calculate_dt(pid_calculator_t *pid, float ref, float fdb, float dt_s);
/* 固定名义周期自定义误差入口（如已回绕角度误差），同步记录 ref/fdb。 */
float pid_calculator_update_error(pid_calculator_t *pid, float ref, float fdb, float error);
/* 变步长自定义误差入口，同步记录 ref/fdb。 */
float pid_calculator_update_error_dt(pid_calculator_t *pid, float ref, float fdb, float error, float dt_s);
/* 固定名义周期实测速率微分入口（完整 P+I+D，强制 error = ref - fdb 且 d_out = -kd * fdb_rate）。 */
float pid_calculator_calculate_rate(pid_calculator_t *pid, float ref, float fdb, float fdb_rate);
/* 变步长实测速率微分入口（完整 P+I+D，强制 error = ref - fdb 且 d_out = -kd * fdb_rate）。 */
float pid_calculator_calculate_rate_dt(pid_calculator_t *pid, float ref, float fdb, float fdb_rate, float dt_s);

/* --- pid_position_t 接口 --- */
void pid_position_init(pid_position_t *pid, float kp, float ki, float kd, float dt_s);
void pid_position_set_limits(pid_position_t *pid, float i_out_min, float i_out_max,
                             float output_min, float output_max);
void pid_position_reset(pid_position_t *pid);
float pid_position_calculate(pid_position_t *pid, float ref, float fdb);
float pid_position_calculate_dt(pid_position_t *pid, float ref, float fdb, float dt_s);

/* --- pid_ffb_t 接口 --- */
void pid_ffb_init(pid_ffb_t *pid, float kp, float ki, float kd, float kf, float dt_s);
void pid_ffb_set_limits(pid_ffb_t *pid, float i_out_min, float i_out_max,
                        float output_min, float output_max);
void pid_ffb_reset(pid_ffb_t *pid);
float pid_ffb_calculate(pid_ffb_t *pid, float ref, float fdb);
float pid_ffb_calculate_dt(pid_ffb_t *pid, float ref, float fdb, float dt_s);

/* --- pid_dom_t 接口 --- */
void pid_dom_init(pid_dom_t *pid, float kp, float ki, float kd, float dt_s);
void pid_dom_set_limits(pid_dom_t *pid, float i_out_min, float i_out_max,
                        float output_min, float output_max);
void pid_dom_reset(pid_dom_t *pid);
float pid_dom_calculate(pid_dom_t *pid, float ref, float fdb);
float pid_dom_calculate_dt(pid_dom_t *pid, float ref, float fdb, float dt_s);

/* --- pid_increment_t 接口 --- */
void pid_increment_init(pid_increment_t *pid, float kp, float ki, float kd, float dt_s);
void pid_increment_set_limits(pid_increment_t *pid, float output_min, float output_max);
void pid_increment_reset(pid_increment_t *pid);
float pid_increment_calculate(pid_increment_t *pid, float ref, float fdb);
float pid_increment_calculate_dt(pid_increment_t *pid, float ref, float fdb, float dt_s);

float float_constrain(float value, float min_value, float max_value);
float float_rounding(float value);

#endif
