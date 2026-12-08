#ifndef USER_PID_H
#define USER_PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float sample_period_s;
    float error;
    float previous_error;
    float integral;
    float output;
} pid_position_t;

typedef struct
{
    float kp;
    float ki;
    float kd;
    float kf;
    float integral_limit;
    float sample_period_s;
    float error;
    float previous_error;
    float integral;
    float previous_reference;
    float output;
} pid_ffb_t;


typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float sample_period_s;
    float error;
    float integral;
    float previous_feedback;
    float output;
} pid_dom_t;

typedef struct
{
    float kp;
    float ki;
    float kd;
    float sample_period_s;
    float error;
    float previous_error;
    float previous_previous_error;
    float increment;
} pid_increment_t;

/* sample_period_s 单位为秒；ki 作用于误差积分，kd 作用于每秒误差变化率。 */
void pid_position_init(pid_position_t *pid, float kp, float ki, float kd, float integral_limit,
                       float sample_period_s);
float pid_position_calculate(pid_position_t *pid, float feedback, float reference);

/* 前馈项为 kf * d(reference)/dt，kf 不隐含控制周期。 */
void pid_ffb_init(pid_ffb_t *pid, float kp, float ki, float kd, float kf, float integral_limit,
                  float sample_period_s);
float pid_ffb_calculate(pid_ffb_t *pid, float feedback, float reference);

/* 微分项使用测量值变化率，避免设定值阶跃引起微分冲击。 */
void pid_dom_init(pid_dom_t *pid, float kp, float ki, float kd, float integral_limit,
                  float sample_period_s);
float pid_dom_calculate(pid_dom_t *pid, float feedback, float reference);

void pid_increment_init(pid_increment_t *pid, float kp, float ki, float kd,
                        float sample_period_s);
float pid_increment_calculate(pid_increment_t *pid, float feedback, float reference);

/* 周期绑定型 PID（积分累加、微分取相邻差，不含采样时间）；限幅初值为 ±FLT_MAX。 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral_min;
    float integral_max;
    float integral_split_min; /* 积分分离下限 */
    float integral_split_max; /* 积分分离上限 */
    float output_min;
    float output_max;
    float last_error;         /* NaN 表示首拍不计微分 */
    float integral;
} pid_calculator_t;

void pid_calculator_init(pid_calculator_t *pid, float kp, float ki, float kd);
void pid_calculator_reset(pid_calculator_t *pid);
/* error 非有限值时返回 NaN 且不改内部状态。 */
float pid_calculator_update(pid_calculator_t *pid, float error);

float float_constrain(float value, float min_value, float max_value);
float float_rounding(float value);

#endif
