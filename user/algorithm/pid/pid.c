#include "pid.h"

#include <float.h>
#include <math.h>
#include <stdint.h>

/* 统一条件积分更新：
 * - 分离区内且未同向饱和时正常累加；
 * - 分离区外或同向饱和时，冻结继续推大 |i_out| 的累加，但允许旧积分向 0 退饱和并止于 0。 */
static float pid_step_integral(float i_prev, float i_step, float base_out,
                               float i_out_min, float i_out_max,
                               float output_min, float output_max,
                               bool in_split, int8_t ext_sat, bool *frozen_out)
{
    i_prev = float_constrain(i_prev, i_out_min, i_out_max);
    const bool ext_blocked = (ext_sat > 0 && i_step > 0.0f)
                          || (ext_sat < 0 && i_step < 0.0f);
    const bool unwind_pos = (i_prev > 0.0f && i_step < 0.0f);
    const bool unwind_neg = (i_prev < 0.0f && i_step > 0.0f);
    const bool unwinding = unwind_pos || unwind_neg;

    if (!unwinding)
    {
        if (!in_split || ext_blocked)
        {
            *frozen_out = true;
            return i_prev;
        }
        const float i_cand = float_constrain(i_prev + i_step, i_out_min, i_out_max);
        const float raw_cand = base_out + i_cand;
        const bool int_blocked = (raw_cand > output_max && i_step > 0.0f)
                              || (raw_cand < output_min && i_step < 0.0f);
        if (int_blocked)
        {
            *frozen_out = true;
            return i_prev;
        }
        *frozen_out = false;
        return i_cand;
    }

    /* 旧积分与本拍增量异号：允许立即向 0 退饱和；若处于分离区外或受饱和约束，则止于 0 不反跨。 */
    float i_raw = i_prev + i_step;
    const float i_zero_clamped = unwind_pos ? fmaxf(i_raw, 0.0f) : fminf(i_raw, 0.0f);
    if (!in_split || ext_blocked)
    {
        *frozen_out = false;
        return float_constrain(i_zero_clamped, i_out_min, i_out_max);
    }

    const float i_cand = float_constrain(i_raw, i_out_min, i_out_max);
    const float raw_cand = base_out + i_cand;
    const bool int_blocked = (raw_cand > output_max && i_step > 0.0f)
                          || (raw_cand < output_min && i_step < 0.0f);
    *frozen_out = false;
    if (int_blocked)
    {
        return float_constrain(i_zero_clamped, i_out_min, i_out_max);
    }
    return i_cand;
}

static float pid_calculator_step(pid_calculator_t *pid, float ref, float fdb, float error,
                                 float dt_s, bool use_fdb_rate, float fdb_rate)
{
    if (!isfinite(ref) || !isfinite(fdb) || !isfinite(error)
        || !isfinite(dt_s) || dt_s <= 0.0f
        || (use_fdb_rate && !isfinite(fdb_rate)))
    {
        return NAN;
    }

    const float p_out = pid->kp * error;
    const float d_out = use_fdb_rate
        ? (-pid->kd * fdb_rate)
        : (isnan(pid->last_error) ? 0.0f : pid->kd * (error - pid->last_error) / dt_s);
    const float i_step = pid->ki * error * dt_s;
    const bool in_split = (error > pid->integral_split_min) && (error < pid->integral_split_max);

    bool i_frozen = false;
    const float i_next = pid_step_integral(pid->i_out, i_step, p_out + d_out,
                                           pid->i_out_min, pid->i_out_max,
                                           pid->output_min, pid->output_max,
                                           in_split, pid->ext_sat, &i_frozen);
    const float output = float_constrain(p_out + i_next + d_out, pid->output_min, pid->output_max);

    pid->ref = ref;
    pid->fdb = fdb;
    pid->error = error;
    pid->last_error = error;
    pid->p_out = p_out;
    pid->i_out = i_next;
    pid->d_out = d_out;
    pid->output = output;
    pid->i_frozen = i_frozen;
    return output;
}

void pid_calculator_init(pid_calculator_t *pid, float kp, float ki, float kd, float dt_s)
{
    *pid = (pid_calculator_t){
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .dt_s = dt_s,
        .i_out_min = -FLT_MAX,
        .i_out_max = FLT_MAX,
        .integral_split_min = -FLT_MAX,
        .integral_split_max = FLT_MAX,
        .output_min = -FLT_MAX,
        .output_max = FLT_MAX,
    };
    pid_calculator_reset(pid);
}

void pid_calculator_set_limits(pid_calculator_t *pid, float i_out_min, float i_out_max,
                               float split_min, float split_max,
                               float output_min, float output_max)
{
    if (i_out_min <= i_out_max)
    {
        pid->i_out_min = i_out_min;
        pid->i_out_max = i_out_max;
        pid->i_out = float_constrain(pid->i_out, i_out_min, i_out_max);
    }
    if (split_min <= split_max)
    {
        pid->integral_split_min = split_min;
        pid->integral_split_max = split_max;
    }
    if (output_min <= output_max)
    {
        pid->output_min = output_min;
        pid->output_max = output_max;
    }
}

void pid_calculator_set_ext_sat(pid_calculator_t *pid, int8_t sat_dir)
{
    pid->ext_sat = (sat_dir > 0) ? 1 : ((sat_dir < 0) ? -1 : 0);
}

void pid_calculator_reset(pid_calculator_t *pid)
{
    pid->ref = 0.0f;
    pid->fdb = 0.0f;
    pid->error = 0.0f;
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->output = 0.0f;
    pid->last_error = NAN;
    pid->ext_sat = 0;
    pid->i_frozen = false;
}

float pid_calculator_calculate(pid_calculator_t *pid, float ref, float fdb)
{
    return pid_calculator_step(pid, ref, fdb, ref - fdb, pid->dt_s, false, 0.0f);
}

float pid_calculator_calculate_dt(pid_calculator_t *pid, float ref, float fdb, float dt_s)
{
    return pid_calculator_step(pid, ref, fdb, ref - fdb, dt_s, false, 0.0f);
}

float pid_calculator_update_error(pid_calculator_t *pid, float ref, float fdb, float error)
{
    return pid_calculator_step(pid, ref, fdb, error, pid->dt_s, false, 0.0f);
}

float pid_calculator_update_error_dt(pid_calculator_t *pid, float ref, float fdb, float error, float dt_s)
{
    return pid_calculator_step(pid, ref, fdb, error, dt_s, false, 0.0f);
}

float pid_calculator_calculate_rate(pid_calculator_t *pid, float ref, float fdb, float fdb_rate)
{
    return pid_calculator_step(pid, ref, fdb, ref - fdb, pid->dt_s, true, fdb_rate);
}

float pid_calculator_calculate_rate_dt(pid_calculator_t *pid, float ref, float fdb, float fdb_rate, float dt_s)
{
    return pid_calculator_step(pid, ref, fdb, ref - fdb, dt_s, true, fdb_rate);
}

/* --- pid_position_t --- */

void pid_position_init(pid_position_t *pid, float kp, float ki, float kd, float dt_s)
{
    *pid = (pid_position_t){
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .dt_s = dt_s,
        .i_out_min = -FLT_MAX,
        .i_out_max = FLT_MAX,
        .output_min = -FLT_MAX,
        .output_max = FLT_MAX,
    };
    pid_position_reset(pid);
}

void pid_position_set_limits(pid_position_t *pid, float i_out_min, float i_out_max,
                             float output_min, float output_max)
{
    if (i_out_min <= i_out_max)
    {
        pid->i_out_min = i_out_min;
        pid->i_out_max = i_out_max;
        pid->i_out = float_constrain(pid->i_out, i_out_min, i_out_max);
    }
    if (output_min <= output_max)
    {
        pid->output_min = output_min;
        pid->output_max = output_max;
    }
}

void pid_position_reset(pid_position_t *pid)
{
    pid->ref = 0.0f;
    pid->fdb = 0.0f;
    pid->error = 0.0f;
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->output = 0.0f;
    pid->last_error = NAN;
    pid->i_frozen = false;
}

float pid_position_calculate_dt(pid_position_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb) || !isfinite(dt_s) || dt_s <= 0.0f)
    {
        return NAN;
    }

    const float error = ref - fdb;
    const float p_out = pid->kp * error;
    const float d_out = isnan(pid->last_error) ? 0.0f : pid->kd * (error - pid->last_error) / dt_s;
    const float i_step = pid->ki * error * dt_s;

    bool i_frozen = false;
    const float i_next = pid_step_integral(pid->i_out, i_step, p_out + d_out,
                                           pid->i_out_min, pid->i_out_max,
                                           pid->output_min, pid->output_max,
                                           true, 0, &i_frozen);
    const float output = float_constrain(p_out + i_next + d_out, pid->output_min, pid->output_max);

    pid->ref = ref;
    pid->fdb = fdb;
    pid->error = error;
    pid->p_out = p_out;
    pid->i_out = i_next;
    pid->d_out = d_out;
    pid->output = output;
    pid->last_error = error;
    pid->i_frozen = i_frozen;
    return output;
}

float pid_position_calculate(pid_position_t *pid, float ref, float fdb)
{
    return pid_position_calculate_dt(pid, ref, fdb, pid->dt_s);
}

/* --- pid_ffb_t --- */

void pid_ffb_init(pid_ffb_t *pid, float kp, float ki, float kd, float kf, float dt_s)
{
    *pid = (pid_ffb_t){
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .kf = kf,
        .dt_s = dt_s,
        .i_out_min = -FLT_MAX,
        .i_out_max = FLT_MAX,
        .output_min = -FLT_MAX,
        .output_max = FLT_MAX,
    };
    pid_ffb_reset(pid);
}

void pid_ffb_set_limits(pid_ffb_t *pid, float i_out_min, float i_out_max,
                        float output_min, float output_max)
{
    if (i_out_min <= i_out_max)
    {
        pid->i_out_min = i_out_min;
        pid->i_out_max = i_out_max;
        pid->i_out = float_constrain(pid->i_out, i_out_min, i_out_max);
    }
    if (output_min <= output_max)
    {
        pid->output_min = output_min;
        pid->output_max = output_max;
    }
}

void pid_ffb_reset(pid_ffb_t *pid)
{
    pid->ref = 0.0f;
    pid->fdb = 0.0f;
    pid->error = 0.0f;
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->ff_out = 0.0f;
    pid->output = 0.0f;
    pid->last_error = NAN;
    pid->last_ref = NAN;
    pid->i_frozen = false;
}

float pid_ffb_calculate_dt(pid_ffb_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb) || !isfinite(dt_s) || dt_s <= 0.0f)
    {
        return NAN;
    }

    const float error = ref - fdb;
    const float p_out = pid->kp * error;
    const float d_out = isnan(pid->last_error) ? 0.0f : pid->kd * (error - pid->last_error) / dt_s;
    const float ff_out = isnan(pid->last_ref) ? 0.0f : pid->kf * (ref - pid->last_ref) / dt_s;
    const float i_step = pid->ki * error * dt_s;

    bool i_frozen = false;
    const float i_next = pid_step_integral(pid->i_out, i_step, p_out + d_out + ff_out,
                                           pid->i_out_min, pid->i_out_max,
                                           pid->output_min, pid->output_max,
                                           true, 0, &i_frozen);
    const float output = float_constrain(p_out + i_next + d_out + ff_out, pid->output_min, pid->output_max);

    pid->ref = ref;
    pid->fdb = fdb;
    pid->error = error;
    pid->p_out = p_out;
    pid->i_out = i_next;
    pid->d_out = d_out;
    pid->ff_out = ff_out;
    pid->output = output;
    pid->last_error = error;
    pid->last_ref = ref;
    pid->i_frozen = i_frozen;
    return output;
}

float pid_ffb_calculate(pid_ffb_t *pid, float ref, float fdb)
{
    return pid_ffb_calculate_dt(pid, ref, fdb, pid->dt_s);
}

/* --- pid_dom_t --- */

void pid_dom_init(pid_dom_t *pid, float kp, float ki, float kd, float dt_s)
{
    *pid = (pid_dom_t){
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .dt_s = dt_s,
        .i_out_min = -FLT_MAX,
        .i_out_max = FLT_MAX,
        .output_min = -FLT_MAX,
        .output_max = FLT_MAX,
    };
    pid_dom_reset(pid);
}

void pid_dom_set_limits(pid_dom_t *pid, float i_out_min, float i_out_max,
                        float output_min, float output_max)
{
    if (i_out_min <= i_out_max)
    {
        pid->i_out_min = i_out_min;
        pid->i_out_max = i_out_max;
        pid->i_out = float_constrain(pid->i_out, i_out_min, i_out_max);
    }
    if (output_min <= output_max)
    {
        pid->output_min = output_min;
        pid->output_max = output_max;
    }
}

void pid_dom_reset(pid_dom_t *pid)
{
    pid->ref = 0.0f;
    pid->fdb = 0.0f;
    pid->error = 0.0f;
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->output = 0.0f;
    pid->last_fdb = NAN;
    pid->i_frozen = false;
}

float pid_dom_calculate_dt(pid_dom_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb) || !isfinite(dt_s) || dt_s <= 0.0f)
    {
        return NAN;
    }

    const float error = ref - fdb;
    const float p_out = pid->kp * error;
    const float d_out = isnan(pid->last_fdb) ? 0.0f : -pid->kd * (fdb - pid->last_fdb) / dt_s;
    const float i_step = pid->ki * error * dt_s;

    bool i_frozen = false;
    const float i_next = pid_step_integral(pid->i_out, i_step, p_out + d_out,
                                           pid->i_out_min, pid->i_out_max,
                                           pid->output_min, pid->output_max,
                                           true, 0, &i_frozen);
    const float output = float_constrain(p_out + i_next + d_out, pid->output_min, pid->output_max);

    pid->ref = ref;
    pid->fdb = fdb;
    pid->error = error;
    pid->p_out = p_out;
    pid->i_out = i_next;
    pid->d_out = d_out;
    pid->output = output;
    pid->last_fdb = fdb;
    pid->i_frozen = i_frozen;
    return output;
}

float pid_dom_calculate(pid_dom_t *pid, float ref, float fdb)
{
    return pid_dom_calculate_dt(pid, ref, fdb, pid->dt_s);
}

/* --- pid_increment_t --- */

void pid_increment_init(pid_increment_t *pid, float kp, float ki, float kd, float dt_s)
{
    *pid = (pid_increment_t){
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .dt_s = dt_s,
        .output_min = -FLT_MAX,
        .output_max = FLT_MAX,
    };
    pid_increment_reset(pid);
}

void pid_increment_set_limits(pid_increment_t *pid, float output_min, float output_max)
{
    if (output_min <= output_max)
    {
        pid->output_min = output_min;
        pid->output_max = output_max;
    }
}

void pid_increment_reset(pid_increment_t *pid)
{
    pid->ref = 0.0f;
    pid->fdb = 0.0f;
    pid->error = 0.0f;
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->increment = 0.0f;
    pid->last_error = NAN;
    pid->prev_error = NAN;
}

float pid_increment_calculate_dt(pid_increment_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb) || !isfinite(dt_s) || dt_s <= 0.0f)
    {
        return NAN;
    }

    const float error = ref - fdb;
    const float i_out = pid->ki * error * dt_s;
    float p_out;
    float d_out;
    if (isnan(pid->last_error))
    {
        /* 首拍：等价于位置式首拍（无微分冲击）。 */
        p_out = pid->kp * error;
        d_out = 0.0f;
    }
    else if (isnan(pid->prev_error))
    {
        /* 次拍：首拍微分量为 0，故微分增量即本拍一阶微分。 */
        p_out = pid->kp * (error - pid->last_error);
        d_out = pid->kd * (error - pid->last_error) / dt_s;
    }
    else
    {
        p_out = pid->kp * (error - pid->last_error);
        d_out = pid->kd * (error - 2.0f * pid->last_error + pid->prev_error) / dt_s;
    }
    const float increment = float_constrain(p_out + i_out + d_out, pid->output_min, pid->output_max);

    pid->ref = ref;
    pid->fdb = fdb;
    pid->error = error;
    pid->p_out = p_out;
    pid->i_out = i_out;
    pid->d_out = d_out;
    pid->increment = increment;
    pid->prev_error = pid->last_error;
    pid->last_error = error;
    return increment;
}

float pid_increment_calculate(pid_increment_t *pid, float ref, float fdb)
{
    return pid_increment_calculate_dt(pid, ref, fdb, pid->dt_s);
}

float float_constrain(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

float float_rounding(float value)
{
    if (value >= 0.0f)
    {
        return (float)((int32_t)(value + 0.5f));
    }
    return (float)((int32_t)(value - 0.5f));
}
