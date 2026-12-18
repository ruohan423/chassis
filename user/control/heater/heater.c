#include "heater.h"

#include <math.h>
#include <stddef.h>

#include "bias_config.h"
#include "tim.h"

typedef struct
{
    float max_out;
    float integral_limit;
    float kp;
    float ki;
    float kd;
    float ref;
    float fdb;
    float error;
    float integral;
    float previous_error;
    float output;
} heater_pid_t;

static heater_pid_t heater_pid;
static heater_status_t heater_state;
static volatile float heater_target_c = TEMP_TARGET_C;
static volatile bool heater_passive_cool;

static float heater_active_target(void)
{
    return heater_target_c;
}

static float heater_pid_calculate(float temperature_c, float sample_period_s);
static void heater_fault_latch(heater_fault_t fault);
static bool heater_invalid_cycle(void);

bool heater_init(void)
{
    if (heater_state.fault == HEATER_FAULT_OVERTEMP)
    {
        heater_stop();
        return false;
    }

    heater_pid = (heater_pid_t){
        .max_out = HEATER_OUT_MAX,
        .integral_limit = HEATER_OUT_MAX * HEATER_INTEGRAL_LIMIT_RATIO,
        .kp = HEATER_KP,
        .ki = HEATER_KI,
        .kd = HEATER_KD,
    };
    heater_state = (heater_status_t){0};
    heater_target_c = TEMP_TARGET_C;
    heater_passive_cool = false;

    heater_stop();
    if (HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1) != HAL_OK)
    {
        heater_state.fault = HEATER_FAULT_INIT;
        return false;
    }
    return true;
}

bool heater_update(float temperature_c, float sample_period_s)
{
    if (heater_state.fault != HEATER_FAULT_NONE)
    {
        heater_stop();
        return false;
    }

    if (isfinite(temperature_c) && temperature_c >= TEMP_LIMIT_C && temperature_c <= 125.0f)
    {
        heater_fault_latch(HEATER_FAULT_OVERTEMP);
        return false;
    }
    if (!isfinite(temperature_c) || temperature_c < -40.0f || temperature_c > 125.0f
        || !isfinite(sample_period_s) || sample_period_s <= 0.0f)
    {
        return heater_invalid_cycle();
    }

    const float target_c = heater_active_target();
    const bool passive_cool = heater_passive_cool;
    heater_state.invalid_streak = 0U;
    heater_state.has_valid_temp = true;
    heater_state.last_valid_temp_c = temperature_c;

    if (passive_cool)
    {
        heater_state.temp_in_tol = false;
        heater_pid.integral = 0.0f;
        heater_pid.previous_error = 0.0f;
        heater_pid.output = 0.0f;
        heater_stop();
        return true;
    }

    heater_state.temp_in_tol = fabsf(temperature_c - target_c) <= TEMP_TOL_C;

    const float output = heater_pid_calculate(temperature_c, sample_period_s);
    heater_state.last_output = output;
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1,
                         (uint16_t)(output / HEATER_OUT_MAX
                                    * (float)__HAL_TIM_GET_AUTORELOAD(&htim10) + 0.5f));
    return true;
}

bool heater_report_read_error(void)
{
    if (heater_state.fault != HEATER_FAULT_NONE)
    {
        heater_stop();
        return false;
    }
    return heater_invalid_cycle();
}

void heater_stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0U);
    heater_state.last_output = 0.0f;
}

void heater_get_status(heater_status_t *out)
{
    if (out != NULL)
    {
        *out = heater_state;
    }
}

void heater_set_target_temp(float target_c)
{
    if (!isfinite(target_c) || target_c < 0.0f)
    {
        heater_target_c = TEMP_TARGET_C;
        heater_passive_cool = false;
        return;
    }
    if (target_c == 0.0f)
    {
        heater_passive_cool = true;
        return;
    }
    const float max_safe = TEMP_LIMIT_C - 5.0f;
    heater_target_c = fminf(fmaxf(target_c, 15.0f), max_safe);
    heater_passive_cool = false;
}

static void heater_fault_latch(heater_fault_t fault)
{
    heater_state.fault = fault;
    heater_pid.ref = heater_active_target();
    heater_pid.fdb = 0.0f;
    heater_pid.error = 0.0f;
    heater_pid.integral = 0.0f;
    heater_pid.previous_error = 0.0f;
    heater_pid.output = 0.0f;
    heater_stop();
}

static bool heater_invalid_cycle(void)
{
    /* 瞬态无效当拍关断输出但保留积分，连续达到门限才锁存故障。 */
    heater_stop();
    if (heater_state.invalid_streak < UINT8_MAX)
    {
        heater_state.invalid_streak++;
    }
    if (heater_state.invalid_streak >= HEATER_INVALID_FAULT_LIMIT)
    {
        heater_fault_latch(HEATER_FAULT_SENSOR_STREAK);
        return false;
    }
    return true;
}

static float heater_pid_calculate(float temperature_c, float sample_period_s)
{
    float unsaturated_output;
    float integral_candidate;
    float error;
    float derivative;

    const float target_c = heater_active_target();
    error = target_c - temperature_c;
    derivative = (error - heater_pid.previous_error) / sample_period_s;
    integral_candidate = heater_pid.integral + heater_pid.ki * error * sample_period_s;
    integral_candidate = fminf(fmaxf(integral_candidate, -heater_pid.integral_limit),
                               heater_pid.integral_limit);
    unsaturated_output = heater_pid.kp * error + integral_candidate + heater_pid.kd * derivative;

    /* 单向加热输出的上下限均参与抗积分饱和。 */
    if ((unsaturated_output > heater_pid.max_out && error > 0.0f)
        || (unsaturated_output < 0.0f && error < 0.0f))
    {
        unsaturated_output = heater_pid.kp * error + heater_pid.integral
            + heater_pid.kd * derivative;
    }
    else
    {
        heater_pid.integral = integral_candidate;
    }

    heater_pid.ref = target_c;
    heater_pid.fdb = temperature_c;
    heater_pid.error = error;
    heater_pid.previous_error = error;
    heater_pid.output = fminf(fmaxf(unsaturated_output, 0.0f), heater_pid.max_out);
    return heater_pid.output;
}
