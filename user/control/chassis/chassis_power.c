#include "chassis_power.h"

#include <math.h>

#include "chassis_power_config.h"
#include "pid.h"

_Static_assert(CHASSIS_POWER_K1 > 0.0f && CHASSIS_POWER_K2 >= 0.0f && CHASSIS_POWER_NO_LOAD_W >= 0.0f, "功率模型系数配置非法");
_Static_assert(CHASSIS_POWER_BUFFER_LIMIT_J > 0.0f, "虚拟缓冲能量上限须大于 0");
_Static_assert(CHASSIS_SUPERCAP_BOOST_FULL_ENERGY > CHASSIS_SUPERCAP_BOOST_START_ENERGY, "超电全开阈值须大于起始阈值");
_Static_assert(CHASSIS_MOTOR_TEMP_CUTOFF_C > CHASSIS_MOTOR_TEMP_DERATE_START_C, "电机温度截止阈值须大于起始降额阈值");

static float power_period_s;
static float virtual_buffer_j;  /* 虚拟缓冲能量 J */
static float expected_power_w;  /* 上一周期期望功率上限 W，作为虚拟缓冲积分基准 */

void chassis_power_init(float period_s)
{
    power_period_s = period_s;
    chassis_power_reset();
}

void chassis_power_reset(void)
{
    virtual_buffer_j = CHASSIS_POWER_BUFFER_LIMIT_J;
    expected_power_w = 0.0f;
}

float chassis_power_limit(bool power_unlimited, bool boost, const chassis_feedback_t *feedback)
{
    float power_limit_w = feedback->referee_online ? feedback->power_limit_w : CHASSIS_POWER_OFFLINE_LIMIT_W;

    /* boost：有请求且电容在线、无错误且 AB 输出已开启时，额外功率随电量在起始与全开阈值之间线性放开，
     * 电量不足时回落为基础上限；裁判离线不影响 boost。 */
    if (boost && feedback->supercap_enabled)
    {
        power_limit_w += CHASSIS_POWER_BOOST_EXCESS_W
            * float_constrain(((float)feedback->cap_energy - (float)CHASSIS_SUPERCAP_BOOST_START_ENERGY)
                              / (float)(CHASSIS_SUPERCAP_BOOST_FULL_ENERGY - CHASSIS_SUPERCAP_BOOST_START_ENERGY),
                              0.0f, 1.0f);
    }
    expected_power_w = power_limit_w;

    /* 电容在线时用实测功率积分；离线时用 C620 实际转矩电流和轮速按功率模型估算并乘保守裕量。 */
    float measured_power_w;
    if (feedback->supercap_online)
    {
        measured_power_w = feedback->chassis_power_w;
    }
    else
    {
        float motor_power_w = CHASSIS_POWER_NO_LOAD_W;
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            const float torque_nm = (float)feedback->motors[i].torque_current / CHASSIS_MOTOR_RAW_PER_NM;
            const float speed_rad_s = feedback->motors[i].speed_rad_s;
            motor_power_w += CHASSIS_POWER_K1 * torque_nm * torque_nm
                + torque_nm * speed_rad_s
                + CHASSIS_POWER_K2 * speed_rad_s * speed_rad_s;
        }
        measured_power_w = fmaxf(motor_power_w, 0.0f) * CHASSIS_POWER_ESTIMATE_MARGIN;
    }

    virtual_buffer_j += power_period_s * (expected_power_w - measured_power_w);
    const float buffer_upper_j = feedback->referee_online
        ? fminf(feedback->buffer_energy_j, CHASSIS_POWER_BUFFER_LIMIT_J)
        : CHASSIS_POWER_BUFFER_LIMIT_J;
    virtual_buffer_j = float_constrain(virtual_buffer_j, 0.0f, buffer_upper_j);

    return power_unlimited ? CHASSIS_SUPPLY_POWER_LIMIT_W
        : power_limit_w * virtual_buffer_j / CHASSIS_POWER_BUFFER_LIMIT_J;
}

void chassis_power_protect(float wheel_output[CHASSIS_MOTOR_COUNT], const chassis_feedback_t *feedback)
{
    float peak_output = 0.0f;
    uint8_t peak_temperature_c = 0U;
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        peak_output = fmaxf(peak_output, fabsf(wheel_output[i]));
        if (feedback->motors[i].temperature_c > peak_temperature_c)
        {
            peak_temperature_c = feedback->motors[i].temperature_c;
        }
    }

    const float output_limit = CHASSIS_MOTOR_OUTPUT_LIMIT
        * float_constrain((CHASSIS_MOTOR_TEMP_CUTOFF_C - (float)peak_temperature_c)
                          / (CHASSIS_MOTOR_TEMP_CUTOFF_C - CHASSIS_MOTOR_TEMP_DERATE_START_C), 0.0f, 1.0f);
    if (peak_output > output_limit)
    {
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            wheel_output[i] *= output_limit / peak_output;
        }
    }
}
