#!/usr/bin/env python3
"""真实 heater.c 温控故障锁存、瞬态无效计数与超温粘滞回归；HAL TIM 使用桩。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

tim_stub = r'''
#ifndef TEST_TIM_H
#define TEST_TIM_H
#include <stdint.h>

typedef enum
{
    HAL_OK = 0,
    HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef struct
{
    uint32_t arr;
    uint32_t ccr1;
} TIM_HandleTypeDef;

#define TIM_CHANNEL_1 0U

extern TIM_HandleTypeDef htim10;

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare);
uint32_t __HAL_TIM_GET_AUTORELOAD(const TIM_HandleTypeDef *htim);

#endif
'''

test_source = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bias_config.h"
#include "heater.h"
#include "tim.h"

TIM_HandleTypeDef htim10 = {.arr = 1999U, .ccr1 = 123U};
static bool pwm_start_fail = false;
static unsigned pwm_start_calls = 0U;

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    assert(htim == &htim10 && channel == TIM_CHANNEL_1);
    pwm_start_calls++;
    return pwm_start_fail ? HAL_ERROR : HAL_OK;
}

void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare)
{
    assert(htim == &htim10 && channel == TIM_CHANNEL_1);
    htim->ccr1 = compare;
}

uint32_t __HAL_TIM_GET_AUTORELOAD(const TIM_HandleTypeDef *htim)
{
    assert(htim == &htim10);
    return htim->arr;
}

static void check_init_fault_and_recovery(void)
{
    heater_status_t st;

    pwm_start_fail = true;
    pwm_start_calls = 0U;
    htim10.ccr1 = 500U;
    assert(!heater_init());
    assert(pwm_start_calls == 1U && htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_INIT && st.invalid_streak == 0U);
    assert(!st.has_valid_temp && st.last_output == 0.0f);

    /* INIT 故障期间更新与报读错均保持 0 输出并维持 INIT 故障码。 */
    assert(!heater_update(25.0f, 0.25f));
    assert(!heater_report_read_error());
    assert(htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_INIT);

    /* heater_init 可重试清除 INIT 故障。 */
    pwm_start_fail = false;
    assert(heater_init());
    assert(pwm_start_calls == 2U && htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 0U && !st.has_valid_temp);
}

static void check_transient_invalid_and_integral_retention(void)
{
    heater_status_t st;

    assert(heater_init());
    /* 先加热若干拍，使积分项非零且输出在未饱和区，便于检验瞬态无效不丢积分。 */
    const float t_mild = TEMP_TARGET_C - 0.8f;
    assert(heater_update(t_mild, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.has_valid_temp && !st.temp_in_tol);
    assert(st.last_valid_temp_c == t_mild && st.last_output > 0.0f && htim10.ccr1 > 0U);
    const float out_step1 = st.last_output;

    /* 单次 NaN：当拍 PWM=0、返回 true、streak=1，不锁存。 */
    assert(heater_update(NAN, 0.25f));
    assert(htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 1U && st.last_output == 0.0f);

    /* 有效读数恢复：streak 清零，积分保留使得本次输出高于首拍输出。 */
    assert(heater_update(t_mild, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 0U);
    assert(st.last_output > out_step1 && htim10.ccr1 > 0U);

    /* 覆盖各种瞬态无效输入：-40.1、125.1、+Inf、dt<=0、dt=NaN、read_error。 */
    const float invalid_temps[] = {-40.1f, 125.1f, INFINITY, -INFINITY};
    for (unsigned i = 0U; i < 4U; ++i)
    {
        assert(heater_update(invalid_temps[i], 0.25f));
        assert(htim10.ccr1 == 0U);
    }
    assert(heater_update(30.0f, 0.0f));
    assert(heater_update(30.0f, -0.1f));
    assert(heater_update(30.0f, NAN));
    assert(heater_report_read_error());
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 8U && htim10.ccr1 == 0U);

    /* 收到有效温度且位于目标容差内：streak 清零、temp_in_tol 为真。 */
    assert(heater_update(TEMP_TARGET_C, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 0U && st.temp_in_tol);

    /* 合法低温边界 -40.0f 有效不计错。 */
    assert(heater_update(-40.0f, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 0U && st.last_valid_temp_c == -40.0f);
}

static void check_streak_latch_and_shared_counter(void)
{
    heater_status_t st;

    assert(heater_init());
    /* 交替调用 heater_report_read_error 与 heater_update(NAN)：前 11 次不锁存。 */
    for (unsigned i = 0U; i < HEATER_INVALID_FAULT_LIMIT - 1U; ++i)
    {
        const bool ok = (i % 2U == 0U)
            ? heater_report_read_error()
            : heater_update(NAN, 0.25f);
        assert(ok);
        assert(htim10.ccr1 == 0U);
    }
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == HEATER_INVALID_FAULT_LIMIT - 1U);

    /* 第 12 次触发 HEATER_FAULT_SENSOR_STREAK 锁存。 */
    assert(!heater_report_read_error());
    assert(htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_SENSOR_STREAK
           && st.invalid_streak == HEATER_INVALID_FAULT_LIMIT
           && st.last_output == 0.0f);

    /* 锁存后即使给有效温度仍返回 false 且 PWM=0。 */
    assert(!heater_update(25.0f, 0.25f));
    assert(htim10.ccr1 == 0U);

    /* SENSOR_STREAK 可由 heater_init 清除。 */
    assert(heater_init());
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.invalid_streak == 0U);
    assert(heater_update(25.0f, 0.25f));
    assert(htim10.ccr1 > 0U);
}

static void check_overtemp_sticky_latch(void)
{
    heater_status_t st;

    assert(heater_init());
    assert(heater_update(25.0f, 0.25f));
    assert(htim10.ccr1 > 0U);

    /* 恰好等于 TEMP_LIMIT_C（60.0f），即使 dt 非法也优先锁存超温。 */
    assert(!heater_update(TEMP_LIMIT_C, 0.0f));
    assert(htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_OVERTEMP && st.last_output == 0.0f);

    /* 超温锁存不可由 heater_init 清除，且不再触发 PWM 启动。 */
    const unsigned starts_before = pwm_start_calls;
    htim10.ccr1 = 999U;
    assert(!heater_init());
    assert(pwm_start_calls == starts_before && htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_OVERTEMP && st.last_output == 0.0f);

    /* 后续 update / read_error 均保持超温故障码与 0 输出。 */
    assert(!heater_update(25.0f, 0.25f));
    assert(!heater_report_read_error());
    assert(htim10.ccr1 == 0U);
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_OVERTEMP);

    /* NULL 参数安全。 */
    heater_get_status(NULL);
}

static void check_target_temp_override(void)
{
    heater_status_t st;

    assert(heater_init());
    /* 0 °C = 主动关加热自然降温，不触发故障，temp_in_tol=false。 */
    heater_set_target_temp(0.0f);
    assert(heater_update(TEMP_TARGET_C, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.last_output == 0.0f && htim10.ccr1 == 0U && !st.temp_in_tol);

    /* 超上限 70 °C 必须钳位到 TEMP_LIMIT_C - 5 °C (55 °C)。 */
    heater_set_target_temp(70.0f);
    assert(heater_update(50.0f, 0.25f));
    assert(htim10.ccr1 > 0U);
    assert(heater_update(TEMP_LIMIT_C - 5.0f, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.temp_in_tol);

    /* 过低温 5 °C 钳位到 15 °C。 */
    heater_set_target_temp(5.0f);
    assert(heater_update(15.0f, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.temp_in_tol);

    /* <0 或 NaN 恢复默认 TEMP_TARGET_C。 */
    heater_set_target_temp(-1.0f);
    assert(heater_update(TEMP_TARGET_C, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.temp_in_tol);

    heater_set_target_temp(NAN);
    assert(heater_update(TEMP_TARGET_C, 0.25f));
    heater_get_status(&st);
    assert(st.fault == HEATER_FAULT_NONE && st.temp_in_tol);
}

int main(void)
{
    check_init_fault_and_recovery();
    check_transient_invalid_and_integral_retention();
    check_streak_latch_and_shared_counter();
    check_target_temp_override();
    check_overtemp_sticky_latch();
    puts("温控容错: INIT重试/瞬态无效保积分/12次交替计数锁存/目标覆盖安全钳位/超温粘滞全部通过");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="sentry-heater-") as tmp:
    directory = Path(tmp)
    (directory / "tim.h").write_text(tim_stub)
    (directory / "test.c").write_text(test_source)
    binary = directory / "heater_test"
    command = [
        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-fno-pie", "-no-pie",
        "-I", str(directory),
        "-I", str(ROOT / "user/control/heater"),
        "-I", str(ROOT / "user/control/imu"),
        str(ROOT / "user/control/heater/heater.c"),
        str(directory / "test.c"),
        "-lm", "-o", str(binary),
    ]
    subprocess.run(command, check=True)
    subprocess.run([str(binary)], check=True)
