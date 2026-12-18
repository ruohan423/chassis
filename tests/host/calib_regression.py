#!/usr/bin/env python3
"""真实校准任务创建、结果交接与INS启动回退回归；RTOS、硬件及校准判据使用桩。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
module = ROOT / "user/calib/imu_calib/calib_task.c"
text = module.read_text()
assert "calib_taskHandle" not in text and "osThreadFlags" not in text
assert "osMutex" not in text
ins = (ROOT / "user/task/ins_task/ins_task.c").read_text()
start = ins.index("static bool startup_ready(void)\n{")
end = ins.index("\nstatic void quat_to_euler", start)
startup = ins[start:end]

cmsis = r'''
#ifndef TEST_CMSIS_H
#define TEST_CMSIS_H
#include <stddef.h>
#include <stdint.h>
typedef void *osThreadId_t;
typedef void (*osThreadFunc_t)(void *);
typedef enum { osPriorityAboveNormal = 32 } osPriority_t;
typedef struct { const char *name; uint32_t attr_bits; void *cb_mem; uint32_t cb_size;
    void *stack_mem; uint32_t stack_size; osPriority_t priority; } osThreadAttr_t;
osThreadId_t osThreadNew(osThreadFunc_t function, void *argument, const osThreadAttr_t *attr);
_Noreturn void osThreadExit(void);
int32_t osKernelLock(void);
int32_t osKernelUnlock(void);
uint32_t osKernelGetTickCount(void);
void osDelay(uint32_t ticks);
void osDelayUntil(uint32_t tick);
#endif
'''
source = r'''
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "bias_config.h"
#include "calib_config.h"
#undef CAL_ON_STARTUP
#define CAL_ON_STARTUP TEST_CAL_ON
#include "calibration_session.h"
#include "buzzer.h"
#include "heater.h"
#include "cmsis_os2.h"
static unsigned create_calls, exit_calls, lock_depth, delays, samples, heater_calls, stop_calls, tones;
static unsigned drdy_calls, accel_calls, bind_calls, unbind_calls, selftest_init_calls, fallback_init_calls;
static unsigned temp_read_calls, heater_update_calls, heater_err_calls, nan_temp_pushes, valid_temp_pushes;
static uint32_t now;
static bool create_fail, heater_fail, buzzer_fail, sample_fail, heat_update_fail, immediate;
static bool selftest_fail, gyro_stall, exti_accel_ready, heat_err_latch;
static unsigned temp_fail_first_n, temp_fail_after_valid_n, required_samples;
static bool in_calib, drdy_bound, drdy_checked_this_tick;
static osThreadFunc_t pending;
static const osThreadAttr_t *attributes;
static jmp_buf task_exit;
static float gyro_bias[CAL_AXES], gyro_bias_sigma;
static void run_pending(void);
static bool startup_ready(void);
#include "calib_task.c"
'''
source += startup
source += r'''
int32_t osKernelLock(void) { assert(lock_depth == 0); lock_depth = 1; return 0; }
int32_t osKernelUnlock(void) { assert(lock_depth == 1); lock_depth = 0; return 0; }
uint32_t osKernelGetTickCount(void) { return now; }
static void assert_pending(void)
{
    assert(in_calib && !lock_depth);
    assert(!Calib_IsReady() && !Calib_IsFailed());
}
osThreadId_t osThreadNew(osThreadFunc_t function, void *argument, const osThreadAttr_t *attr)
{
    assert(!lock_depth && !in_calib && function == Calib_Task && argument == NULL);
    assert(strcmp(attr->name, "calib_task") == 0 && attr->stack_size == 2048);
    assert(attr->priority == osPriorityAboveNormal && attr->cb_mem == NULL && attr->stack_mem == NULL);
    create_calls++; attributes = attr;
    if (create_fail) return NULL;
    pending = function;
    if (immediate) run_pending();
    return (osThreadId_t)attr;
}
_Noreturn void osThreadExit(void)
{
    assert(in_calib && !lock_depth && (Calib_IsReady() != Calib_IsFailed()));
    exit_calls++; longjmp(task_exit, 1);
}
static void run_pending(void)
{
    assert(pending != NULL && !in_calib); in_calib = true;
    if (!setjmp(task_exit)) pending(NULL);
    pending = NULL; in_calib = false;
}
void osDelay(uint32_t ticks)
{
    assert(!in_calib && !lock_depth && ticks == 10 && pending != NULL);
    delays++; now += ticks; run_pending();
}
void osDelayUntil(uint32_t tick)
{
    (void)tick;
    assert(0 && "Calib_Task 应由 DRDY 中断驱动而非 osDelayUntil 轮询");
}
void ins_drdy_bind_current_task(void)
{
    assert_pending(); assert(!drdy_bound);
    drdy_bound = true; bind_calls++;
}
void ins_drdy_unbind_current_task(void)
{
    assert_pending(); assert(drdy_bound);
    drdy_bound = false; unbind_calls++;
}
bool ins_drdy_wait_gyro(uint32_t timeout_ms, uint32_t *gyro_cycles_out)
{
    assert_pending(); assert(drdy_bound && timeout_ms == 5U && gyro_cycles_out == NULL);
    drdy_checked_this_tick = false;
    if (gyro_stall)
    {
        now += timeout_ms;
        return false;
    }
    now += 1U;
    return true;
}
bool ins_drdy_take_accel(void)
{
    assert_pending(); assert(drdy_bound);
    if (exti_accel_ready)
    {
        drdy_checked_this_tick = true;
        return true;
    }
    return false;
}
bmi088_err_t bmi088_init(bool run_accel_selftest)
{
    assert_pending(); assert(!drdy_bound);
    if (run_accel_selftest)
    {
        selftest_init_calls++;
        return selftest_fail ? BMI088_ERR_BUS : BMI088_OK;
    }
    fallback_init_calls++;
    return BMI088_OK;
}
bool heater_init(void)
{
    assert(!lock_depth); heater_calls++;
    if (in_calib) assert_pending();
    return !heater_fail;
}
bool buzzer_init(void) { assert_pending(); return !buzzer_fail; }
void buzzer_play(buzzer_tone_t tone)
{
    assert_pending(); tones |= 1U << tone;
}
bool heater_update(float temperature, float dt)
{
    assert_pending(); assert(temperature == 36.0f && dt > 0);
    heater_update_calls++;
    return !heat_update_fail;
}
bool heater_report_read_error(void)
{
    assert_pending();
    heater_err_calls++;
    return !heat_err_latch;
}
void heater_stop(void) { assert_pending(); stop_calls++; }
bmi088_err_t bmi088_accel_drdy(bool *ready)
{
    assert_pending(); drdy_calls++; drdy_checked_this_tick = true; *ready = true; return BMI088_OK;
}
bmi088_err_t bmi088_read_accel(bmi088_sample_t *out)
{
    /* 验证 DRDY 必须在读取加速度寄存器之前检查。 */
    assert_pending(); assert(drdy_checked_this_tick); accel_calls++;
    out->data[0] = 0.0f; out->data[1] = 0.0f; out->data[2] = 9.80665f; out->saturated = false;
    return BMI088_OK;
}
bmi088_err_t bmi088_read_gyro(bmi088_sample_t *out)
{
    assert_pending(); samples++;
    for (unsigned i = 0; i < CAL_AXES; i++) out->data[i] = (float)i * 0.001f;
    out->saturated = false;
    return BMI088_OK;
}
bmi088_err_t bmi088_read_temp(float *temp_c)
{
    assert_pending();
    temp_read_calls++;
    if (temp_read_calls <= temp_fail_first_n)
    {
        return BMI088_ERR_BUS;
    }
    if (temp_fail_after_valid_n > 0U && temp_read_calls > temp_fail_first_n + 1U
        && temp_read_calls <= temp_fail_first_n + 1U + temp_fail_after_valid_n)
    {
        return BMI088_ERR_BUS;
    }
    *temp_c = 36.0f;
    return BMI088_OK;
}
void cal_session_default(cal_session_cfg_t *config) { assert_pending(); memset(config, 0, sizeof(*config)); }
void cal_session_init(cal_session_t *session, const cal_session_cfg_t *config)
{ assert_pending(); memset(session, 0, sizeof(*session)); session->config = *config; }
void cal_session_start(cal_session_t *session) { assert_pending(); session->state = CAL_SESSION_WARMUP; }
cal_status_t cal_session_push(cal_session_t *session, uint32_t tick, const float *gyro,
                             const float *accel, bool ready, float temp)
{
    assert_pending();
    assert(tick == now && gyro[2] == 0.002f);
    if (isnan(temp))
    {
        nan_temp_pushes++;
    }
    else
    {
        assert(temp == 36.0f);
        valid_temp_pushes++;
    }
    assert(ready == (exti_accel_ready || (samples == 1U && temp_fail_first_n == 0U)));
    if (ready) assert(accel[2] == 9.80665f);
    if (sample_fail) { session->state = CAL_SESSION_FAIL; return CAL_GYR_MOTION; }
    if (samples < required_samples) { session->state = CAL_SESSION_SAMPLE; return CAL_BUSY; }
    session->state = CAL_SESSION_DONE;
    session->result = (gyro_bias_t){.bias = {0.001f, -0.002f, 0.003f}, .sigma = 0.0005f};
    return CAL_OK;
}
cal_session_state_t cal_session_state(const cal_session_t *session) { assert_pending(); return session->state; }
const gyro_bias_t *cal_session_result(const cal_session_t *session)
{ assert_pending(); assert(session->state == CAL_SESSION_DONE); return &session->result; }
static void reset(void)
{
    assert(!in_calib && !drdy_bound && !lock_depth && pending == NULL);
    create_calls = exit_calls = delays = samples = heater_calls = stop_calls = tones = 0;
    drdy_calls = accel_calls = bind_calls = unbind_calls = selftest_init_calls = fallback_init_calls = 0;
    temp_read_calls = heater_update_calls = heater_err_calls = nan_temp_pushes = valid_temp_pushes = 0;
    drdy_checked_this_tick = false;
    create_fail = heater_fail = buzzer_fail = sample_fail = heat_update_fail = immediate = false;
    selftest_fail = gyro_stall = heat_err_latch = false; exti_accel_ready = true;
    temp_fail_first_n = 0U; temp_fail_after_valid_n = 0U; required_samples = 3U;
    calibration_ready = calibration_failed = false; now = 0; attributes = NULL;
    memset(gyro_bias, 0, sizeof(gyro_bias)); gyro_bias_sigma = 0;
}
static void assert_fixed(void)
{
    assert(gyro_bias[0] == GYR_BIAS_X && gyro_bias[1] == GYR_BIAS_Y && gyro_bias[2] == GYR_BIAS_Z);
    assert(gyro_bias_sigma == fmaxf(GYR_BIAS_PRIOR_SIGMA, GYRO_SIGMA_MIN));
    assert(GYR_BIAS_PRIOR_SIGMA > GYRO_SIGMA_MIN);
}
int main(void)
{
#if TEST_CAL_ON
    reset(); assert(Calib_TaskStart());
    assert(create_calls == 1 && !Calib_IsReady() && !Calib_IsFailed());
    run_pending(); assert(exit_calls == 1 && Calib_IsReady() && !Calib_IsFailed());
    assert(selftest_init_calls == 1 && fallback_init_calls == 0);
    assert(bind_calls == 1 && unbind_calls == 1 && !drdy_bound && drdy_calls == 0 && accel_calls == 3);
    Calib_GetBias(gyro_bias, &gyro_bias_sigma);
    assert(gyro_bias[0] == 0.001f && gyro_bias[1] == -0.002f && gyro_bias[2] == 0.003f);
    assert(gyro_bias_sigma == GYRO_SIGMA_MIN && !stop_calls);
    assert((tones & (1U << BUZZER_TONE_SUCCESS)) != 0 && attributes->stack_size == 2048);

    /* 首拍 EXTI 未置位加速度标志时，仅首拍通过 SPI ACC_STATUS 兜底一次。 */
    reset(); exti_accel_ready = false; assert(Calib_TaskStart());
    run_pending(); assert(Calib_IsReady() && drdy_calls == 1 && accel_calls == 1);

    reset(); assert(startup_ready() && delays == 1 && create_calls == 1 && exit_calls == 1);
    assert(gyro_bias[0] == 0.001f && gyro_bias_sigma == GYRO_SIGMA_MIN);
    reset(); immediate = true; assert(startup_ready() && !delays && exit_calls == 1 && Calib_IsReady());
    /* 高优先级线程可在创建函数返回前结束，不能在返回后清掉完成状态。 */
    for (unsigned failure = 0; failure < 7; failure++)
    {
        reset(); create_fail = failure == 0; heater_fail = failure == 1;
        buzzer_fail = failure == 2; sample_fail = failure == 3; heat_update_fail = failure == 4;
        selftest_fail = failure == 5; gyro_stall = failure == 6;
        assert(startup_ready()); assert_fixed();
        assert(create_calls == 1 && !Calib_IsReady() && Calib_IsFailed());
        assert(exit_calls == (create_fail ? 0U : 1U));
        assert(heater_calls == (create_fail ? 1U : 2U));
        assert(bind_calls == unbind_calls && !drdy_bound);
        if (selftest_fail) assert(selftest_init_calls == 1 && fallback_init_calls == 1 && bind_calls == 0);
        if (gyro_stall) assert(bind_calls == 1 && unbind_calls == 1 && samples == 0);
        assert(stop_calls == ((sample_fail || heat_update_fail || selftest_fail || gyro_stall) ? 1U : 0U));
        if (sample_fail || heat_update_fail || selftest_fail || gyro_stall)
            assert((tones & (1U << BUZZER_TONE_ERROR)) != 0);
    }

    /* !have_temp 期间读温受 250 ms 周期门控，不每 1 ms 读温；失败调 heater_report_read_error 不调 heater_update。 */
    reset(); temp_fail_first_n = 2U; assert(Calib_TaskStart());
    run_pending();
    assert(Calib_IsReady() && !Calib_IsFailed());
    assert(temp_read_calls == 3U && heater_err_calls == 2U && heater_update_calls == 1U);
    assert(valid_temp_pushes == 3U && nan_temp_pushes == 0U && now >= 500U);

    /* have_temp 后读温失败：该 250 ms 周期内不调 heater_update、调 heater_report_read_error，且推送 NAN。 */
    reset(); temp_fail_after_valid_n = 1U; required_samples = 510U; assert(Calib_TaskStart());
    run_pending();
    assert(Calib_IsReady() && !Calib_IsFailed());
    assert(temp_read_calls == 3U && heater_update_calls == 2U && heater_err_calls == 1U);
    assert(nan_temp_pushes == 250U && valid_temp_pushes == 260U);

    /* 读温失败触发加热器锁存（heater_report_read_error 返回 false）时退出校准并回退固定零偏。 */
    reset(); temp_fail_first_n = 1U; heat_err_latch = true;
    assert(startup_ready()); assert_fixed();
    assert(!Calib_IsReady() && Calib_IsFailed() && heater_calls == 2U);
    assert(heater_err_calls == 1U && heater_update_calls == 0U && stop_calls == 1U);
    assert((tones & (1U << BUZZER_TONE_ERROR)) != 0);

    puts("校准启动: 机械自检适配/失败恢复/DRDY绑定解绑/超时失联/首拍兜底/读温容错/结果交接全部通过");
#else
    reset(); assert(!Calib_TaskStart() && create_calls == 0);
    assert(startup_ready()); assert_fixed();
    assert(create_calls == 0 && samples == 0 && heater_calls == 1 && selftest_init_calls == 0);
    reset(); heater_fail = true; assert(!startup_ready() && create_calls == 0);
    puts("校准关闭: 不创建线程、不触发加速度计机械自检、固定零偏与既有加热失败返回保持通过");
#endif
    assert(!lock_depth && !in_calib && pending == NULL); return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="sentry-calib-") as tmp:
    directory = Path(tmp)
    (directory / "cmsis_os2.h").write_text(cmsis)
    (directory / "bmi088_driver.h").write_text(
        '#include <stdbool.h>\n#include <stdint.h>\n'
        'typedef enum { BMI088_OK = 0, BMI088_ERR_BUS } bmi088_err_t;\n'
        'typedef struct { float data[3]; bool saturated; } bmi088_sample_t;\n'
        'bmi088_err_t bmi088_init(bool run_accel_selftest);\n'
        'bmi088_err_t bmi088_accel_drdy(bool *ready);\n'
        'bmi088_err_t bmi088_read_accel(bmi088_sample_t *out);\n'
        'bmi088_err_t bmi088_read_gyro(bmi088_sample_t *out);\n'
        'bmi088_err_t bmi088_read_temp(float *temp_c);\n'
    )
    (directory / "test.c").write_text(source)
    includes = [directory] + [ROOT / path for path in (
        "user/task/ins_task", "user/control/imu", "user/calib", "user/calib/imu_calib",
        "user/module/buzzer", "user/control/heater",
    )]
    for enabled in (0, 1):
        binary = directory / f"calib-{enabled}"
        command = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                   "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie",
                   f"-DTEST_CAL_ON={enabled}"]
        command += [arg for path in includes for arg in ("-I", str(path))]
        command += [str(directory / "test.c"), "-lm", "-o", str(binary)]
        subprocess.run(command, check=True)
        subprocess.run([str(binary)], check=True)

    # 真实 calibration_session.c + calibration.c 对非有限温度（NAN）的预热与采样处理单测。
    session_test = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bias_config.h"
#include "imu_calib_config.h"
#include "calibration.h"
#include "calibration_session.h"

int main(void)
{
    cal_session_cfg_t cfg;
    cal_session_t session;
    const float gyr[3] = {0.001f, -0.002f, 0.003f};
    const float acc[3] = {0.0f, 0.0f, GRAVITY_MS2};
    uint32_t t = 0U;

    cal_session_default(&cfg);
    cfg.stable_n = 3U;
    cfg.obs_period_s = 0.01f;
    cfg.stationary.samples = 10U;
    cfg.stationary.duration_s = 0.01f;

    cal_session_init(&session, &cfg);
    cal_session_start(&session);

    /* 首拍建立 last_obs_ms；连续两次观测达标 -> stable_n == 2。 */
    assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    assert(session.stable_n == 2U && !session.has_ref_temp);

    /* 第 3 次观测时刻温度为 NAN：必须清零 stable_n 且不建立参考温度。 */
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, NAN) == CAL_BUSY);
    assert(session.stable_n == 0U && !session.has_ref_temp);
    assert(cal_session_state(&session) == CAL_SESSION_WARMUP);

    /* 连续 3 次有效观测建立参考温度。 */
    for (unsigned i = 0U; i < 3U; ++i)
    {
        t += 10U;
        assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    }
    assert(session.has_ref_temp && session.stable_n == 0U);
    assert(cal_session_state(&session) == CAL_SESSION_WARMUP);

    /* 阶段二收到 2 次有效 + 1 次 NAN：清零 stable_n，不进入采样。 */
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    assert(session.stable_n == 2U);
    t += 10U;
    assert(cal_session_push(&session, t, gyr, acc, true, NAN) == CAL_BUSY);
    assert(session.stable_n == 0U && cal_session_state(&session) == CAL_SESSION_WARMUP);

    /* 再次连续 3 次有效观测进入 CAL_SESSION_SAMPLE。 */
    for (unsigned i = 0U; i < 3U; ++i)
    {
        t += 10U;
        assert(cal_session_push(&session, t, gyr, acc, true, TEMP_TARGET_C) == CAL_BUSY);
    }
    assert(cal_session_state(&session) == CAL_SESSION_SAMPLE);

    /* 采样阶段混入 NAN 温度：跳过温度统计（不触发 CAL_TEMP，不污染 temp_count/mean/min/max）。 */
    cal_status_t st = CAL_BUSY;
    for (unsigned i = 0U; i < 10U; ++i)
    {
        t += 1U;
        const float sample_temp = (i % 2U == 0U) ? TEMP_TARGET_C : NAN;
        st = cal_session_push(&session, t, gyr, acc, true, sample_temp);
        if (i < 9U) assert(st == CAL_BUSY);
    }
    assert(st == CAL_OK && cal_session_state(&session) == CAL_SESSION_DONE);
    assert(session.gyro_cal.temp_count == 5U);
    assert(fabsf(session.gyro_cal.temp_mean - TEMP_TARGET_C) < 1e-5f);
    assert(session.gyro_cal.temp_min == TEMP_TARGET_C && session.gyro_cal.temp_max == TEMP_TARGET_C);
    const gyro_bias_t *res = cal_session_result(&session);
    assert(fabsf(res->ref_temp_c - TEMP_TARGET_C) < 1e-5f);
    assert(fabsf(res->bias[0] - 0.001f) < 1e-5f);
    assert(res->sigma == GYRO_SIGMA_MIN);

    /* 真实 calibration.c 零偏不确定度口径拆分验证：
     * 1) 默认单样本标准差验收上限为 CAL_GYR_SIGMA_MAX；
     * 2) 合格且非零单样本噪声（sigma≈0.00527 <= 0.0175）时 result->sigma 直接输出 GYRO_SIGMA_MIN；
     * 3) 单样本噪声超过 CAL_GYR_SIGMA_MAX（norm=0.025 <= 0.05，sigma≈0.02635 > 0.0175）返回 CAL_GYR_NOISE。 */
    gyro_cal_cfg_t cal_cfg;
    gyro_cal_t cal;
    gyro_bias_t bias_out;

    gyro_cal_default(&cal_cfg);
    assert(cal_cfg.max_gyr_sigma == CAL_GYR_SIGMA_MAX);
    cal_cfg.samples = 10U;
    cal_cfg.duration_s = 0.01f;

    gyro_cal_init(&cal, &cal_cfg);
    for (unsigned i = 0U; i < 10U; ++i)
    {
        const float sample_gyr[3] = {(i % 2U == 0U) ? 0.005f : -0.005f, 0.0f, 0.0f};
        const cal_status_t push_st = gyro_cal_push(&cal, 100U + i, sample_gyr, acc, true, TEMP_TARGET_C);
        assert(push_st == ((i == 9U) ? CAL_OK : CAL_BUSY));
    }
    assert(gyro_cal_finish(&cal, &bias_out) == CAL_OK);
    assert(fabsf(bias_out.bias[0]) < 1e-6f);
    assert(bias_out.sigma == GYRO_SIGMA_MIN);

    gyro_cal_init(&cal, &cal_cfg);
    for (unsigned i = 0U; i < 10U; ++i)
    {
        const float noisy_gyr[3] = {(i % 2U == 0U) ? 0.025f : -0.025f, 0.0f, 0.0f};
        const cal_status_t push_st = gyro_cal_push(&cal, 200U + i, noisy_gyr, acc, true, TEMP_TARGET_C);
        assert(push_st == ((i == 9U) ? CAL_OK : CAL_BUSY));
    }
    assert(gyro_cal_finish(&cal, &bias_out) == CAL_GYR_NOISE);

    puts("校准会话: 预热NAN清零stable_n/采样NAN跳过温度统计/零偏不确定度口径拆分全部通过");
    return 0;
}
'''
    (directory / "session_test.c").write_text(session_test)
    session_bin = directory / "session_test"
    session_cmd = [
        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-pie", "-no-pie",
        "-I", str(ROOT / "user/control/imu"),
        "-I", str(ROOT / "user/calib/imu_calib"),
        str(ROOT / "user/calib/imu_calib/calibration.c"),
        str(ROOT / "user/calib/imu_calib/calibration_session.c"),
        str(directory / "session_test.c"),
        "-lm", "-o", str(session_bin),
    ]
    subprocess.run(session_cmd, check=True)
    subprocess.run([str(session_bin)], check=True)
