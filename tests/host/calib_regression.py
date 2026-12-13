#!/usr/bin/env python3
"""真实校准任务创建、结果交接与INS启动回退回归；RTOS、硬件及校准判据使用桩。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
module = ROOT / "user/task/ins_task/calib_task.c"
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
#undef CAL_ON_STARTUP
#define CAL_ON_STARTUP TEST_CAL_ON
#include "calibration_session.h"
#include "buzzer.h"
#include "heater.h"
#include "cmsis_os2.h"
static unsigned create_calls, exit_calls, lock_depth, delays, samples, heater_calls, stop_calls, tones;
static uint32_t now;
static bool create_fail, heater_fail, buzzer_fail, sample_fail, heat_update_fail, immediate;
static bool in_calib;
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
    assert_pending(); assert(tick == now + 1); now = tick;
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
    return !heat_update_fail;
}
void heater_stop(void) { assert_pending(); stop_calls++; }
void BMI088_read(float *gyro, float *accel, float *temperature)
{
    assert_pending(); samples++;
    for (unsigned i = 0; i < CAL_AXES; i++) { gyro[i] = (float)i * 0.001f; accel[i] = 0; }
    accel[2] = 9.80665f; *temperature = 36;
}
uint8_t BMI088_accel_data_ready(void) { assert_pending(); return 1; }
void cal_session_default(cal_session_cfg_t *config) { assert_pending(); memset(config, 0, sizeof(*config)); }
void cal_session_init(cal_session_t *session, const cal_session_cfg_t *config)
{ assert_pending(); memset(session, 0, sizeof(*session)); session->config = *config; }
void cal_session_start(cal_session_t *session) { assert_pending(); session->state = CAL_SESSION_WARMUP; }
cal_status_t cal_session_push(cal_session_t *session, uint32_t tick, const float *gyro,
                             const float *accel, bool ready, float temp)
{
    assert_pending(); assert(tick == now && gyro[2] == 0.002f && accel[2] == 9.80665f && ready && temp == 36);
    if (sample_fail) { session->state = CAL_SESSION_FAIL; return CAL_GYR_MOTION; }
    if (samples < 3) { session->state = CAL_SESSION_SAMPLE; return CAL_BUSY; }
    session->state = CAL_SESSION_DONE;
    session->result = (gyro_bias_t){.bias = {0.001f, -0.002f, 0.003f}, .sigma = 0.001f};
    return CAL_OK;
}
cal_session_state_t cal_session_state(const cal_session_t *session) { assert_pending(); return session->state; }
const gyro_bias_t *cal_session_result(const cal_session_t *session)
{ assert_pending(); assert(session->state == CAL_SESSION_DONE); return &session->result; }
static void reset(void)
{
    assert(!in_calib && !lock_depth && pending == NULL);
    create_calls = exit_calls = delays = samples = heater_calls = stop_calls = tones = 0;
    create_fail = heater_fail = buzzer_fail = sample_fail = heat_update_fail = immediate = false;
    calibration_ready = calibration_failed = false; now = 0; attributes = NULL;
    memset(gyro_bias, 0, sizeof(gyro_bias)); gyro_bias_sigma = 0;
}
static void assert_fixed(void)
{
    assert(gyro_bias[0] == GYR_BIAS_X && gyro_bias[1] == GYR_BIAS_Y && gyro_bias[2] == GYR_BIAS_Z);
    assert(gyro_bias_sigma == fmaxf(GYR_BIAS_SIGMA, GYRO_SIGMA_MIN));
}
int main(void)
{
#if TEST_CAL_ON
    reset(); assert(Calib_TaskStart());
    assert(create_calls == 1 && !Calib_IsReady() && !Calib_IsFailed());
    run_pending(); assert(exit_calls == 1 && Calib_IsReady() && !Calib_IsFailed());
    Calib_GetBias(gyro_bias, &gyro_bias_sigma);
    assert(gyro_bias[0] == 0.001f && gyro_bias[1] == -0.002f && gyro_bias[2] == 0.003f);
    assert(gyro_bias_sigma == GYRO_SIGMA_MIN && !stop_calls);
    assert((tones & (1U << BUZZER_TONE_SUCCESS)) != 0 && attributes->stack_size == 2048);
    reset(); assert(startup_ready() && delays == 1 && create_calls == 1 && exit_calls == 1);
    assert(gyro_bias[0] == 0.001f && gyro_bias_sigma == GYRO_SIGMA_MIN);
    reset(); immediate = true; assert(startup_ready() && !delays && exit_calls == 1 && Calib_IsReady());
    /* 高优先级线程可在创建函数返回前结束，不能在返回后清掉完成状态。 */
    for (unsigned failure = 0; failure < 5; failure++)
    {
        reset(); create_fail = failure == 0; heater_fail = failure == 1;
        buzzer_fail = failure == 2; sample_fail = failure == 3; heat_update_fail = failure == 4;
        assert(startup_ready()); assert_fixed();
        assert(create_calls == 1 && !Calib_IsReady() && Calib_IsFailed());
        assert(exit_calls == (create_fail ? 0U : 1U));
        assert(heater_calls == (create_fail ? 1U : 2U));
        assert(stop_calls == ((sample_fail || heat_update_fail) ? 1U : 0U));
        if (sample_fail || heat_update_fail) assert((tones & (1U << BUZZER_TONE_ERROR)) != 0);
    }
    puts("校准启动: 无生成句柄、2048字节动态线程、异步/创建返回前完成、结果发布后退出、创建/加热/蜂鸣/采样失败回退、串行外设交接通过");
#else
    reset(); assert(!Calib_TaskStart() && create_calls == 0);
    assert(startup_ready()); assert_fixed(); assert(create_calls == 0 && samples == 0 && heater_calls == 1);
    reset(); heater_fail = true; assert(!startup_ready() && create_calls == 0);
    puts("校准关闭: 不创建线程、固定零偏、既有加热初始化失败返回保持通过");
#endif
    assert(!lock_depth && !in_calib && pending == NULL); return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="sentry-calib-") as tmp:
    directory = Path(tmp)
    (directory / "cmsis_os2.h").write_text(cmsis)
    (directory / "BMI088driver.h").write_text(
        '#include <stdint.h>\nvoid BMI088_read(float *, float *, float *);\nuint8_t BMI088_accel_data_ready(void);\n'
    )
    (directory / "test.c").write_text(source)
    includes = [directory] + [ROOT / path for path in (
        "user/task/ins_task", "user/algorithm/calibration", "user/module/buzzer", "user/control/heater",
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
