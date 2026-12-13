/* 按用户授权参考例程：INS 启动时由 Calib_TaskStart 创建一次性线程，无需 CubeMX 校准对象。
 * 名称 calib_task，入口 Calib_Task，优先级 osPriorityAboveNormal，栈 2048 字节。
 * 栈取自参考配置，完整调用链峰值和实测水位待验证；无需信号量或公开线程句柄。
 * CAL_ON_STARTUP 为零时不创建；结果发布后退出，INS 等待结果期间不读传感器。
 */
#include "calib_task.h"

#include <math.h>
#include <stdint.h>

#include "BMI088driver.h"
#include "bias_config.h"
#include "calibration_session.h"
#include "cmsis_os2.h"
#include "buzzer.h"
#include "heater.h"

static bool calibration_ready;
static bool calibration_failed;
static float calibrated_bias[CAL_AXES];
static float calibrated_sigma;
static float sensor_temp_c;
static cal_session_cfg_t calibration_config;
static cal_session_t calibration_session;

#if CAL_ON_STARTUP != 0U
static const osThreadAttr_t calib_attributes = {
    .name = "calib_task",
    .stack_size = 2048U,
    .priority = osPriorityAboveNormal,
};
#endif

static bool run_gyro_cal(void);

void Calib_Task(void *argument)
{
    (void)argument;
    bool success = false;

    if (heater_init() && buzzer_init())
    {
        success = run_gyro_cal();
        buzzer_play(success ? BUZZER_TONE_SUCCESS : BUZZER_TONE_ERROR);
        if (!success)
        {
            heater_stop();
        }
    }

    /* 外设操作全部结束后再交接结果；仅任务参与，入口保证内核运行且未锁调度。 */
    (void)osKernelLock();
    calibration_ready = success;
    calibration_failed = !success;
    (void)osKernelUnlock();
    osThreadExit();
}

/* 仅在 INS 启动阶段调用一次；状态先于线程创建初始化，不保留退出后的无效句柄。 */
bool Calib_TaskStart(void)
{
#if CAL_ON_STARTUP != 0U
    calibration_ready = false;
    calibration_failed = false;
    if (osThreadNew(Calib_Task, NULL, &calib_attributes) == NULL)
    {
        calibration_failed = true;
        return false;
    }
    return true;
#else
    return false;
#endif
}

bool Calib_IsReady(void)
{
    (void)osKernelLock();
    const bool ready = calibration_ready;
    (void)osKernelUnlock();
    return ready;
}

bool Calib_IsFailed(void)
{
    (void)osKernelLock();
    const bool failed = calibration_failed;
    (void)osKernelUnlock();
    return failed;
}

void Calib_ReadImu(float *gyro, float *accel, float *temperature_c)
{
    BMI088_read(gyro, accel, temperature_c);
}

bool Calib_AccelReady(void)
{
    return BMI088_accel_data_ready() != 0U;
}

/* 仅在 Calib_IsReady 为真后调用 */
void Calib_GetBias(float *bias, float *sigma)
{
    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) bias[axis] = calibrated_bias[axis];
    *sigma = calibrated_sigma;
}

static bool run_gyro_cal(void)
{
    static float gyro_sample[CAL_AXES];
    static float accel_sample[CAL_AXES];
    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_heater_tick = next_tick;
    bool heater_update_due = true;

    cal_session_default(&calibration_config);
    cal_session_init(&calibration_session, &calibration_config);
    cal_session_start(&calibration_session);
    buzzer_play(BUZZER_TONE_START);

    for (;;)
    {
        const uint32_t now_tick = osKernelGetTickCount();
        const cal_session_state_t previous_state = cal_session_state(&calibration_session);
        cal_status_t status;

        Calib_ReadImu(gyro_sample, accel_sample, &sensor_temp_c);
        if (heater_update_due || (float)(now_tick - last_heater_tick) * 0.001f >= HEATER_CONTROL_PERIOD_S)
        {
            /* 首次更新间隔为 0，至少按 1ms 计算避免 PID 微分除零 */
            const uint32_t elapsed_ticks = now_tick - last_heater_tick;
            if (!heater_update(sensor_temp_c, (float)(elapsed_ticks ? elapsed_ticks : 1U) * 0.001f)) return false;
            last_heater_tick = now_tick;
            heater_update_due = false;
        }

        status = cal_session_push(&calibration_session, now_tick, gyro_sample, accel_sample,
                                  Calib_AccelReady(), sensor_temp_c);
        if (previous_state == CAL_SESSION_WARMUP && cal_session_state(&calibration_session) == CAL_SESSION_SAMPLE)
        {
            buzzer_play(BUZZER_TONE_STEP_DONE);
        }
        if (status == CAL_OK)
        {
            const gyro_bias_t *result = cal_session_result(&calibration_session);
            for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) calibrated_bias[axis] = result->bias[axis];
            calibrated_sigma = fmaxf(result->sigma, GYRO_SIGMA_MIN);
            return true;
        }
        if (status >= CAL_GYR_MOTION) return false;

        next_tick += 1U;
        osDelayUntil(next_tick);
    }
}
