/* 按用户授权参考例程：INS 启动时由 Calib_TaskStart 创建一次性线程，无需 CubeMX 校准对象。
 * 名称 calib_task，入口 Calib_Task，优先级 osPriorityAboveNormal，栈 2048 字节。
 * 栈取自参考配置，完整调用链峰值和实测水位待验证；无需信号量或公开线程句柄。
 * CAL_ON_STARTUP 为零时不创建；结果发布后退出，INS 等待结果期间不读传感器。
 */
#include "calib_task.h"

#include <math.h>
#include <stdint.h>

#include "bmi088_driver.h"
#include "bias_config.h"
#include "calib_config.h"
#include "calibration_session.h"
#include "cmsis_os2.h"
#include "buzzer.h"
#include "heater.h"
#include "ins_drdy.h"

/* DRDY 硬件中断单拍等待超时与持续失联判定阈值（毫秒）。 */
#define CALIB_DRDY_TIMEOUT_MS 5U
#define CALIB_GYRO_STALL_MS   100U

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

/* 仅在 Calib_IsReady 为真后调用 */
void Calib_GetBias(float *bias, float *sigma)
{
    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) bias[axis] = calibrated_bias[axis];
    *sigma = calibrated_sigma;
}

static bool run_gyro_cal(void)
{
    bmi088_sample_t gyro_sample = {{0.0f, 0.0f, 0.0f}, false};
    bmi088_sample_t accel_sample = {{0.0f, 0.0f, 0.0f}, false};
    uint32_t last_heater_tick;
    uint32_t last_gyro_drdy_tick;
    bool heater_update_due = true;
    bool have_temp = false;
    bool temp_fresh = false;
    bool first_beat = true;
    bool success = false;

    cal_session_default(&calibration_config);
    cal_session_init(&calibration_session, &calibration_config);
    cal_session_start(&calibration_session);
    buzzer_play(BUZZER_TONE_START);

#if CAL_ACCEL_SELFTEST_ENABLE != 0U
    /* 赛前静止/温漂校准模式满足静态前提，先执行完整加速度计机械自检（含陀螺 BIST 与 rate_ok）；
     * 此时尚未绑定 DRDY 消费者，软复位期间的 EXTI 脉冲由 ISR 安全忽略。
     * 若自检失败，必须恢复常规初始化以保证 INS_Task 回退固定零偏后传感器仍可用。 */
    if (bmi088_init(true) != BMI088_OK)
    {
        (void)bmi088_init(false);
        return false;
    }
#endif

    last_heater_tick = osKernelGetTickCount();
    last_gyro_drdy_tick = last_heater_tick;
    ins_drdy_bind_current_task();

    for (;;)
    {
        const bool gyro_drdy = ins_drdy_wait_gyro(CALIB_DRDY_TIMEOUT_MS, NULL);
        const uint32_t now_tick = osKernelGetTickCount();
        const cal_session_state_t previous_state = cal_session_state(&calibration_session);
        const bool heater_due = heater_update_due
                             || ((float)(now_tick - last_heater_tick) * 0.001f >= HEATER_CONTROL_PERIOD_S);
        bool accel_ready = false;

        if (heater_due)
        {
            float temp_c = 0.0f;
            bool heater_ok;

            if (bmi088_read_temp(&temp_c) == BMI088_OK)
            {
                /* 首次更新间隔为 0，至少按 1ms 计算避免 PID 微分除零。 */
                const uint32_t elapsed_ticks = now_tick - last_heater_tick;
                sensor_temp_c = temp_c;
                have_temp = true;
                temp_fresh = true;
                heater_ok = heater_update(sensor_temp_c, (float)(elapsed_ticks ? elapsed_ticks : 1U) * 0.001f);
            }
            else
            {
                temp_fresh = false;
                heater_ok = heater_report_read_error();
            }
            last_heater_tick = now_tick;
            heater_update_due = false;
            if (!heater_ok)
            {
                break;
            }
        }

        /* 优先使用 PC4 硬件 EXTI 置位的 DRDY 标志；仅在首拍或超时兜底时经 SPI 查 ACC_STATUS。 */
        accel_ready = ins_drdy_take_accel();
        if (!accel_ready && (first_beat || !gyro_drdy))
        {
            if (bmi088_accel_drdy(&accel_ready) != BMI088_OK)
            {
                accel_ready = false;
            }
        }
        first_beat = false;

        if (accel_ready)
        {
            if (bmi088_read_accel(&accel_sample) != BMI088_OK || accel_sample.saturated)
            {
                accel_ready = false;
            }
        }

        if (gyro_drdy)
        {
            last_gyro_drdy_tick = now_tick;
            if (have_temp && bmi088_read_gyro(&gyro_sample) == BMI088_OK && !gyro_sample.saturated)
            {
                const cal_status_t status = cal_session_push(&calibration_session, now_tick,
                                                             gyro_sample.data, accel_sample.data,
                                                             accel_ready, temp_fresh ? sensor_temp_c : NAN);
                if (previous_state == CAL_SESSION_WARMUP
                    && cal_session_state(&calibration_session) == CAL_SESSION_SAMPLE)
                {
                    buzzer_play(BUZZER_TONE_STEP_DONE);
                }
                if (status == CAL_OK)
                {
                    const gyro_bias_t *result = cal_session_result(&calibration_session);
                    for (uint32_t axis = 0U; axis < CAL_AXES; ++axis) calibrated_bias[axis] = result->bias[axis];
                    calibrated_sigma = fmaxf(result->sigma, GYRO_SIGMA_MIN);
                    success = true;
                    break;
                }
                if (status >= CAL_GYR_MOTION)
                {
                    break;
                }
            }
        }
        else if ((now_tick - last_gyro_drdy_tick) >= CALIB_GYRO_STALL_MS)
        {
            break;
        }
    }

    ins_drdy_unbind_current_task();
    return success;
}
