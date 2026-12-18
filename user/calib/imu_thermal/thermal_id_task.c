/* 独立离线 IMU 温漂标定线程（仿照 calib_task.c 动态创建/自删模式，不占用 CubeMX 正式线程配置）：
 * - IMU_THERMAL_ID_ENABLE 为 0 时不创建、0 CCMRAM；
 * - 优先级 osPriorityBelowNormal，200 Hz（5 ms）读取 INS_Task 的只读原始快照 ins_get_raw() 与
 *   heater_get_status()，零重复 SPI/DRDY/温控实现；收到 CMD_EXIT 后恢复默认温控目标并 osThreadExit() 自删。
 */
#include "thermal_id_task.h"

#include "calib_config.h"

#if IMU_THERMAL_ID_ENABLE != 0U

#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#include "heater.h"
#include "imu_thermal_id.h"
#include "ins_task.h"

#define THERMAL_ID_TASK_PERIOD_MS 5U /* 200 Hz 采样：1 s 窗 200 点，充分覆盖静止均值/振动 std 与 1.28 s 温度跳变沿 */

static bool thermal_id_started;

static const osThreadAttr_t thermal_id_attributes = {
    .name = "thermal_id_task",
    .stack_size = 1536U,
    .priority = osPriorityBelowNormal,
};

bool ThermalId_TaskStart(void)
{
    if (thermal_id_started)
    {
        return true;
    }
    if (osThreadNew(ThermalId_Task, NULL, &thermal_id_attributes) == NULL)
    {
        return false;
    }
    thermal_id_started = true;
    return true;
}

void ThermalId_Task(void *argument)
{
    (void)argument;

    const uint32_t tick_freq = osKernelGetTickFreq();
    uint32_t period_ticks = (tick_freq * THERMAL_ID_TASK_PERIOD_MS + 999U) / 1000U;
    if (period_ticks < 1U)
    {
        period_ticks = 1U;
    }
    const float poll_hz = (float)tick_freq / (float)period_ticks;

    imu_thermal_id_init(poll_hz);
    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_gyro_seq = 0U;
    uint32_t last_acc_seq = 0U;
    uint32_t last_temp_seq = 0U;

    for (;;)
    {
        ins_raw_t raw;
        heater_status_t hs;

        ins_get_raw(&raw);
        heater_get_status(&hs);

        if (raw.gyro_seq != last_gyro_seq)
        {
            last_gyro_seq = raw.gyro_seq;
            imu_thermal_id_push_gyro(raw.gyro_tick, raw.gyro, raw.gyro_saturated);
        }
        if (raw.acc_seq != last_acc_seq)
        {
            last_acc_seq = raw.acc_seq;
            imu_thermal_id_push_accel(raw.accel);
        }
        if (raw.temp_seq != last_temp_seq)
        {
            last_temp_seq = raw.temp_seq;
            imu_thermal_id_push_temp(raw.temp_tick, raw.temp_c, raw.temp_valid,
                                     hs.last_output, hs.fault != HEATER_FAULT_NONE, hs.temp_in_tol);
        }

        if (imu_thermal_id_exit_requested())
        {
            thermal_id_started = false;
            osThreadExit();
        }

        next_tick += period_ticks;
        osDelayUntil(next_tick);
    }
}

#else

bool ThermalId_TaskStart(void)
{
    return false;
}

void ThermalId_Task(void *argument)
{
    (void)argument;
}

#endif
