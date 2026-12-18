/* CubeMX 创建说明：由用户创建常驻线程，不在 freertos.c 用户区手写创建代码。
 * 名称 chassis_task，入口 Chassis_Task，优先级 osPriorityAboveNormal，栈 2048 字节。
 * 若界面以 32 位字填写栈大小，填 512；入口应绑定本文件实现，避免重复强定义。
 * 无独立信号量；本任务内初始化底盘并完成功率预算，不再需要 power_task 线程。
 */
#include "chassis_task.h"
#include "cmsis_os2.h"

#include <math.h>

#include "calib_config.h"
#if CHASSIS_POWER_ID_ENABLE != 0U
#include "power_id_task.h"
#endif
#include "chassis.h"
#include "world_heading.h"
#include "remote.h"
#include "uart_commun.h"
#include "watchdog_control.h"

#define CHASSIS_TASK_PERIOD_MS     2U      /* 底盘控制周期，单位 ms；经 chassis_init(period_s) 注入 PID 名义步长与功率预算积分。 */
#define CHASSIS_START_RETRY_MS     100U    /* 总线初始化或发送失败后的重试间隔，单位 ms。 */
#define CHASSIS_STICK_X_DIRECTION  1.0f    /* 前后摇杆方向，取 +1 或 -1，正值向前，待实车核对。 */
#define CHASSIS_STICK_Y_DIRECTION  (-1.0f) /* 左右摇杆方向，取 +1 或 -1，正值向左，待实车核对。 */
#define CHASSIS_STICK_FULL_SCALE   660.0f  /* 去中位后的满偏原始量，须大于零，按实际行程核对。 */

void Chassis_Task(void *argument)
{
    (void)argument;

    const uint32_t tick_freq = osKernelGetTickFreq();
    const uint32_t period_ticks = (tick_freq * CHASSIS_TASK_PERIOD_MS + 999U) / 1000U;
    const uint32_t retry_ticks = (tick_freq * CHASSIS_START_RETRY_MS + 999U) / 1000U;
    const float period_s = (float)period_ticks / (float)tick_freq;
    static chassis_command_t command = {
        .nav_behavior = CHASSIS_BEHAVIOR_TRANSLATE,
    };
    bool chassis_ready = chassis_init(period_s);
#if CHASSIS_POWER_ID_ENABLE != 0U
    (void)PowerId_TaskStart(period_s);
#endif
    uint32_t next_tick = osKernelGetTickCount();

    for (;;)
    {
        if (!chassis_ready)
        {
            world_heading_nav(false);
            osDelay(retry_ticks);
            chassis_ready = chassis_init(period_s);
            next_tick = osKernelGetTickCount();
            continue;
        }

        const uint32_t tick = osKernelGetTickCount();
        /* 外部输入非有限值帧不采用，也不喂 WATCH_NAV。 */
        uart_receive_cmd_t host_command;
        if (uart_read_command(&host_command) && isfinite(host_command.vx) && isfinite(host_command.vy)
            && isfinite(host_command.wz))
        {
            command.nav_vx = host_command.vx;
            command.nav_vy = host_command.vy;
            command.nav_wz = host_command.wz;
            command.nav_behavior = host_command.chassis_spin ? CHASSIS_BEHAVIOR_SPIN_FAST : CHASSIS_BEHAVIOR_TRANSLATE;
            command.nav_online = true;
            watchdog_control_feed(WATCH_NAV);
        }
        if (command.nav_online && watchdog_is_expired(WATCH_NAV))
        {
            command.nav_vx = 0.0f;
            command.nav_vy = 0.0f;
            command.nav_wz = 0.0f;
            command.nav_behavior = CHASSIS_BEHAVIOR_TRANSLATE;
            command.nav_online = false;
        }
        world_heading_nav(command.nav_online);

        /* 调度锁内复制摇杆与遥控失联状态；未获得保护时按摇杆回中处理。 */
        int16_t stick_x = 0;
        int16_t stick_y = 0;
        int16_t stick_wz = 0;
        command.remote_lost = false;
        const int32_t lock_state = osKernelLock();
        if (lock_state >= 0)
        {
            command.remote_lost = remote_lost;
            stick_x = (int16_t)(rc_data.rc.ch3 - RC_STICK_OFFSET);
            stick_y = (int16_t)(rc_data.rc.ch2 - RC_STICK_OFFSET);
            stick_wz = (int16_t)(rc_data.rc.ch1 - RC_STICK_OFFSET);
        }
        if (lock_state == 0)
        {
            (void)osKernelRestoreLock(lock_state);
        }
        command.stick_x = (float)stick_x * CHASSIS_STICK_X_DIRECTION / CHASSIS_STICK_FULL_SCALE;
        command.stick_y = (float)stick_y * CHASSIS_STICK_Y_DIRECTION / CHASSIS_STICK_FULL_SCALE;
        command.stick_wz = (float)stick_wz / CHASSIS_STICK_FULL_SCALE;

        chassis_ready = chassis_update(&command, tick);

        next_tick += period_ticks;
        osDelayUntil(next_tick);
    }
}
