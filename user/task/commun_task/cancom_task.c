/* CubeMX 需创建线程 cancom_task，入口 CanCom_Task，优先级 osPriorityNormal，栈 1024 字节。
 * 若界面以 32 位字填写栈大小，填 256；生成句柄名称为 cancom_taskHandle。
 * 本任务使用线程标志接收有效遥控帧和导航雷达帧通知，不需要额外信号量；内核时钟要求为 1000 Hz。
 */
#include "cancom_task.h"

#include "cmsis_os2.h"
#include "can_commun.h"
#include "uart_commun.h"

#define CANCOM_SEND_PERIOD_MS    4U  /* 底盘姿态帧与云台指令帧的发送周期，单位 ms。 */
#define CANCOM_RETRY_PERIOD_MS 100U  /* CAN 总线状态检查间隔，也是启动失败或 bus-off 后的重启间隔，单位 ms。 */
#define CANCOM_WAIT_FLAGS      (CANCOM_TASK_REMOTE_FRAME_FLAG | CANCOM_TASK_RADAR_FRAME_FLAG)

static osThreadId_t cancom_task_id;

void CanCom_Task(void *argument)
{
    (void)argument;

    cancom_task_id = osThreadGetId();
    bool can_started = can_commun_init();
    uint32_t now_tick = osKernelGetTickCount();
    uint32_t next_send_tick = now_tick + CANCOM_SEND_PERIOD_MS;
    uint32_t next_retry_tick = now_tick + CANCOM_RETRY_PERIOD_MS;
    uint32_t last_radar_seq = 0U;
    uint32_t pending_flags = 0U;

    for (;;)
    {
        const uint32_t next_deadline = can_started ? next_send_tick : next_retry_tick;
        const int32_t remaining_ticks = (int32_t)(next_deadline - now_tick);
        const uint32_t wait_ticks = remaining_ticks > 0 ? (uint32_t)remaining_ticks : 0U;
        const uint32_t flags = osThreadFlagsWait(CANCOM_WAIT_FLAGS, osFlagsWaitAny, wait_ticks);
        /* 超时或错误返回值高位（osFlagsError）置位，必须先过滤避免误触发各事件标志位。 */
        const uint32_t valid_flags = (flags & osFlagsError) == 0U ? flags : 0U;
        pending_flags |= valid_flags;

        now_tick = osKernelGetTickCount();
        /* 按检查间隔调用 can_commun_init：总线可用时直接返回，未启动或处于 bus-off 时重启总线。 */
        if ((int32_t)(now_tick - next_retry_tick) >= 0)
        {
            can_started = can_commun_init();
            next_retry_tick += CANCOM_RETRY_PERIOD_MS;
            while ((int32_t)(now_tick - next_retry_tick) >= 0)
            {
                next_retry_tick += CANCOM_RETRY_PERIOD_MS;
            }
        }
        if (!can_started)
        {
            continue;
        }

        const bool send_due = (int32_t)(now_tick - next_send_tick) >= 0;
        if (send_due || (pending_flags & CANCOM_TASK_REMOTE_FRAME_FLAG) != 0U)
        {
            can_send_remote((pending_flags & CANCOM_TASK_REMOTE_FRAME_FLAG) != 0U);
            pending_flags &= ~CANCOM_TASK_REMOTE_FRAME_FLAG;
        }
        if (send_due)
        {
            can_send_imu();
            can_send_gimbal();
            do
            {
                next_send_tick += CANCOM_SEND_PERIOD_MS;
            } while ((int32_t)(now_tick - next_send_tick) >= 0);
        }
        if ((pending_flags & CANCOM_TASK_RADAR_FRAME_FLAG) != 0U)
        {
            uart_radar_obs_t radar_obs;
            if (uart_read_radar(&radar_obs) && radar_obs.seq != last_radar_seq)
            {
                last_radar_seq = radar_obs.seq;
                can_send_radar(radar_obs.timestamp, radar_obs.yaw_rad, radar_obs.valid);
            }
            pending_flags &= ~CANCOM_TASK_RADAR_FRAME_FLAG;
        }
    }
}

void CanCom_NotifyRemote(void)
{
    if (cancom_task_id != NULL)
    {
        (void)osThreadFlagsSet(cancom_task_id, CANCOM_TASK_REMOTE_FRAME_FLAG);
    }
}

void CanCom_NotifyRadar(void)
{
    if (cancom_task_id != NULL)
    {
        (void)osThreadFlagsSet(cancom_task_id, CANCOM_TASK_RADAR_FRAME_FLAG);
    }
}
