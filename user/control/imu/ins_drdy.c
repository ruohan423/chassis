#include "ins_drdy.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"
#include "user_dwt.h"

#define INS_FLAG_GYRO_DRDY (1U << 0U)

static osThreadId_t volatile drdy_consumer;
static uint32_t volatile gyro_isr_cycles;
static volatile bool accel_drdy_pending;

void ins_drdy_bind_current_task(void)
{
    const osThreadId_t self = osThreadGetId();

    /* 临界区仅包围共享交接状态；屏蔽优先级的 EXTI4/EXTI9_5 无法并发读到半初始化状态。 */
    taskENTER_CRITICAL();
    accel_drdy_pending = false;
    gyro_isr_cycles = 0U;
    drdy_consumer = self;
    taskEXIT_CRITICAL();
}

void ins_drdy_unbind_current_task(void)
{
    const osThreadId_t self = osThreadGetId();

    taskENTER_CRITICAL();
    if (drdy_consumer == self)
    {
        drdy_consumer = NULL;
        accel_drdy_pending = false;
    }
    taskEXIT_CRITICAL();
}

bool ins_drdy_wait_gyro(uint32_t timeout_ms, uint32_t *gyro_cycles_out)
{
    const uint32_t flags = osThreadFlagsWait(INS_FLAG_GYRO_DRDY, osFlagsWaitAny, timeout_ms);
    if ((flags & osFlagsError) != 0U || (flags & INS_FLAG_GYRO_DRDY) == 0U)
    {
        return false;
    }

    if (gyro_cycles_out != NULL)
    {
        taskENTER_CRITICAL();
        *gyro_cycles_out = gyro_isr_cycles;
        taskEXIT_CRITICAL();
    }
    return true;
}

bool ins_drdy_take_accel(void)
{
    bool ready;

    taskENTER_CRITICAL();
    ready = accel_drdy_pending;
    accel_drdy_pending = false;
    taskEXIT_CRITICAL();
    return ready;
}

/* EXTI4 (PC4 / INT1_ACCEL) 与 EXTI9_5 (PC5 / INT1_GRYO) 抢占优先级均为 5，
 * 等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY，可合法调用 FromISR 临界区与 osThreadFlagsSet。
 * 调度器启动前（BMI088_init 阶段）及任务交接间隙 drdy_consumer 为 NULL，ISR 直接返回且不触碰 RTOS API。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == INT1_GRYO_Pin)
    {
        const uint32_t now_cycles = dwt_get_cycles();
        const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
        const osThreadId_t consumer = drdy_consumer;
        if (consumer != NULL)
        {
            gyro_isr_cycles = now_cycles;
        }
        taskEXIT_CRITICAL_FROM_ISR(saved);

        if (consumer != NULL)
        {
            (void)osThreadFlagsSet(consumer, INS_FLAG_GYRO_DRDY);
        }
    }
    else if (GPIO_Pin == INT1_ACCEL_Pin)
    {
        const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
        if (drdy_consumer != NULL)
        {
            accel_drdy_pending = true;
        }
        taskEXIT_CRITICAL_FROM_ISR(saved);
    }
}
