/* CubeMX 创建说明：由用户创建常驻线程及二值信号量。
 * 线程名称 judge_task，入口 Judge_Task，优先级 osPriorityNormal，栈 2048 字节。
 * 若界面以 32 位字填写栈大小，填 512；本任务要求内核时钟为 1000 Hz，1 tick 对应 1ms。
 * 二值信号量名称 JudgeSem，最大值 1、初值 0，生成句柄必须为 JudgeSemHandle。
 * 复用 USART6：RX DMA Circular、TX DMA Normal；USART/DMA 中断优先级为 5。
 */
#include "judge_task.h"

#include "cmsis_os2.h"
#include "judge.h"
#include "user_uart.h"
#include "usart.h"
#include "watchdog_control.h"

#define JUDGE_DMA_BUFFER_SIZE 1024U
#define JUDGE_SEMAPHORE_WAIT_MS 10U
#define JUDGE_FRAME_TIMEOUT_MS 50U
#define JUDGE_TX_INTERVAL_MS ((1000U + JUDGE_TX_MAX_HZ - 1U) / JUDGE_TX_MAX_HZ)  /* 按 0x0301 发送频率上限向上取整的最小帧间隔，单位 ms。 */
#define JUDGE_TX_RETRY_MAX 2U  /* 同一帧启动失败、TX DMA 错误或发送卡死中止后的最大补发次数；不含首次发送。 */

static uint8_t dma_buffer[JUDGE_DMA_BUFFER_SIZE];
static uint8_t received_data[JUDGE_DMA_BUFFER_SIZE];

uart_rx_t judge_uart_rx = {
    .handle = &huart6,
    .buffer = dma_buffer,
    .size = JUDGE_DMA_BUFFER_SIZE,
};

static void process_transmit(uint32_t now_tick);

void Judge_Task(void *argument)
{
    (void)argument;

    uint32_t last_byte_tick = 0U;
    bool has_valid_frame = false;

    judge_clear();
    bool uart_started = uart_rx_start(&judge_uart_rx);

    for (;;)
    {
        (void)osSemaphoreAcquire(JudgeSemHandle, JUDGE_SEMAPHORE_WAIT_MS);
        const uint32_t now_tick = osKernelGetTickCount();

        if (!uart_started || judge_uart_rx.error_pending)
        {
            /* 线路错误或启动失败只丢弃残帧并重启接收；已发布的裁判数据按逐项时间戳和下方链路超时失效。 */
            judge_reset_parser();
            uart_started = uart_rx_start(&judge_uart_rx);
        }
        else
        {
            bool overrun;
            const uint16_t received_length = uart_rx_read(&judge_uart_rx, received_data, &overrun);
            if (overrun)
            {
                judge_reset_parser();
            }
            if (received_length == 0U && now_tick - last_byte_tick >= JUDGE_FRAME_TIMEOUT_MS)
            {
                judge_reset_parser();
            }
            if (received_length > 0U)
            {
                if (judge_receive(received_data, received_length, now_tick))
                {
                    watchdog_control_feed(WATCH_JUDGE);
                    has_valid_frame = true;
                }
                last_byte_tick = now_tick;
            }
        }

        if (has_valid_frame && watchdog_is_expired(WATCH_JUDGE))
        {
            judge_clear();
            has_valid_frame = false;
        }

        process_transmit(osKernelGetTickCount());
    }
}

static void process_transmit(uint32_t now_tick)
{
    static uint8_t frame[JUDGE_FRAME_MAX_SIZE];
    static uint16_t frame_length;
    static uint32_t start_tick;
    static uint8_t retry_count;
    static bool in_flight;
    static bool abort_pending;

    if (abort_pending || huart6.gState != HAL_UART_STATE_READY
        || (huart6.hdmatx->Instance->CR & DMA_SxCR_EN) != 0U
        || (huart6.Instance->CR3 & USART_CR3_DMAT) != 0U)
    {
        /* 发送完成中断丢失或 DMA 卡住时中止本帧；中止后同一帧按有界次数补发。 */
        if (now_tick - start_tick >= JUDGE_TX_TIMEOUT_MS)
        {
            abort_pending = HAL_UART_AbortTransmit(&huart6) != HAL_OK
                || (huart6.hdmatx->Instance->CR & DMA_SxCR_EN) != 0U;
            if (abort_pending)
            {
                return;
            }
            in_flight = false;
            if (frame_length != 0U && ++retry_count > JUDGE_TX_RETRY_MAX)
            {
                frame_length = 0U;
            }
        }
        return;
    }

    if (in_flight)
    {
        in_flight = false;
        if (huart6.hdmatx->ErrorCode != HAL_DMA_ERROR_NONE)
        {
            /* TX DMA 错误：保留同一帧快照，按有界次数补发；重复帧语义由具体 0x0301 子内容保证。 */
            if (++retry_count > JUDGE_TX_RETRY_MAX)
            {
                frame_length = 0U;
            }
        }
        else
        {
            frame_length = 0U;
            retry_count = 0U;
        }
    }

    if (now_tick - start_tick < JUDGE_TX_INTERVAL_MS)
    {
        return;
    }

    if (frame_length == 0U)
    {
        frame_length = judge_pack_tx(frame, now_tick);
        retry_count = 0U;
        if (frame_length == 0U)
        {
            return;
        }
    }

    if (uart_tx_start(&huart6, frame, frame_length) == HAL_OK)
    {
        start_tick = now_tick;
        in_flight = true;
    }
    else if (++retry_count > JUDGE_TX_RETRY_MAX)
    {
        frame_length = 0U;
    }
}
