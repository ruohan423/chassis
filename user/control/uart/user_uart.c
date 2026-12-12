#include "user_uart.h"

#include "FreeRTOS.h"
#include "task.h"

static uint32_t dma_write_count(const uart_rx_t *rx);
static void uart_dma_error(DMA_HandleTypeDef *hdma);

bool uart_rx_start(uart_rx_t *rx)
{
    /* Abort 是清理上次接收的尽力操作；是否成功启动由下面的 ReceiveToIdle 返回值决定，调用任务据此重试。 */
    (void)HAL_UART_AbortReceive(rx->handle);
    rx->read_count = 0U;
    rx->wrap_count = 0U;
    rx->error_pending = false;

    if (rx->handle->hdmarx == NULL || rx->handle->hdmarx->Init.Mode != DMA_CIRCULAR)
    {
        return false;
    }

    /* HAL 每次启动都会覆盖 DMA 错误回调；安装期间屏蔽本工程优先级 5 的 UART/DMA 中断。 */
    taskENTER_CRITICAL();
    const HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(rx->handle, rx->buffer, rx->size);
    if (status == HAL_OK)
    {
        rx->handle->hdmarx->XferErrorCallback = uart_dma_error;
    }
    taskEXIT_CRITICAL();
    return status == HAL_OK;
}

HAL_StatusTypeDef uart_tx_start(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    taskENTER_CRITICAL();
    const HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(huart, buffer, length);
    if (status == HAL_OK)
    {
        huart->hdmatx->XferErrorCallback = uart_dma_error;
    }
    taskEXIT_CRITICAL();
    return status;
}

static void uart_dma_error(DMA_HandleTypeDef *hdma)
{
    UART_HandleTypeDef *huart = hdma->Parent;
    huart->ErrorCode |= HAL_UART_ERROR_DMA;

    /* 当前 F4 HAL 的 UART_DMAError 会同时结束两方向；这里仅结束故障 Stream 对应的 UART 状态。 */
    if (hdma == huart->hdmatx)
    {
        ATOMIC_CLEAR_BIT(huart->Instance->CR1, USART_CR1_TXEIE | USART_CR1_TCIE);
        huart->TxXferCount = 0U;
        huart->gState = HAL_UART_STATE_READY;
        /* 保留 DMAT，发送任务仍须成功中止 DMA 才能复用缓冲；不通知 RX。 */
        return;
    }

    ATOMIC_CLEAR_BIT(huart->Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE);
    ATOMIC_CLEAR_BIT(huart->Instance->CR3, USART_CR3_EIE);
    huart->RxXferCount = 0U;
    huart->RxState = HAL_UART_STATE_READY;
    huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
    /* 保留 DMAR，由接收任务的 AbortReceive 停止本 Stream 后重新启动；TX 完全不变。 */
    HAL_UART_ErrorCallback(huart);
}

uint16_t uart_rx_read(uart_rx_t *rx, uint8_t *buffer, bool *overrun)
{
    const uint32_t write_count = dma_write_count(rx);
    const uint32_t available = write_count - rx->read_count;
    *overrun = false;

    if (available > rx->size)
    {
        rx->read_count = write_count;
        *overrun = true;
        return 0U;
    }

    for (uint32_t index = 0U; index < available; index++)
    {
        buffer[index] = ((volatile uint8_t *)rx->buffer)[(rx->read_count + index) % rx->size];
    }

    /* 复制期间 DMA 仍在写；已被追上的数据不能继续送入解析器。 */
    const uint32_t latest_write_count = dma_write_count(rx);
    if (latest_write_count - rx->read_count > rx->size || rx->error_pending)
    {
        rx->read_count = latest_write_count;
        *overrun = true;
        return 0U;
    }

    rx->read_count += available;
    return (uint16_t)available;
}

static uint32_t dma_write_count(const uart_rx_t *rx)
{
    uint32_t wraps;
    uint32_t pending;
    uint16_t position;

    /* TC 已置位但回调尚未执行时也要计入一次环绕；重读排除跨越 TC 的采样。 */
    do
    {
        wraps = rx->wrap_count;
        pending = __HAL_DMA_GET_FLAG(rx->handle->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(rx->handle->hdmarx));
        position = (uint16_t)(rx->size - __HAL_DMA_GET_COUNTER(rx->handle->hdmarx));
    } while (wraps != rx->wrap_count
        || pending != __HAL_DMA_GET_FLAG(rx->handle->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(rx->handle->hdmarx)));

    if (pending != 0U || position == rx->size)
    {
        wraps++;
    }

    return wraps * rx->size + (position < rx->size ? position : 0U);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    (void)size;

    /* 二值信号量只负责唤醒，满时表示已有唤醒待处理，事件合并是预期行为。 */
    if (huart == remote_uart_rx.handle)
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC)
        {
            remote_uart_rx.wrap_count++;
        }
        (void)osSemaphoreRelease(RemoteSemHandle);
    }
    else if (huart == judge_uart_rx.handle)
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC)
        {
            judge_uart_rx.wrap_count++;
        }
        (void)osSemaphoreRelease(JudgeSemHandle);
    }
    else if (huart == host_uart_rx.handle)
    {
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC)
        {
            host_uart_rx.wrap_count++;
        }
        (void)osSemaphoreRelease(UartComSemHandle);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    /* 仅 TX DMA 错误：RX 仍在接收且无线路错误；TX 侧由各自发送状态机恢复，不重启 RX。 */
    const uint32_t rx_line_errors = HAL_UART_ERROR_PE | HAL_UART_ERROR_NE | HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE;
    if (huart->RxState == HAL_UART_STATE_BUSY_RX && (huart->ErrorCode & rx_line_errors) == 0U)
    {
        return;
    }

    if (huart == remote_uart_rx.handle)
    {
        remote_uart_rx.error_pending = true;
        (void)osSemaphoreRelease(RemoteSemHandle);
    }
    else if (huart == judge_uart_rx.handle)
    {
        judge_uart_rx.error_pending = true;
        (void)osSemaphoreRelease(JudgeSemHandle);
    }
    else if (huart == host_uart_rx.handle)
    {
        host_uart_rx.error_pending = true;
        (void)osSemaphoreRelease(UartComSemHandle);
    }
}
