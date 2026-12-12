#ifndef SENTRY_CHASSIS_USER_UART_H
#define SENTRY_CHASSIS_USER_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

typedef struct
{
    UART_HandleTypeDef *handle;
    uint8_t *buffer; /* 调用方持有的循环 DMA 缓冲区 */
    uint16_t size;   /* 缓冲长度，须为 2 的幂 */
    uint32_t read_count;
    volatile uint32_t wrap_count;
    volatile bool error_pending;
} uart_rx_t;

extern uart_rx_t remote_uart_rx;
extern uart_rx_t judge_uart_rx;
extern uart_rx_t host_uart_rx;
extern osSemaphoreId_t RemoteSemHandle;
extern osSemaphoreId_t JudgeSemHandle;
extern osSemaphoreId_t UartComSemHandle;

bool uart_rx_start(uart_rx_t *rx);
/* 仅任务调用；调用方持有 DMA 可访问缓冲，发送完成或成功中止前保持内容不变。 */
HAL_StatusTypeDef uart_tx_start(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length);
/* 输出 buffer 至少为 rx->size 字节；溢出时 *overrun 置真，上层须复位解析。 */
uint16_t uart_rx_read(uart_rx_t *rx, uint8_t *buffer, bool *overrun);

#endif
