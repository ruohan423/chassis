from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
hal = (ROOT / 'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c').read_text()
uart = (ROOT / 'user/control/uart/user_uart.c').read_text()
commun = (ROOT / 'user/control/commun/uart_commun.c').read_text()
judge = (ROOT / 'user/task/judge_task/judge_task.c').read_text()

def extract(text, signature):
    start = text.index(signature + '\n{')
    brace = text.index('{', start)
    end = brace + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end] + '\n'

support = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define USE_HAL_UART_REGISTER_CALLBACKS 0
#define USART_CR1_TXEIE 1U
#define USART_CR1_TCIE 2U
#define USART_CR1_RXNEIE 4U
#define USART_CR1_PEIE 8U
#define USART_CR1_IDLEIE 16U
#define USART_CR3_DMAT 1U
#define USART_CR3_DMAR 2U
#define USART_CR3_EIE 4U
#define USART_CR1_RE 32U
#define UART_IT_TC USART_CR1_TCIE
#define __HAL_UART_DISABLE_IT(handle, mask) ((handle)->Instance->CR1 &= ~(mask))
#define USART_SR_PE 1U
#define USART_SR_NE 2U
#define USART_SR_FE 4U
#define USART_SR_ORE 8U
#define USART_SR_RXNE 16U
#define USART_SR_IDLE 32U
#define USART_SR_TXE 64U
#define USART_SR_TC 128U
#define DMA_SxCR_EN 1U
#define DMA_SxCR_CIRC 2U
#define HAL_UART_RECEPTION_TOIDLE 1U
#define HAL_UART_RECEPTION_STANDARD 0U
#define HAL_UART_STATE_READY 0U
#define HAL_UART_STATE_BUSY_TX 1U
#define HAL_UART_STATE_BUSY_RX 2U
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_PE 1U
#define HAL_UART_ERROR_NE 2U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_ORE 8U
#define HAL_UART_ERROR_DMA 16U
#define HAL_DMA_ERROR_NONE 0U
#define HAL_DMA_ERROR_TIMEOUT 32U
#define HAL_UART_RXEVENT_TC 1U
#define HAL_UART_RXEVENT_IDLE 2U
#define DMA_CIRCULAR 1U
#define DMA_NORMAL 0U
#define RESET 0U
#define HAL_IS_BIT_SET(reg, mask) (((reg) & (mask)) != 0U)
#define ATOMIC_CLEAR_BIT(reg, mask) ((reg) &= ~(mask))
#define ATOMIC_SET_BIT(reg, mask) ((reg) |= (mask))
#define READ_REG(reg) (reg)
#define __HAL_DMA_GET_FLAG(handle, flag) ((void)(flag), (handle)->Instance->tc_flag)
#define __HAL_DMA_GET_TC_FLAG_INDEX(handle) ((void)(handle), 1U)
#define __HAL_DMA_GET_COUNTER(handle) host_dma_counter(handle)
#define __HAL_UART_CLEAR_IDLEFLAG(handle) ((handle)->Instance->SR &= ~USART_SR_IDLE)
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef struct { uint32_t CR, NDTR, tc_flag; } dma_regs_t;
typedef struct { uint32_t CR1, CR3, SR; } uart_regs_t;
typedef struct DMA_HandleTypeDef DMA_HandleTypeDef;
struct DMA_HandleTypeDef {
    void *Parent;
    dma_regs_t *Instance;
    struct { uint32_t Mode; } Init;
    uint32_t ErrorCode;
    void (*XferErrorCallback)(DMA_HandleTypeDef *);
    void (*XferAbortCallback)(DMA_HandleTypeDef *);
};
typedef struct {
    uart_regs_t *Instance;
    DMA_HandleTypeDef *hdmatx, *hdmarx;
    uint32_t gState, RxState, TxXferCount, RxXferCount, RxXferSize, ReceptionType, ErrorCode, RxEventType;
} UART_HandleTypeDef;
typedef struct {
    UART_HandleTypeDef *handle;
    uint8_t *buffer;
    uint16_t size;
    uint32_t read_count;
    volatile uint32_t wrap_count;
    volatile bool error_pending;
} uart_rx_t;
static uart_regs_t host_regs, judge_regs, remote_regs;
static dma_regs_t host_tx_regs, host_rx_regs, judge_tx_regs, judge_rx_regs, remote_rx_regs;
static UART_HandleTypeDef huart1, huart6, huart3;
static DMA_HandleTypeDef host_tx, host_rx, judge_tx, judge_rx, remote_rx;
static uint8_t host_rx_buffer[1024], judge_rx_buffer[1024], remote_rx_buffer[64];
static uart_rx_t remote_uart_rx = { .handle = &huart3, .buffer = remote_rx_buffer, .size = 64 };
static uart_rx_t judge_uart_rx = { .handle = &huart6, .buffer = judge_rx_buffer, .size = 1024 };
static uart_rx_t host_uart_rx = { .handle = &huart1, .buffer = host_rx_buffer, .size = 1024 };
static void *RemoteSemHandle = (void *)1, *JudgeSemHandle = (void *)2, *UartComSemHandle = (void *)3;
static unsigned wakes[4], critical_depth, tx_submissions, tx_completions;
static uint32_t clock_tick;
static bool dma_abort_timeout, dma_abort_false_success, tx_fail_active;
static unsigned counter_reads, counter_advance_at;
static uint32_t counter_advance_total;
static uint32_t host_dma_counter(DMA_HandleTypeDef *dma)
{
    if (++counter_reads == counter_advance_at)
    {
        host_uart_rx.wrap_count = counter_advance_total / host_uart_rx.size;
        dma->Instance->NDTR = host_uart_rx.size - counter_advance_total % host_uart_rx.size;
    }
    return dma->Instance->NDTR;
}
static int osSemaphoreRelease(void *sem) { wakes[(uintptr_t)sem]++; return 0; }
static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static int32_t osKernelLock(void) { return 0; }
static int32_t osKernelRestoreLock(int32_t lock) { assert(lock == 0); return 0; }
static void taskENTER_CRITICAL(void) { critical_depth++; }
static void taskEXIT_CRITICAL(void) { assert(critical_depth); critical_depth--; }
static void UART_DMAError(DMA_HandleTypeDef *hdma);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
static HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *hdma)
{
    assert(critical_depth == 0);
    if (dma_abort_timeout) { hdma->ErrorCode = HAL_DMA_ERROR_TIMEOUT; return HAL_TIMEOUT; }
    if (!dma_abort_false_success) hdma->Instance->CR &= ~DMA_SxCR_EN;
    return HAL_OK;
}
static uint32_t HAL_DMA_GetError(DMA_HandleTypeDef *hdma) { return hdma->ErrorCode; }
static HAL_StatusTypeDef HAL_DMA_Abort_IT(DMA_HandleTypeDef *hdma)
{
    hdma->Instance->CR &= ~DMA_SxCR_EN;
    if (hdma->XferAbortCallback) hdma->XferAbortCallback(hdma);
    return HAL_OK;
}
static HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *buffer, uint16_t size)
{
    assert(critical_depth == 1 && buffer && size);
    huart->hdmarx->XferErrorCallback = UART_DMAError;
    huart->hdmarx->ErrorCode = 0;
    huart->hdmarx->Instance->NDTR = size;
    huart->hdmarx->Instance->CR |= DMA_SxCR_EN;
    huart->RxState = HAL_UART_STATE_BUSY_RX;
    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->ErrorCode = 0;
    huart->Instance->CR1 |= USART_CR1_IDLEIE;
    huart->Instance->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
    return HAL_OK;
}
static HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    assert(critical_depth == 1 && buffer && length);
    huart->hdmatx->XferErrorCallback = UART_DMAError;
    huart->hdmatx->ErrorCode = 0;
    huart->TxXferCount = length;
    huart->gState = HAL_UART_STATE_BUSY_TX;
    huart->ErrorCode = 0;
    huart->hdmatx->Instance->CR |= DMA_SxCR_EN;
    huart->Instance->CR3 |= USART_CR3_DMAT;
    tx_submissions++;
    return tx_fail_active ? HAL_ERROR : HAL_OK;
}
static uint32_t HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *huart) { return huart->RxEventType; }
static void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    assert((huart->hdmatx->Instance->CR & DMA_SxCR_EN) == 0 && huart->gState == HAL_UART_STATE_READY);
    tx_completions++;
}
static void UART_Receive_IT(UART_HandleTypeDef *huart) { (void)huart; }
static void UART_Transmit_IT(UART_HandleTypeDef *huart) { (void)huart; }
'''

source = support
for sig in ['static void UART_EndTxTransfer(UART_HandleTypeDef *huart)',
            'static void UART_EndRxTransfer(UART_HandleTypeDef *huart)',
            'static void UART_DMAError(DMA_HandleTypeDef *hdma)',
            'HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)',
            'HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)',
            'static void UART_DMAAbortOnError(DMA_HandleTypeDef *hdma)',
            'static void UART_DMATransmitCplt(DMA_HandleTypeDef *hdma)',
            'static HAL_StatusTypeDef UART_EndTransmit_IT(UART_HandleTypeDef *huart)']:
    source += extract(hal, sig)
source += re.sub(r'^#include[^\n]*\n', '', uart, flags=re.M)
source += extract(hal, 'void HAL_UART_IRQHandler(UART_HandleTypeDef *huart)')
source += r'''
#define UART_FRAME_OVERHEAD 10U
#define UART_FRAME_CRC_SIZE 2U
#define UART_FRAME_SOF 0x5AU
#define UART_STATE_PAYLOAD_SIZE 9U
#define UART_CONTROL_PAYLOAD_SIZE 23U
#define UART_SENTRY_PAYLOAD_SIZE 4U
#define UART_RADAR_PAYLOAD_SIZE 7U
#define UART_STATE_FRAME_SIZE 19U
#define UART_CONTROL_FRAME_SIZE 33U
#define UART_SENTRY_FRAME_SIZE 14U
#define UART_RADAR_FRAME_SIZE 17U
#define UART_CMD_ID_STATE 0x1001U
#define UART_CMD_ID_CONTROL 0x1002U
#define UART_CMD_ID_SENTRY 0x1003U
#define UART_CMD_ID_RADAR 0x1004U
#define UART_RADAR_AGE_INVALID 0xFFFFU
#define UART_RADAR_RX_DELAY_MS 1U
#define UART_SEND_MIN_INTERVAL_MS 2U
#define UART_STATE_SEND_INTERVAL_MS 10U
#define UART_JUDGE_PACKET_COUNT 16U
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define UART_SENTRY_ACTIVATE_MASK 0x01000000U
#define UART_RX_BUFFER_SIZE 1024U
static uint32_t last_receive_tick;
static uint32_t tx_start_tick, last_send_tick, state_send_tick;
static bool has_sent_packet, has_sent_state, tx_abort_pending;
static uint8_t next_judge_packet, tx_buffer[50], receive_frame[33], receive_frame_length;
typedef struct { float vx, vy, wz; bool chassis_spin; } uart_receive_cmd_t;
typedef struct { uint32_t timestamp; float yaw_rad; uint32_t seq; bool valid; } uart_radar_obs_t;
static uart_receive_cmd_t received_command;
static uart_radar_obs_t received_radar;
static bool command_pending;
static struct { uint32_t tick; bool online, pitch_status, energy_mechanis_done; } gimbal_data;
static struct { bool valid; float yaw_rad, yaw_rate; } imu_data;
static struct { bool aligned; float world_yaw_rad; uint32_t tick; } world_heading_data;
static bool imu_is_fresh(uint32_t tick) { (void)tick; return imu_data.valid; }
static bool world_heading_is_fresh(uint32_t tick) { (void)tick; return world_heading_data.aligned; }
static struct { uint32_t update_tick[16]; uint32_t valid_mask; uint8_t payload; } judge_data;
typedef struct { uint16_t command_id; unsigned data_id; uint16_t offset; uint8_t length; } uart_judge_packet_t;
static const uart_judge_packet_t judge_packets[16] = {
    {0x207U, 0, offsetof(__typeof__(judge_data), payload), 1},
    [1 ... 15] = {.data_id = 1},
};
static uint32_t judge_sent_ticks[16];
static uint16_t judge_sent_mask;
typedef struct { uint32_t sentry_cmd; } sentry_cmd_t;
typedef struct { uint8_t pitch_cmd, gimabal_model; float gimabal_tar_angle, gimabal_pat_angle; } gimbal_active_t;
static void can_update_gimbal(const gimbal_active_t *data) { (void)data; }
static uint32_t sent_sentry;
static bool sent_sentry_valid;
static void judge_send_sentry(const sentry_cmd_t *data) { sent_sentry = data->sentry_cmd; sent_sentry_valid = true; }
'''
source += re.search(r'static const uint16_t crc16_table\[256\] = \{.*?\n\};', commun, re.S).group(0) + '\n'
for sig in ['uint16_t uart_crc16(const uint8_t *data, uint16_t length)',
            'void uart_commun_reset(void)',
            'static bool uart_transmit(uint16_t length, uint32_t now_tick)',
            'static bool uart_send_state(uint32_t now_tick)',
            'static bool uart_send_judge(uint32_t now_tick, uint8_t index)',
            'void uart_send_update(uint32_t now_tick)',
            'static uint8_t expected_frame_size(const uint8_t *header)',
            'static bool process_frame(uint32_t now_tick, bool *radar_received)',
            'bool uart_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks, bool *radar_received)',
            'bool uart_read_radar(uart_radar_obs_t *obs)',
            'bool uart_read_command(uart_receive_cmd_t *command)']:
    source += extract(commun, sig)
source += r'''
#define JUDGE_FRAME_MAX_SIZE 127U
#define JUDGE_TX_TIMEOUT_MS 50U
#define JUDGE_TX_INTERVAL_MS 34U
#define JUDGE_TX_RETRY_MAX 2U
static unsigned judge_pack_calls;
static uint16_t judge_pack_tx(uint8_t *frame, uint32_t tick)
{
    (void)tick; judge_pack_calls++; memset(frame, 0x6C, 16); return 16;
}
'''
source += extract(judge, 'static void process_transmit(uint32_t now_tick)')
source += r'''
static void prepare(void)
{
    memset(&host_regs, 0, sizeof(host_regs));
    memset(&judge_regs, 0, sizeof(judge_regs));
    memset(&host_tx_regs, 0, sizeof(host_tx_regs));
    memset(&host_rx_regs, 0, sizeof(host_rx_regs));
    memset(&judge_tx_regs, 0, sizeof(judge_tx_regs));
    memset(&judge_rx_regs, 0, sizeof(judge_rx_regs));
    host_tx = (DMA_HandleTypeDef){ .Parent = &huart1, .Instance = &host_tx_regs };
    host_rx = (DMA_HandleTypeDef){ .Parent = &huart1, .Instance = &host_rx_regs, .Init.Mode = DMA_CIRCULAR };
    judge_tx = (DMA_HandleTypeDef){ .Parent = &huart6, .Instance = &judge_tx_regs };
    judge_rx = (DMA_HandleTypeDef){ .Parent = &huart6, .Instance = &judge_rx_regs, .Init.Mode = DMA_CIRCULAR };
    remote_rx = (DMA_HandleTypeDef){ .Parent = &huart3, .Instance = &remote_rx_regs, .Init.Mode = DMA_CIRCULAR };
    huart1 = (UART_HandleTypeDef){ .Instance = &host_regs, .hdmatx = &host_tx, .hdmarx = &host_rx };
    huart6 = (UART_HandleTypeDef){ .Instance = &judge_regs, .hdmatx = &judge_tx, .hdmarx = &judge_rx };
    huart3 = (UART_HandleTypeDef){ .Instance = &remote_regs, .hdmarx = &remote_rx };
    memset(wakes, 0, sizeof(wakes)); memset(tx_buffer, 0xAA, sizeof(tx_buffer));
    host_uart_rx.error_pending = judge_uart_rx.error_pending = false;
    tx_start_tick = last_send_tick = state_send_tick = 0;
    has_sent_packet = has_sent_state = tx_abort_pending = false;
    dma_abort_timeout = dma_abort_false_success = tx_fail_active = false;
    tx_submissions = tx_completions = 0;
    judge_data.valid_mask = 0;
    judge_sent_mask = 0; next_judge_packet = 0;
    imu_data.valid = true; imu_data.yaw_rad = 1.0f; imu_data.yaw_rate = 2.0f;
    gimbal_data = (__typeof__(gimbal_data)){0}; sent_sentry = 0; sent_sentry_valid = false;
    clock_tick = 0;
    assert(uart_rx_start(&host_uart_rx));
    assert(host_rx.XferErrorCallback == uart_dma_error);
}
static void publish_command(void)
{
    memset(receive_frame, 0, sizeof(receive_frame));
    receive_frame[0] = UART_FRAME_SOF; receive_frame[1] = UART_CONTROL_PAYLOAD_SIZE;
    receive_frame[2] = (uint8_t)UART_CMD_ID_CONTROL; receive_frame[3] = UART_CMD_ID_CONTROL >> 8;
    float vx = 1.25f, vy = -2.5f, wz = 3.0f;
    memcpy(receive_frame + 8, &vx, 4); memcpy(receive_frame + 12, &vy, 4); memcpy(receive_frame + 16, &wz, 4);
    receive_frame[20] = 1;
    uint16_t crc = uart_crc16(receive_frame, 31);
    receive_frame[31] = crc; receive_frame[32] = crc >> 8;
    receive_frame_length = sizeof(receive_frame);
    bool radar = false;
    assert(process_frame(0, &radar)); assert(command_pending && receive_frame_length == 0);
}
static void assert_pending_survives(void)
{
    receive_frame_length = 7;
    uart_commun_reset();
    assert(receive_frame_length == 0 && command_pending);
    uart_receive_cmd_t output;
    assert(uart_read_command(&output));
    assert(output.vx == 1.25f && output.vy == -2.5f && output.wz == 3.0f && output.chassis_spin);
    assert(!uart_read_command(&output));
}
static uint32_t producer_count;
static uint16_t wire_crc(const uint8_t *bytes, unsigned length)
{
    uint16_t crc = 0xFFFFU;
    for (unsigned i = 0; i < length; i++)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; bit++) crc = (crc >> 1) ^ ((crc & 1U) ? 0x8408U : 0U);
    }
    return crc;
}
static void wire_finish(uint8_t *bytes, unsigned length)
{
    uint16_t crc = wire_crc(bytes, length - 2);
    bytes[length - 2] = crc; bytes[length - 1] = crc >> 8;
}
static void wire_control(uint8_t *bytes, float vx)
{
    memset(bytes, 0, 33); bytes[0] = 0x5A; bytes[1] = 23; bytes[2] = 2; bytes[3] = 0x10;
    float vy = -2.5f, wz = 3.0f;
    memcpy(bytes + 8, &vx, 4); memcpy(bytes + 12, &vy, 4); memcpy(bytes + 16, &wz, 4);
    bytes[20] = 1; wire_finish(bytes, 33);
}
static void receive_prepare(void)
{
    prepare(); command_pending = false; receive_frame_length = 0; last_receive_tick = 0;
    received_radar = (uart_radar_obs_t){0}; producer_count = 0;
    counter_reads = counter_advance_at = 0; counter_advance_total = 0;
}
static void produce(const uint8_t *bytes, unsigned length)
{
    for (unsigned i = 0; i < length; i++) host_rx_buffer[(producer_count++) % 1024] = bytes[i];
    host_uart_rx.wrap_count = producer_count / 1024;
    host_rx_regs.NDTR = 1024 - producer_count % 1024;
}
static bool receive_at(uint32_t tick)
{
    bool radar;
    return uart_receive_process(tick, 50, &radar);
}
static void test_receive(void)
{
    uint8_t bytes[33]; uart_receive_cmd_t output;
    wire_control(bytes, 1.25f);
    assert(uart_crc16(bytes, 31) == wire_crc(bytes, 31));
    for (unsigned split = 0; split <= 33; split++)
    {
        receive_prepare(); produce(bytes, split);
        assert(receive_at(100) == (split == 33));
        produce(bytes + split, 33 - split);
        assert(receive_at(101) == (split != 33));
        assert(uart_read_command(&output) && output.vx == 1.25f && output.chassis_spin);
        assert(!uart_read_command(&output));
    }
    receive_prepare();
    uint8_t noise[1000]; memset(noise, 0xE3, sizeof(noise));
    produce(noise, 1000); assert(!receive_at(1));
    produce(bytes, 33); assert(receive_at(2)); /* 帧跨 DMA 环尾。 */
    assert(uart_read_command(&output) && output.vx == 1.25f);
    for (unsigned bit = 0; bit < 33 * 8; bit++)
    {
        receive_prepare(); bytes[bit / 8] ^= 1U << (bit % 8);
        produce(bytes, 33); assert(!receive_at(1) && !command_pending);
        bytes[bit / 8] ^= 1U << (bit % 8);
        produce(bytes, 33); assert(receive_at(2) && uart_read_command(&output));
    }
    receive_prepare();
    for (unsigned i = 0; i < 3; i++) { wire_control(bytes, (float)i); produce(bytes, 33); }
    assert(receive_at(1) && uart_read_command(&output) && output.vx == 2.0f);
    wire_control(bytes, 1.25f);
    receive_prepare(); produce(bytes, 8); assert(!receive_at(1));
    produce(bytes, 33); assert(receive_at(51) && uart_read_command(&output));
    receive_prepare(); produce(bytes, 33); assert(receive_at(1));
    produce(noise, 1000); produce(noise, 25);
    assert(!receive_at(2) && command_pending && receive_frame_length == 0);
    assert(uart_read_command(&output) && output.vx == 1.25f);
    produce(bytes, 33); assert(receive_at(3));
    receive_prepare(); produce(bytes, 33);
    counter_advance_at = 2; counter_advance_total = 1025;
    assert(!receive_at(1) && !command_pending && host_uart_rx.read_count == 1025);
    producer_count = 1025; counter_advance_at = 0; produce(bytes, 33);
    assert(receive_at(2) && uart_read_command(&output));
    receive_prepare(); producer_count = 1024; host_uart_rx.wrap_count = 0;
    host_rx_regs.NDTR = 1024; host_rx_regs.tc_flag = 1;
    assert(dma_write_count(&host_uart_rx) == 1024);
    host_rx_regs.tc_flag = 0; huart1.RxEventType = HAL_UART_RXEVENT_TC;
    HAL_UARTEx_RxEventCallback(&huart1, 1); /* Size 不作为数据边界。 */
    assert(dma_write_count(&host_uart_rx) == 1024 && host_uart_rx.wrap_count == 1);
    puts("PASS UART RX: 34 个分片点、跨环帧、264 个单比特错误、多帧最新值、残帧超时、溢出/复制追上与 TC 待处理中断");
    receive_prepare();
    uint8_t radar[17] = {0x5A, 7, 4, 0x10}, sentry[14] = {0x5A, 4, 3, 0x10};
    float yaw = 0.5f; memcpy(radar + 8, &yaw, 4); radar[12] = 10; radar[14] = 1;
    wire_finish(radar, 17); wire_finish(sentry, 14);
    gimbal_data.online = true; gimbal_data.tick = 0; gimbal_data.energy_mechanis_done = true;
    produce(radar, 17); produce(sentry, 14); produce(bytes, 33);
    bool radar_received; assert(uart_receive_process(100, 50, &radar_received) && radar_received);
    uart_radar_obs_t observation; assert(uart_read_radar(&observation));
    assert(observation.valid && observation.timestamp == 89 && observation.yaw_rad == 0.5f && observation.seq == 1);
    assert(uart_read_command(&output) && output.vx == 1.25f);
    assert(sent_sentry_valid && sent_sentry == 0x01000000U); /* 云台请求开符：强制置 bit24 */
    yaw = NAN; memcpy(radar + 8, &yaw, 4); wire_finish(radar, 17); produce(radar, 17);
    assert(!receive_at(101)); assert(uart_read_radar(&observation) && observation.seq == 1 && observation.valid);
    radar[14] = 0; wire_finish(radar, 17); produce(radar, 17); assert(receive_at(102));
    assert(uart_read_radar(&observation) && !observation.valid && observation.yaw_rad == 0 && observation.seq == 2);
    received_radar.seq = UINT32_MAX; produce(radar, 17); assert(receive_at(103));
    assert(uart_read_radar(&observation) && observation.seq == 1);
    command_pending = false; bytes[21] = 4; wire_finish(bytes, 33); produce(bytes, 33);
    assert(!receive_at(104) && !command_pending);
    /* 开符位取或：CAN=0 保持上位机原值，CAN=1 强制置 1，云台超时回退上位机值。 */
    uint32_t sentry_cmd = 0x01000000U; memcpy(sentry + 8, &sentry_cmd, 4); wire_finish(sentry, 14);
    gimbal_data.energy_mechanis_done = false;
    produce(sentry, 14); assert(receive_at(105) && sent_sentry == 0x01000000U);
    sentry_cmd = 0; memcpy(sentry + 8, &sentry_cmd, 4); wire_finish(sentry, 14);
    gimbal_data.energy_mechanis_done = true;
    produce(sentry, 14); assert(receive_at(106) && sent_sentry == 0x01000000U);
    gimbal_data.tick = 100; /* 距当前 tick 超过 20 ms，云台链路过期。 */
    produce(sentry, 14); assert(receive_at(107) && sent_sentry == 0);
    gimbal_data.tick = 0; gimbal_data.online = false; sentry_cmd = 0x01000000U;
    memcpy(sentry + 8, &sentry_cmd, 4); wire_finish(sentry, 14);
    produce(sentry, 14); assert(receive_at(108) && sent_sentry == 0x01000000U);
    puts("PASS UART RX: 雷达/哨兵/控制混合帧、雷达 NaN 不污染旧状态、显式无效清零、seq 回绕与非法控制枚举拒绝、开符位按云台请求取或");
}
static int test_judge_loss(void)
{
    prepare(); imu_data.valid = false;
    judge_data.valid_mask = 1; judge_data.update_tick[0] = 1;
    uart_send_update(0); assert(tx_submissions == 1);
    host_tx.ErrorCode = 1; host_tx.XferErrorCallback(&host_tx);
    uart_send_update(50); uart_send_update(52); uart_send_update(100);
    printf("UART 裁判单次转发 TX DMA 错误后: 提交数=%u，原命令已发标志=%u，DMA已释放=%u\n",
           tx_submissions, judge_sent_mask, !(host_tx_regs.CR & DMA_SxCR_EN));
    fflush(stdout);
    /* 期望瞬态失败后的这条未送达更新仍有有界恢复机会；当前实现会丢失。 */
    assert(tx_submissions >= 2);
    return 0;
}
int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "--case") == 0 && strcmp(argv[2], "judge-loss") == 0)
        return test_judge_loss();
    assert(argc == 1);
    /* 原始真实 HAL 基线：RX DMA 错误会把仍发送的 TX 提前置 READY。 */
    prepare(); uart_send_update(0); UART_DMAError(&host_rx);
    assert(huart1.RxState == HAL_UART_STATE_READY && huart1.gState == HAL_UART_STATE_READY);
    assert(host_tx_regs.CR & DMA_SxCR_EN); assert(host_uart_rx.error_pending);
    uint8_t snapshot[50]; memcpy(snapshot, tx_buffer, sizeof(snapshot));
    uart_send_update(2);
    assert(tx_submissions == 1 && memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0);
    puts("PASS actual HAL dual-direction error baseline + active TX buffer ownership gate");

    /* TX DMA 错误不改变任何 RX 字段/中断/数据或已校验命令。 */
    prepare(); publish_command(); uart_send_update(0);
    assert(host_tx.XferErrorCallback == uart_dma_error);
    uint32_t rx_cr1 = host_regs.CR1, rx_cr3 = host_regs.CR3;
    host_tx.ErrorCode = 1; host_tx.XferErrorCallback(&host_tx);
    assert(huart1.RxState == HAL_UART_STATE_BUSY_RX && huart1.ReceptionType == HAL_UART_RECEPTION_TOIDLE);
    assert((host_regs.CR1 & (USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE))
        == (rx_cr1 & (USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE)));
    assert((host_regs.CR3 & (USART_CR3_DMAR | USART_CR3_EIE)) == (rx_cr3 & (USART_CR3_DMAR | USART_CR3_EIE)));
    assert(host_rx_regs.CR & DMA_SxCR_EN); assert(!host_uart_rx.error_pending && wakes[3] == 0);
    memcpy(snapshot, tx_buffer, sizeof(snapshot)); uart_send_update(49);
    assert(tx_submissions == 1 && memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0);
    assert_pending_survives();
    /* Abort 超时后即使下一次 HAL 返回 OK，Stream 未停仍不可复用。 */
    dma_abort_timeout = true; uart_send_update(50);
    assert(tx_abort_pending && (host_tx_regs.CR & DMA_SxCR_EN));
    dma_abort_timeout = false; dma_abort_false_success = true; uart_send_update(52);
    assert(tx_abort_pending && memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0);
    host_tx_regs.CR &= ~DMA_SxCR_EN; dma_abort_false_success = false; uart_send_update(54);
    assert(!tx_abort_pending && tx_submissions == 1); uart_send_update(56);
    assert(tx_submissions == 2 && host_tx.XferErrorCallback == uart_dma_error);
    puts("PASS TX-only error, preserved RX/command, 50ms abort failure and false-success protection");

    /* RX DMA 错误仅恢复 RX；同时活跃的 TX DMA 与源缓冲完全保持。 */
    prepare(); publish_command(); uart_send_update(0); memcpy(snapshot, tx_buffer, sizeof(snapshot));
    host_rx.XferErrorCallback(&host_rx);
    assert(huart1.gState == HAL_UART_STATE_BUSY_TX && huart1.TxXferCount == 19);
    assert(host_regs.CR3 & USART_CR3_DMAT); assert(host_tx_regs.CR & DMA_SxCR_EN);
    assert(host_uart_rx.error_pending && wakes[3] == 1);
    assert(uart_rx_start(&host_uart_rx)); assert(host_rx.XferErrorCallback == uart_dma_error);
    assert(huart1.gState == HAL_UART_STATE_BUSY_TX && (host_tx_regs.CR & DMA_SxCR_EN));
    uart_send_update(2); assert(memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0);
    assert_pending_survives();
    puts("PASS RX-only DMA restart leaves active TX and validated pending command intact");

    /* 实际 HAL_UART_IRQHandler 线路错误路径：异步中止 RX，不结束 TX。 */
    for (unsigned i = 0; i < 4; i++) {
        const uint32_t line_flags[] = {USART_SR_PE, USART_SR_NE, USART_SR_FE, USART_SR_ORE};
        prepare(); publish_command(); uart_send_update(0); memcpy(snapshot, tx_buffer, sizeof(snapshot));
        host_regs.CR1 |= USART_CR1_PEIE; host_regs.SR = line_flags[i];
        HAL_UART_IRQHandler(&huart1);
        assert(huart1.RxState == HAL_UART_STATE_READY && huart1.gState == HAL_UART_STATE_BUSY_TX);
        assert(host_tx_regs.CR & DMA_SxCR_EN); assert(host_regs.CR3 & USART_CR3_DMAT);
        assert(host_uart_rx.error_pending && wakes[3] == 1);
        assert(uart_rx_start(&host_uart_rx)); uart_send_update(2);
        assert(memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0); assert_pending_survives();
    }
    puts("PASS exact HAL RX PE/NE/FE/ORE paths preserve active TX and pending command");

    /* 正常完成：只有真实 DMA TC + UART TC 后才重新组帧。 */
    prepare(); uart_send_update(0); memcpy(snapshot, tx_buffer, sizeof(snapshot));
    host_tx_regs.CR &= ~DMA_SxCR_EN; UART_DMATransmitCplt(&host_tx); uart_send_update(10);
    assert(tx_submissions == 1 && memcmp(snapshot, tx_buffer, sizeof(snapshot)) == 0);
    UART_EndTransmit_IT(&huart1); uart_send_update(12);
    assert(tx_completions == 1 && tx_submissions == 2);
    puts("PASS actual HAL DMA completion + UART completion ownership release");

    /* 新 IMU 无效回退与状态提交失败后 active DMA 的构帧前门。 */
    prepare(); imu_data.valid = false; judge_data.valid_mask = 1; judge_data.update_tick[0] = 1;
    uart_send_update(0); assert(tx_submissions == 1 && tx_buffer[2] == 7 && tx_buffer[3] == 2);
    prepare(); judge_data.valid_mask = 1; judge_data.update_tick[0] = 1; tx_fail_active = true;
    uart_send_update(0); assert(tx_submissions == 1 && tx_buffer[2] == 1 && tx_buffer[3] == 0x10);
    puts("PASS invalid IMU judge forwarding and failed state submit active-buffer protection");

    /* UART6 同样安装方向回调且在中止失败前不重组帧。 */
    prepare(); assert(uart_rx_start(&judge_uart_rx)); process_transmit(100);
    assert(judge_pack_calls == 1 && tx_submissions == 1 && judge_tx.XferErrorCallback == uart_dma_error);
    judge_tx.XferErrorCallback(&judge_tx);
    assert(huart6.RxState == HAL_UART_STATE_BUSY_RX && !judge_uart_rx.error_pending && wakes[2] == 0);
    dma_abort_timeout = true; process_transmit(150); assert(judge_pack_calls == 1 && tx_submissions == 1);
    dma_abort_timeout = false; dma_abort_false_success = true; process_transmit(152);
    assert(judge_pack_calls == 1 && tx_submissions == 1);
    judge_tx_regs.CR &= ~DMA_SxCR_EN; dma_abort_false_success = false; process_transmit(154);
    process_transmit(156); assert(judge_pack_calls == 1 && tx_submissions == 2);
    puts("PASS UART6 direction isolation and stable same-frame bounded retry after confirmed abort");
    test_receive();
    uart_radar_obs_t observation; assert(uart_read_radar(&observation) && !observation.valid);
    assert(critical_depth == 0);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='sentry-uart-regression-') as directory:
    test = Path(directory) / 'regression.c'
    binary = Path(directory) / 'regression'
    test.write_text(source)
    subprocess.run(['gcc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                    '-fno-omit-frame-pointer', str(test), '-lm', '-o', str(binary)], check=True)
    subprocess.run([str(binary), *sys.argv[1:]], check=True)
