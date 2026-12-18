#include "uart_commun.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "can_commun.h"
#include "FreeRTOS.h"
#include "task.h"
#include "world_heading.h"
#include "judge.h"
#include "usart.h"

#define UART_RX_BUFFER_SIZE             1024U
#define UART_STATE_FRAME_SIZE           (UART_FRAME_OVERHEAD + UART_STATE_PAYLOAD_SIZE)
#define UART_CONTROL_FRAME_SIZE         (UART_FRAME_OVERHEAD + UART_CONTROL_PAYLOAD_SIZE)
#define UART_SENTRY_FRAME_SIZE          (UART_FRAME_OVERHEAD + UART_SENTRY_PAYLOAD_SIZE)
#define UART_RADAR_FRAME_SIZE           (UART_FRAME_OVERHEAD + UART_RADAR_PAYLOAD_SIZE)
#define UART_RX_MAX_FRAME_SIZE          UART_CONTROL_FRAME_SIZE
#define UART_JUDGE_PACKET_COUNT         16U
#define UART_JUDGE_PACKET_MAX_DATA_SIZE sizeof(ground_robot_position_t)
#define UART_TX_BUFFER_SIZE             (UART_FRAME_OVERHEAD + UART_JUDGE_PACKET_MAX_DATA_SIZE)
#define UART_SENTRY_ACTIVATE_MASK       0x01000000U /* 0x0120 bit24：确认使能量机关进入激活状态 */

typedef struct
{
    uint16_t command_id;
    judge_data_id_t data_id;
    uint16_t offset;
    uint8_t length;
} uart_judge_packet_t;

_Static_assert(sizeof(float) == 4U && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "UART 协议要求小端 32 位浮点数");
_Static_assert(sizeof(sentry_cmd_t) == UART_SENTRY_PAYLOAD_SIZE, "UART 哨兵载荷大小不匹配");
_Static_assert(sizeof(ground_robot_position_t) == 40U, "UART 地面机器人位置载荷大小不匹配");
_Static_assert(UART_RX_MAX_FRAME_SIZE >= UART_SENTRY_FRAME_SIZE && UART_RX_MAX_FRAME_SIZE >= UART_RADAR_FRAME_SIZE,
               "接收拼帧缓冲须容纳全部上位机下行帧");
_Static_assert(UART_TX_BUFFER_SIZE >= UART_STATE_FRAME_SIZE, "发送缓冲须容纳底盘状态帧");

static uint8_t dma_buffer[UART_RX_BUFFER_SIZE];
uart_rx_t host_uart_rx = {
    .handle = &huart1,
    .buffer = dma_buffer,
    .size = UART_RX_BUFFER_SIZE,
};

static const uart_judge_packet_t judge_packets[UART_JUDGE_PACKET_COUNT] = {
    {0x0001U, JUDGE_DATA_GAME_STATUS, offsetof(judge_data_package_t, game_status), sizeof(game_status_t)},
    {0x0002U, JUDGE_DATA_GAME_RESULT, offsetof(judge_data_package_t, game_result), sizeof(game_result_t)},
    {0x0003U, JUDGE_DATA_ROBOT_HP, offsetof(judge_data_package_t, robot_hp), sizeof(game_robot_hp_t)},
    {0x0101U, JUDGE_DATA_EVENT, offsetof(judge_data_package_t, event), sizeof(event_data_t)},
    {0x0104U, JUDGE_DATA_WARNING, offsetof(judge_data_package_t, warning), sizeof(referee_warning_t)},
    {0x0105U, JUDGE_DATA_DART_INFO, offsetof(judge_data_package_t, dart_info), sizeof(dart_info_t)},
    {0x0201U, JUDGE_DATA_ROBOT_STATUS, offsetof(judge_data_package_t, robot_status), sizeof(robot_status_t)},
    {0x0202U, JUDGE_DATA_POWER_HEAT, offsetof(judge_data_package_t, power_heat), sizeof(power_heat_data_t)},
    {0x0203U, JUDGE_DATA_ROBOT_POS, offsetof(judge_data_package_t, robot_pos), sizeof(robot_pos_t)},
    {0x0204U, JUDGE_DATA_BUFF, offsetof(judge_data_package_t, buff), sizeof(buff_t)},
    {0x0206U, JUDGE_DATA_HURT, offsetof(judge_data_package_t, hurt), sizeof(hurt_data_t)},
    {0x0207U, JUDGE_DATA_SHOOT, offsetof(judge_data_package_t, shoot), sizeof(shoot_data_t)},
    {0x0208U, JUDGE_DATA_PROJECTILE_ALLOWANCE, offsetof(judge_data_package_t, projectile_allowance), sizeof(projectile_allowance_t)},
    {0x0209U, JUDGE_DATA_RFID, offsetof(judge_data_package_t, rfid), sizeof(rfid_status_t)},
    {0x020BU, JUDGE_DATA_GROUND_POSITION, offsetof(judge_data_package_t, ground_position), sizeof(ground_robot_position_t)},
    {0x020DU, JUDGE_DATA_SENTRY_INFO, offsetof(judge_data_package_t, sentry_info), sizeof(sentry_info_t)},
};
_Static_assert(sizeof(judge_packets) / sizeof(judge_packets[0]) == UART_JUDGE_PACKET_COUNT, "UART 裁判数据包数量不匹配");

static uint8_t receive_frame[UART_RX_MAX_FRAME_SIZE];
static uint8_t receive_frame_length;
static uint32_t last_receive_tick;
static uart_receive_cmd_t received_command;
static bool command_pending;
static uart_radar_obs_t received_radar;
static uint8_t tx_buffer[UART_TX_BUFFER_SIZE];
static uint32_t judge_sent_ticks[UART_JUDGE_PACKET_COUNT];
static uint16_t judge_sent_mask;
static uint8_t next_judge_packet;
static uint32_t last_send_tick;
static uint32_t state_send_tick;
static uint32_t tx_start_tick;
static bool has_sent_packet;
static bool has_sent_state;
static bool tx_abort_pending;

/* USART1 帧尾 CRC16 查表值：反射多项式 0x8408（0x1021），初值 0xFFFF，参数与裁判链路一致。 */
static const uint16_t crc16_table[256] = {
    0x0000U, 0x1189U, 0x2312U, 0x329BU, 0x4624U, 0x57ADU, 0x6536U, 0x74BFU,
    0x8C48U, 0x9DC1U, 0xAF5AU, 0xBED3U, 0xCA6CU, 0xDBE5U, 0xE97EU, 0xF8F7U,
    0x1081U, 0x0108U, 0x3393U, 0x221AU, 0x56A5U, 0x472CU, 0x75B7U, 0x643EU,
    0x9CC9U, 0x8D40U, 0xBFDBU, 0xAE52U, 0xDAEDU, 0xCB64U, 0xF9FFU, 0xE876U,
    0x2102U, 0x308BU, 0x0210U, 0x1399U, 0x6726U, 0x76AFU, 0x4434U, 0x55BDU,
    0xAD4AU, 0xBCC3U, 0x8E58U, 0x9FD1U, 0xEB6EU, 0xFAE7U, 0xC87CU, 0xD9F5U,
    0x3183U, 0x200AU, 0x1291U, 0x0318U, 0x77A7U, 0x662EU, 0x54B5U, 0x453CU,
    0xBDCBU, 0xAC42U, 0x9ED9U, 0x8F50U, 0xFBEFU, 0xEA66U, 0xD8FDU, 0xC974U,
    0x4204U, 0x538DU, 0x6116U, 0x709FU, 0x0420U, 0x15A9U, 0x2732U, 0x36BBU,
    0xCE4CU, 0xDFC5U, 0xED5EU, 0xFCD7U, 0x8868U, 0x99E1U, 0xAB7AU, 0xBAF3U,
    0x5285U, 0x430CU, 0x7197U, 0x601EU, 0x14A1U, 0x0528U, 0x37B3U, 0x263AU,
    0xDECDU, 0xCF44U, 0xFDDFU, 0xEC56U, 0x98E9U, 0x8960U, 0xBBFBU, 0xAA72U,
    0x6306U, 0x728FU, 0x4014U, 0x519DU, 0x2522U, 0x34ABU, 0x0630U, 0x17B9U,
    0xEF4EU, 0xFEC7U, 0xCC5CU, 0xDDD5U, 0xA96AU, 0xB8E3U, 0x8A78U, 0x9BF1U,
    0x7387U, 0x620EU, 0x5095U, 0x411CU, 0x35A3U, 0x242AU, 0x16B1U, 0x0738U,
    0xFFCFU, 0xEE46U, 0xDCDDU, 0xCD54U, 0xB9EBU, 0xA862U, 0x9AF9U, 0x8B70U,
    0x8408U, 0x9581U, 0xA71AU, 0xB693U, 0xC22CU, 0xD3A5U, 0xE13EU, 0xF0B7U,
    0x0840U, 0x19C9U, 0x2B52U, 0x3ADBU, 0x4E64U, 0x5FEDU, 0x6D76U, 0x7CFFU,
    0x9489U, 0x8500U, 0xB79BU, 0xA612U, 0xD2ADU, 0xC324U, 0xF1BFU, 0xE036U,
    0x18C1U, 0x0948U, 0x3BD3U, 0x2A5AU, 0x5EE5U, 0x4F6CU, 0x7DF7U, 0x6C7EU,
    0xA50AU, 0xB483U, 0x8618U, 0x9791U, 0xE32EU, 0xF2A7U, 0xC03CU, 0xD1B5U,
    0x2942U, 0x38CBU, 0x0A50U, 0x1BD9U, 0x6F66U, 0x7EEFU, 0x4C74U, 0x5DFDU,
    0xB58BU, 0xA402U, 0x9699U, 0x8710U, 0xF3AFU, 0xE226U, 0xD0BDU, 0xC134U,
    0x39C3U, 0x284AU, 0x1AD1U, 0x0B58U, 0x7FE7U, 0x6E6EU, 0x5CF5U, 0x4D7CU,
    0xC60CU, 0xD785U, 0xE51EU, 0xF497U, 0x8028U, 0x91A1U, 0xA33AU, 0xB2B3U,
    0x4A44U, 0x5BCDU, 0x6956U, 0x78DFU, 0x0C60U, 0x1DE9U, 0x2F72U, 0x3EFBU,
    0xD68DU, 0xC704U, 0xF59FU, 0xE416U, 0x90A9U, 0x8120U, 0xB3BBU, 0xA232U,
    0x5AC5U, 0x4B4CU, 0x79D7U, 0x685EU, 0x1CE1U, 0x0D68U, 0x3FF3U, 0x2E7AU,
    0xE70EU, 0xF687U, 0xC41CU, 0xD595U, 0xA12AU, 0xB0A3U, 0x8238U, 0x93B1U,
    0x6B46U, 0x7ACFU, 0x4854U, 0x59DDU, 0x2D62U, 0x3CEBU, 0x0E70U, 0x1FF9U,
    0xF78FU, 0xE606U, 0xD49DU, 0xC514U, 0xB1ABU, 0xA022U, 0x92B9U, 0x8330U,
    0x7BC7U, 0x6A4EU, 0x58D5U, 0x495CU, 0x3DE3U, 0x2C6AU, 0x1EF1U, 0x0F78U,
};

uint16_t uart_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t index = 0U; index < length; index++)
    {
        crc = (uint16_t)((crc >> 8) ^ crc16_table[(crc ^ data[index]) & 0xFFU]);
    }
    return crc;
}

void uart_commun_reset(void)
{
    receive_frame_length = 0U;
}

static bool uart_transmit(uint16_t length, uint32_t now_tick)
{
    if (uart_tx_start(&huart1, tx_buffer, length) != HAL_OK)
    {
        return false;
    }

    tx_start_tick = now_tick;
    last_send_tick = now_tick;
    has_sent_packet = true;
    return true;
}

static bool uart_send_state(uint32_t now_tick)
{
    taskENTER_CRITICAL();
    const uint32_t gimbal_tick = osKernelGetTickCount();
    const uint32_t feedback_tick = gimbal_data.tick;
    const bool pitch_status = gimbal_data.online && gimbal_data.pitch_status;
    taskEXIT_CRITICAL();
    float yaw_rad;
    float wz_rad_s;

    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }
    const bool world_fresh = world_heading_is_fresh(now_tick);
    const bool local_fresh = imu_is_fresh(now_tick);
    if (!world_fresh && !local_fresh)
    {
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
        /* 现有协议没有姿态有效位，世界航向与本地姿态均无效或过期时不发状态帧，裁判转发仍继续。 */
        return false;
    }
    yaw_rad = world_fresh ? world_heading_data.world_yaw_rad : imu_data.yaw_rad;
    wz_rad_s = local_fresh ? imu_data.yaw_rate : 0.0f;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }

    tx_buffer[0] = UART_FRAME_SOF;
    tx_buffer[1] = UART_STATE_PAYLOAD_SIZE;
    tx_buffer[2] = (uint8_t)UART_CMD_ID_STATE;
    tx_buffer[3] = (uint8_t)(UART_CMD_ID_STATE >> 8U);
    memcpy(&tx_buffer[4], &now_tick, sizeof(now_tick));
    memcpy(&tx_buffer[8], &yaw_rad, sizeof(yaw_rad));
    memcpy(&tx_buffer[12], &wz_rad_s, sizeof(wz_rad_s));
    tx_buffer[16] = (pitch_status && gimbal_tick - feedback_tick <= CAN_COMMUN_GIMBAL_TIMEOUT_MS) ? 1U : 0U;
    const uint16_t frame_crc = uart_crc16(tx_buffer, UART_STATE_FRAME_SIZE - UART_FRAME_CRC_SIZE);
    tx_buffer[UART_STATE_FRAME_SIZE - 2U] = (uint8_t)frame_crc;
    tx_buffer[UART_STATE_FRAME_SIZE - 1U] = (uint8_t)(frame_crc >> 8U);
    if (!uart_transmit(UART_STATE_FRAME_SIZE, now_tick))
    {
        return false;
    }
    state_send_tick = now_tick;
    has_sent_state = true;
    return true;
}

static bool uart_send_judge(uint32_t now_tick, uint8_t index)
{
    const uart_judge_packet_t *packet = &judge_packets[index];
    const uint16_t sent_bit = (uint16_t)(1U << index);
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }

    const uint32_t update_tick = judge_data.update_tick[packet->data_id];
    if ((judge_data.valid_mask & (1UL << packet->data_id)) == 0U
        || ((judge_sent_mask & sent_bit) != 0U && judge_sent_ticks[index] == update_tick))
    {
        if (previous_lock == 0)
        {
            (void)osKernelRestoreLock(previous_lock);
        }
        return false;
    }

    tx_buffer[0] = UART_FRAME_SOF;
    tx_buffer[1] = packet->length;
    tx_buffer[2] = (uint8_t)packet->command_id;
    tx_buffer[3] = (uint8_t)(packet->command_id >> 8U);
    memcpy(&tx_buffer[4], &now_tick, sizeof(now_tick));
    memcpy(&tx_buffer[8], (const uint8_t *)&judge_data + packet->offset, packet->length);
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }

    const uint16_t frame_length = (uint16_t)(UART_FRAME_OVERHEAD + packet->length);
    const uint16_t frame_crc = uart_crc16(tx_buffer, frame_length - UART_FRAME_CRC_SIZE);
    tx_buffer[frame_length - 2U] = (uint8_t)frame_crc;
    tx_buffer[frame_length - 1U] = (uint8_t)(frame_crc >> 8U);

    if (!uart_transmit(frame_length, now_tick))
    {
        return false;
    }
    judge_sent_ticks[index] = update_tick;
    judge_sent_mask |= sent_bit;
    return true;
}

void uart_send_update(uint32_t now_tick)
{
    if (has_sent_packet && now_tick - last_send_tick < UART_SEND_MIN_INTERVAL_MS)
    {
        return;
    }
    /* gState 在 DMA 错误后可提前 READY；组帧前必须确认 Stream 和 DMAT 都已释放。 */
    if (tx_abort_pending || huart1.gState != HAL_UART_STATE_READY
        || (huart1.hdmatx->Instance->CR & DMA_SxCR_EN) != 0U
        || (huart1.Instance->CR3 & USART_CR3_DMAT) != 0U)
    {
        if (now_tick - tx_start_tick >= 50U)
        {
            tx_abort_pending = HAL_UART_AbortTransmit(&huart1) != HAL_OK
                || (huart1.hdmatx->Instance->CR & DMA_SxCR_EN) != 0U;
        }
        return;
    }
    if (!has_sent_state || now_tick - state_send_tick >= UART_STATE_SEND_INTERVAL_MS)
    {
        if (uart_send_state(now_tick))
        {
            return;
        }
    }

    for (uint8_t checked = 0U; checked < UART_JUDGE_PACKET_COUNT; checked++)
    {
        if (huart1.gState != HAL_UART_STATE_READY
            || (huart1.hdmatx->Instance->CR & DMA_SxCR_EN) != 0U
            || (huart1.Instance->CR3 & USART_CR3_DMAT) != 0U)
        {
            return;
        }
        const uint8_t index = (uint8_t)((next_judge_packet + checked) % UART_JUDGE_PACKET_COUNT);
        if (uart_send_judge(now_tick, index))
        {
            next_judge_packet = (uint8_t)((index + 1U) % UART_JUDGE_PACKET_COUNT);
            return;
        }
    }
}

static uint8_t expected_frame_size(const uint8_t *header)
{
    if (header[0] != UART_FRAME_SOF)
    {
        return 0U;
    }

    const uint8_t payload_length = header[1];
    const uint16_t cmd_id = (uint16_t)header[2] | (uint16_t)((uint16_t)header[3] << 8U);
    if (cmd_id == UART_CMD_ID_CONTROL && payload_length == UART_CONTROL_PAYLOAD_SIZE)
    {
        return UART_CONTROL_FRAME_SIZE;
    }
    if (cmd_id == UART_CMD_ID_SENTRY && payload_length == UART_SENTRY_PAYLOAD_SIZE)
    {
        return UART_SENTRY_FRAME_SIZE;
    }
    if (cmd_id == UART_CMD_ID_RADAR && payload_length == UART_RADAR_PAYLOAD_SIZE)
    {
        return UART_RADAR_FRAME_SIZE;
    }
    return 0U;
}

static bool process_frame(uint32_t now_tick, bool *radar_received)
{
    const uint8_t frame_size = expected_frame_size(receive_frame);
    uint8_t consumed = 1U;

    /* CRC16 覆盖 SOF 到载荷末；失败时 consumed 保持 1，保留坏帧中可能包含的下一帧同步字。 */
    if (frame_size != 0U && receive_frame_length >= frame_size
        && uart_crc16(receive_frame, (uint16_t)(frame_size - UART_FRAME_CRC_SIZE))
               == (uint16_t)(receive_frame[frame_size - UART_FRAME_CRC_SIZE]
                             | ((uint16_t)receive_frame[frame_size - 1U] << 8U)))
    {
        const uint16_t cmd_id = (uint16_t)receive_frame[2] | (uint16_t)((uint16_t)receive_frame[3] << 8U);
        if (cmd_id == UART_CMD_ID_CONTROL)
        {
            /* 0x1002 整帧 33 B：载荷 23 B 紧凑排列，依次为 vx/vy/wz(8..19)、chassis_spin(20)、pitch_cmd(21)、
             * gimbal_model(22)、tar_angle(23..26)、pat_angle(27..30)，CRC16 位于 31..32。 */
            const bool valid = receive_frame[20] <= 1U
                && receive_frame[21] <= 3U
                && receive_frame[22] <= 2U;
            if (valid)
            {
                float vx;
                float vy;
                float wz;
                float tar_angle;
                float pat_angle;
                memcpy(&vx, &receive_frame[8], sizeof(vx));
                memcpy(&vy, &receive_frame[12], sizeof(vy));
                memcpy(&wz, &receive_frame[16], sizeof(wz));
                memcpy(&tar_angle, &receive_frame[23], sizeof(tar_angle));
                memcpy(&pat_angle, &receive_frame[27], sizeof(pat_angle));

                const int32_t previous_lock = osKernelLock();
                /* 任务上下文契约被破坏时不发布命令，但整帧仍按已消费处理，保持解析同步。 */
                if (previous_lock >= 0)
                {
                    received_command.vx = vx;
                    received_command.vy = vy;
                    received_command.wz = wz;
                    received_command.chassis_spin = receive_frame[20] != 0U;
                    command_pending = true;
                    if (previous_lock == 0)
                    {
                        (void)osKernelRestoreLock(previous_lock);
                    }
                }

                if (isfinite(tar_angle) && isfinite(pat_angle))
                {
                    const gimbal_active_t active = {
                        .pitch_cmd = receive_frame[21],
                        .gimabal_model = receive_frame[22],
                        .gimabal_tar_angle = tar_angle,
                        .gimabal_pat_angle = pat_angle,
                    };
                    can_update_gimbal(&active);
                }
                consumed = frame_size;
            }
        }
        else if (cmd_id == UART_CMD_ID_SENTRY)
        {
            sentry_cmd_t sentry_command;
            memcpy(&sentry_command, &receive_frame[8], sizeof(sentry_command));
            /* 云台 0x320 请求开启裁判系统时强制置开符位；链路超时后只用上位机原值。 */
            taskENTER_CRITICAL();
            const bool gimbal_enable = gimbal_data.online && gimbal_data.energy_mechanis_done
                && osKernelGetTickCount() - gimbal_data.tick <= CAN_COMMUN_GIMBAL_TIMEOUT_MS;
            taskEXIT_CRITICAL();
            if (gimbal_enable)
            {
                sentry_command.sentry_cmd |= UART_SENTRY_ACTIVATE_MASK;
            }
            judge_send_sentry(&sentry_command);
            consumed = frame_size;
        }
        else if (cmd_id == UART_CMD_ID_RADAR)
        {
            /* 0x1004 紧凑 17 B：0x5A | 7 | 0x1004(LE) | timestamp(4..7) | yaw_rad(8..11) | age_ms(12..13) | valid(14) | crc16(15..16)。
             * 帧头 timestamp 为上位机本地时间，不参与跨系统历元比较；按底盘本地接收时刻与 age_ms 折算采样时刻。 */
            if (receive_frame[14] <= 1U)
            {
                const bool raw_valid = receive_frame[14] != 0U;
                float yaw_rad;
                uint16_t age_ms;
                memcpy(&yaw_rad, &receive_frame[8], sizeof(yaw_rad));
                memcpy(&age_ms, &receive_frame[12], sizeof(age_ms));
                if (!raw_valid || isfinite(yaw_rad))
                {
                    const bool radar_valid = raw_valid && (age_ms != UART_RADAR_AGE_INVALID);
                    const uint32_t sample_tick = radar_valid
                        ? (now_tick - (uint32_t)age_ms - UART_RADAR_RX_DELAY_MS) : now_tick;
                    const int32_t previous_lock = osKernelLock();
                    if (previous_lock >= 0)
                    {
                        received_radar.timestamp = sample_tick;
                        received_radar.yaw_rad = radar_valid ? yaw_rad : 0.0f;
                        received_radar.valid = radar_valid;
                        if (++received_radar.seq == 0U)
                        {
                            received_radar.seq = 1U;
                        }
                        if (previous_lock == 0)
                        {
                            (void)osKernelRestoreLock(previous_lock);
                        }
                        *radar_received = true;
                    }
                    consumed = frame_size;
                }
            }
        }
    }

    receive_frame_length -= consumed;
    memmove(receive_frame, &receive_frame[consumed], receive_frame_length);
    /* 所有协议帧长均大于 1，整帧被消费即表示本帧通过 CRC 校验。 */
    return consumed != 1U;
}

bool uart_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks, bool *radar_received)
{
    static uint8_t received_data[UART_RX_BUFFER_SIZE];
    bool valid_frame_received = false;
    bool overrun;
    *radar_received = false;

    const uint16_t length = uart_rx_read(&host_uart_rx, received_data, &overrun);
    if (overrun)
    {
        receive_frame_length = 0U;
    }
    if (receive_frame_length != 0U && now_tick - last_receive_tick >= frame_timeout_ticks)
    {
        receive_frame_length = 0U;
    }

    for (uint16_t index = 0U; index < length; index++)
    {
        receive_frame[receive_frame_length++] = received_data[index];
        while (receive_frame_length >= 4U)
        {
            const uint8_t frame_size = expected_frame_size(receive_frame);
            if (frame_size != 0U && receive_frame_length < frame_size)
            {
                break;
            }
            if (process_frame(now_tick, radar_received))
            {
                valid_frame_received = true;
            }
        }
    }
    if (length != 0U)
    {
        last_receive_tick = now_tick;
    }
    return valid_frame_received;
}

bool uart_read_command(uart_receive_cmd_t *command)
{
    bool available = false;
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }
    if (command_pending)
    {
        *command = received_command;
        command_pending = false;
        available = true;
    }
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    return available;
}

bool uart_read_radar(uart_radar_obs_t *obs)
{
    const int32_t previous_lock = osKernelLock();
    if (previous_lock < 0)
    {
        return false;
    }
    *obs = received_radar;
    if (previous_lock == 0)
    {
        (void)osKernelRestoreLock(previous_lock);
    }
    return obs->seq != 0U;
}
