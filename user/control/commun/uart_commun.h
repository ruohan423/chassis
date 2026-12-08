#ifndef SENTRY_CHASSIS_UART_COMMUN_H
#define SENTRY_CHASSIS_UART_COMMUN_H

#include <stdbool.h>
#include <stdint.h>

#include "judge.h"
#include "user_uart.h"

/* USART1 上位机通信，协议与时序详见 COMMUN_PROTOCOL.md、UART_COMMUN_USAGE.md。 */

#define UART_FRAME_SOF               0x5AU
#define UART_FRAME_CRC_SIZE          2U
#define UART_FRAME_OVERHEAD          10U

#define UART_CMD_ID_STATE            0x1001U /* 底盘 → 上位机状态帧，载荷 9 B */
#define UART_CMD_ID_CONTROL          0x1002U /* 上位机 → 底盘控制帧，载荷 23 B */
#define UART_CMD_ID_SENTRY           0x1003U /* 上位机 → 底盘哨兵帧，载荷 4 B */
#define UART_CMD_ID_RADAR            0x1004U /* 上位机 → 底盘雷达帧，载荷 7 B */

#define UART_STATE_PAYLOAD_SIZE      9U
#define UART_CONTROL_PAYLOAD_SIZE    23U
#define UART_SENTRY_PAYLOAD_SIZE     4U
#define UART_RADAR_PAYLOAD_SIZE      7U

#define UART_RADAR_AGE_INVALID       0xFFFFU /* 0x1004 观测年龄无效标记 */
#define UART_RADAR_RX_DELAY_MS       1U      /* 0x1004 接收延迟补偿，ms */

#define UART_SEND_MIN_INTERVAL_MS    2U
#define UART_STATE_SEND_INTERVAL_MS  10U

typedef struct
{
    uint32_t frame_timestamp;
    struct
    {
        float vx;               /* 导航世界系 x 速度，m/s */
        float vy;               /* 导航世界系 y 速度，m/s */
        float wz;               /* 底盘自转角速度，rad/s */
        bool chassis_spin;      /* 0 直控 wz，1 快速小陀螺 */
        uint8_t pitch_cmd;      /* 小云台：0 升起，1 保持高位，2 降低，3 保持低位 */
        uint8_t gimbal_model;   /* 0 跟随底盘，1 固定目标角，2 目标角巡逻 */
        float gimbal_tar_angle; /* 云台目标角，rad */
        float gimbal_pat_angle; /* 云台巡逻范围，rad */
    } data;
} uart_receive_cmd_t;

typedef struct
{
    float chassis_yaw;
    float chassis_wz;
    bool pitch_status;
} uart_state_data_t;

typedef struct
{
    uint32_t timestamp; /* 本地折算采样时刻，ms */
    float yaw_rad;      /* 雷达相对上电零参考航向，rad */
    uint32_t seq;       /* 单调递增写序号，0 表示未收到 */
    bool valid;         /* 有效标志 */
} uart_radar_obs_t;

extern uart_rx_t host_uart_rx;

uint16_t uart_crc16(const uint8_t *data, uint16_t length);
void uart_update_imu(float yaw_rad, float yaw_rate);
void uart_commun_reset(void);
bool uart_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks, bool *radar_received);
bool uart_read_command(uart_receive_cmd_t *command);
bool uart_read_radar(uart_radar_obs_t *obs);
void uart_send_update(uint32_t now_tick);

#endif
