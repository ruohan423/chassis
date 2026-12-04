#ifndef SENTRY_CHASSIS_UART_COMMUN_H
#define SENTRY_CHASSIS_UART_COMMUN_H

#include <stdbool.h>
#include <stdint.h>

#include "judge.h"
#include "user_uart.h"

/* 正式上位机协议、时序和所有权见 UART_COMMUN_USAGE.md。 */

#define UART_SEND_MIN_INTERVAL_MS 2U
#define UART_STATE_SEND_INTERVAL_MS 10U
#define UART_CHASSIS_BEHAVIOR_MAX 8U

#define UART_HEADING_STATE_INVALID   0U  /* 底盘 IMU 无效 */
#define UART_HEADING_STATE_LOCAL_IMU 1U  /* 底盘本地 IMU 系（非自动导航或未对齐） */
#define UART_HEADING_STATE_W_IMU     2U  /* 已对齐 W 系（IMU-only 维持） */
#define UART_HEADING_STATE_W_RADAR   3U  /* 已对齐 W 系（雷达持续校正） */

/* UART1 上位机控制帧，44 字节，小端；字段单位与底盘控制接口一致。 */
typedef struct
{
    uint32_t frame_header;
    uint32_t frame_timestamp;
    struct
    {
        float x;
        float y;
        float w;
        float target_yaw;
        uint8_t chassis_behavior;
        bool pitch_cmd;
        uint8_t gimabal_model;
        float gimabal_tar_angle;
        float gimabal_pat_angle;
        bool activate_energy;
    } data;
    uint8_t eof;
} uart_receive_cmd_t;

/* UART1 哨兵指令帧，16 字节，载荷遵循裁判协议 0x0120。 */
typedef struct
{
    uint32_t frame_header;
    uint32_t frame_timestamp;
    sentry_cmd_t data;
    uint8_t eof;
} uart_receive_sentry_t;

/* UART1 底盘状态帧，24 字节；yaw 单位 rad，wz 单位 rad/s，偏移 18 为 heading_state。 */
typedef struct
{
    uint32_t frame_header;
    uint32_t frame_timestamp;
    struct
    {
        float chassis_yaw;
        float chassis_wz;
        bool pitch_status;
        bool energy_mechanis_done;
        uint8_t heading_state;
        uint8_t reserved;
    } data;
    uint8_t eof;
} uart_send_cmd_t;

/* UART1 0x1004 导航雷达观测单槽快照；由 UartCom_Task 唯一写入，INS_Task 与 CanCom_Task 按写序号各自消费。 */
typedef struct
{
    uint32_t timestamp;  /* 雷达测量时刻（映射到底盘 osKernelGetTickCount() 时基），单位 ms */
    float yaw_rad;       /* 雷达相对上电零参考航向 r，单位 rad */
    uint32_t seq;        /* 单调递增写序号，0 表示尚未收到过有效 0x1004 帧 */
    bool valid;          /* 0x1004 透传有效位 */
} uart_radar_obs_t;

extern uart_rx_t host_uart_rx;

/* 任意任务可调用；内部以调度锁保护 IMU 与航向状态快照。 */
void uart_commun_update_imu(float yaw_rad, float yaw_rate_rad_s, uint8_t heading_state);
/* 仅 UartCom_Task 调用；清空拼帧和待处理命令。 */
void uart_commun_reset(void);
/* 仅 UartCom_Task 调用；解析接收数据并发布最新控制命令/雷达观测，返回是否解析出有效帧；
 * radar_received 在本次解析出合法 0x1004 时置 true。 */
bool uart_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks, bool *radar_received);
/* 任意任务可调用；command 为调用方输出对象，仅在调用期间写入且不保存指针。 */
bool uart_read_command(uart_receive_cmd_t *command);
/* 任意任务可调用；obs 为调用方输出对象，内部以调度锁复制单槽快照；尚未收到 0x1004 时返回 false。 */
bool uart_read_radar_obs(uart_radar_obs_t *obs);
/* 仅 UartCom_Task 调用；内部 tx_buffer、发送统计和裁判转发去重状态不可重入。 */
void uart_send_update(uint32_t now_tick);

#endif
