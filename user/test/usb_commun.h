#ifndef SENTRY_CHASSIS_USB_COMMUN_H
#define SENTRY_CHASSIS_USB_COMMUN_H

#include <stdbool.h>
#include <stdint.h>

#include "judge.h"

#define USB_SEND_MIN_INTERVAL_MS   2U  /* 发送最小间隔，ms */
#define USB_STATE_SEND_INTERVAL_MS 10U /* 状态帧间隔，ms */
#define USB_CHASSIS_BEHAVIOR_MAX   8U  /* 控制帧行为编号上限 */

extern volatile float usb_chassis_yaw;
extern volatile float usb_chassis_wz;
extern volatile bool usb_imu_valid;
void usb_update_imu(float yaw_rad, float yaw_rate);
void usb_send_update(uint32_t now_tick);

typedef struct
{
    uint32_t frame_header;      /* 0x1002 */
    uint32_t frame_timestamp;
    struct
    {
        float x;                  /* x 轴速度，m/s */
        float y;                  /* y 轴速度，m/s */
        float w;                  /* 底盘角速度，rad/s */
        float target_yaw;         /* 目标航向，rad */
        uint8_t chassis_behavior; /* 行为编号 0～8（5、6 停用） */
        bool pitch_cmd;           /* 0 升起，1 降低 */
        uint8_t gimabal_model;    /* 0 跟随，1 定角，2 巡逻 */
        float gimabal_tar_angle;  /* 云台目标角，rad */
        float gimabal_pat_angle;  /* 云台巡逻范围，rad */
        bool activate_energy;     /* 能量机关使能 */
    } data;
    uint8_t eof; /* 0xA5 */
} receive_cmd_t;

typedef struct
{
    uint32_t frame_header; /* 0x1003 */
    uint32_t frame_timestamp;
    sentry_cmd_t data;
    uint8_t eof; /* 0xA5 */
} receive_sentry_t;

typedef struct
{
    uint32_t frame_header; /* 0x1001 */
    uint32_t frame_timestamp;
    struct
    {
        float chassis_yaw;         /* 底盘航向，rad */
        float chassis_wz;          /* 底盘角速度，rad/s */
        bool pitch_status;         /* 0 升起，1 降低 */
        bool energy_mechanis_done; /* 是否开启裁判系统 */
    } data;
    uint8_t eof; /* 0xA5 */
} send_cmd_t;

void usb_receive_reset(void);
void usb_rx_isr(uint8_t *buffer, uint32_t length);
void usb_receive_process(uint32_t now_tick, uint32_t frame_timeout_ticks);
bool usb_read_command(receive_cmd_t *command);

#endif
