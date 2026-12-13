#ifndef SENTRY_CHASSIS_SUPERCAPACITOR_H
#define SENTRY_CHASSIS_SUPERCAPACITOR_H

#include <stdbool.h>
#include <stdint.h>

#define SUPER_CAPACITOR_STATUS_LENGTH  8U
#define SUPER_CAPACITOR_COMMAND_LENGTH 8U
#define SUPER_CAPACITOR_RX_ID          0x52U
#define SUPER_CAPACITOR_TX_ID          0x61U

#define SUPERCAP_ENABLE_DCDC   0x01U /* bit0：允许启动 DCDC */
#define SUPERCAP_RESTART       0x02U /* bit1：请求系统重启 */
#define SUPERCAP_CLEAR_ERROR   0x20U /* bit5：手动清除可清除错误 */
#define SUPERCAP_CHARGE_LIMIT  0x40U /* bit6：启用主动充电限制 */
#define SUPERCAP_NEW_FEEDBACK  0x80U /* bit7：请求 0x052 新版反馈 */

typedef struct
{
    bool online;                 /* 状态帧未超时 */
    bool error;                  /* 沿用状态码非零即错误，位定义待板端确认 */
    uint8_t status_code;          /* 板端原始状态码 */
    float chassis_power_w;       /* 实测底盘功率，W */
    float referee_power_w;       /* 实测裁判侧功率，W */
    uint16_t chassis_limit_w;     /* 板端最大可用底盘功率，W */
    uint8_t cap_energy;           /* 电容电量，0～255 */
} supercap_data_t;

/* 仅 CAN 接收 ISR 调用，data 指向已校验长度的 8 字节帧。 */
void supercap_update_status(const uint8_t *data);
/* 任务侧取得数据与在线状态的一致快照。 */
void supercap_get_data(supercap_data_t *data);
/* data 至少 8 字节；flags 使用 SUPERCAP_* 位，charge_ratio 为 0～255。 */
void supercap_build_cmd(uint8_t *data, uint16_t power_limit_w, uint16_t buffer_energy_j, uint8_t flags, uint8_t charge_ratio);
void supercap_build_enable(uint8_t *data);

#endif
