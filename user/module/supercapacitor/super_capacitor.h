#ifndef SENTRY_CHASSIS_SUPERCAPACITOR_H
#define SENTRY_CHASSIS_SUPERCAPACITOR_H

#include <stdbool.h>
#include <stdint.h>

#define SUPER_CAPACITOR_STATUS_LENGTH  8U
#define SUPER_CAPACITOR_COMMAND_LENGTH 8U
#define SUPER_CAPACITOR_RX_ID          0x51U
#define SUPER_CAPACITOR_TX_ID          0x61U

/* 协议与策略详见 supercap_power.md。 */
typedef struct
{
    bool online;           /* 状态帧未超时 */
    bool error;            /* 错误码非零 */
    float chassis_power_w; /* 实测底盘功率，W */
    uint8_t cap_energy;    /* 电容电量，0～255 */
} supercap_data_t;

void supercap_update_status(const uint8_t *data);
void supercap_get_data(supercap_data_t *data);
void supercap_build_cmd(uint8_t *data, uint16_t power_limit_w, uint16_t buffer_energy_j, bool enable_dcdc);
void supercap_build_enable(uint8_t *data);

#endif //SENTRY_CHASSIS_SUPERCAPACITOR_H
