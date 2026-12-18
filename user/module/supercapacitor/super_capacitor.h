#ifndef SENTRY_CHASSIS_SUPERCAPACITOR_H
#define SENTRY_CHASSIS_SUPERCAPACITOR_H

#include <stdbool.h>
#include <stdint.h>

#define SUPER_CAPACITOR_STATUS_LENGTH  8U
#define SUPER_CAPACITOR_COMMAND_LENGTH 8U
#define SUPERCAP_LEGACY_ID             0x51U /* 旧版反馈 ID，仅识别板端在线并触发新版协商 */
#define SUPER_CAPACITOR_RX_ID          0x52U
#define SUPER_CAPACITOR_TX_ID          0x61U

#define SUPERCAP_ENABLE_DCDC   0x01U /* bit0：允许启动 DCDC */
#define SUPERCAP_RESTART       0x02U /* bit1：请求系统重启 */
#define SUPERCAP_CLEAR_ERROR   0x20U /* bit5：手动清除可清除错误 */
#define SUPERCAP_CHARGE_LIMIT  0x40U /* bit6：启用主动充电限制 */
#define SUPERCAP_NEW_FEEDBACK  0x80U /* bit7：请求 0x052 新版反馈 */

#define SUPERCAP_ERROR_MASK    0x03U /* statusCode bit1..0：板端错误等级，0 表示无错误 */
#define SUPERCAP_OUTPUT_AB     0x80U /* statusCode bit7：板端 AB 输出已开启 */

typedef struct
{
    bool online;                 /* 0x052 新版状态帧未超时 */
    bool error;                  /* 板端错误等级非零（status_code bit1..0 != 0） */
    bool output_on;              /* 板端 AB 输出已开启（status_code bit7 != 0） */
    uint8_t status_code;         /* 板端原始状态码 */
    float chassis_power_w;       /* 实测底盘功率，W */
    float referee_power_w;       /* 实测裁判侧功率，W */
    uint16_t chassis_limit_w;    /* 板端最大可用底盘功率，W */
    uint8_t cap_energy;          /* 电容电量，额定满电 250（Vcap^2/Vmax^2 × 250） */
    bool legacy_seen;            /* 未收到有效 0x052 且近期收到 0x051，需发新版反馈请求 */
    uint32_t rx_tick;            /* 最近一帧合法 0x052 本地接收 tick，ms */
    uint32_t rx_seq;             /* 合法 0x052 累计接收帧号（单调递增，0 表示未收到） */
} supercap_data_t;

/* 仅 CAN 接收 ISR 调用，data 指向已校验长度的 8 字节帧。 */
void supercap_update_status(const uint8_t *data);
/* 仅 CAN 接收 ISR 调用，记录合法 0x051 到达时间以触发新版反馈协商，不更新测量数据。 */
void supercap_mark_legacy(void);
/* 任务侧取得数据与在线状态的一致快照。 */
void supercap_get_data(supercap_data_t *data);
/* data 至少 8 字节；flags 使用 SUPERCAP_* 位，charge_ratio 为 0～255。 */
void supercap_build_cmd(uint8_t *data, uint16_t power_limit_w, uint16_t buffer_energy_j, uint8_t flags, uint8_t charge_ratio);
void supercap_build_enable(uint8_t *data);

#endif
