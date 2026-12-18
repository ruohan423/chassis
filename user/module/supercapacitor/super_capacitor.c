#include "super_capacitor.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

/* 电容协议帧率未知，超时暂与遥控链路一致；上报周期由实车确认后核对。 */
#define SUPER_CAPACITOR_LINK_TIMEOUT_MS 100U

static supercap_data_t capacitor_data;
static uint32_t last_rx_tick;
static uint32_t legacy_rx_tick;
static bool has_rx;
static bool has_legacy_rx;

void supercap_update_status(const uint8_t *data)
{
    const uint32_t tick = osKernelGetTickCount();
    const UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
    capacitor_data.chassis_power_w = (float)((uint16_t)data[1] | ((uint16_t)data[2] << 8U)) / 64.0f - 256.0f;
    capacitor_data.referee_power_w = (float)((uint16_t)data[3] | ((uint16_t)data[4] << 8U)) / 64.0f - 256.0f;
    capacitor_data.chassis_limit_w = (uint16_t)data[5] | ((uint16_t)data[6] << 8U);
    capacitor_data.cap_energy = data[7];
    capacitor_data.status_code = data[0];
    capacitor_data.error = (data[0] & SUPERCAP_ERROR_MASK) != 0U;
    capacitor_data.output_on = (data[0] & SUPERCAP_OUTPUT_AB) != 0U;
    capacitor_data.rx_seq++;
    last_rx_tick = tick;
    has_rx = true;
    has_legacy_rx = false;
    taskEXIT_CRITICAL_FROM_ISR(saved_mask);
}

void supercap_mark_legacy(void)
{
    const uint32_t tick = osKernelGetTickCount();
    const UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
    legacy_rx_tick = tick;
    has_legacy_rx = true;
    taskEXIT_CRITICAL_FROM_ISR(saved_mask);
}

void supercap_get_data(supercap_data_t *data)
{
    taskENTER_CRITICAL();
    const uint32_t now_tick = osKernelGetTickCount();
    *data = capacitor_data;
    data->rx_tick = last_rx_tick;
    data->online = has_rx && now_tick - last_rx_tick <= SUPER_CAPACITOR_LINK_TIMEOUT_MS;
    data->legacy_seen = !data->online && has_legacy_rx
        && now_tick - legacy_rx_tick <= SUPER_CAPACITOR_LINK_TIMEOUT_MS;
    taskEXIT_CRITICAL();
}

void supercap_build_cmd(uint8_t *data, uint16_t power_limit_w, uint16_t buffer_energy_j, uint8_t flags, uint8_t charge_ratio)
{
    data[0] = flags & (SUPERCAP_ENABLE_DCDC | SUPERCAP_RESTART | SUPERCAP_CLEAR_ERROR | SUPERCAP_CHARGE_LIMIT | SUPERCAP_NEW_FEEDBACK);
    data[1] = (uint8_t)(power_limit_w & 0xFFU);
    data[2] = (uint8_t)(power_limit_w >> 8U);
    data[3] = (uint8_t)(buffer_energy_j & 0xFFU);
    data[4] = (uint8_t)(buffer_energy_j >> 8U);
    data[5] = charge_ratio;
    data[6] = 0U;
    data[7] = 0U;
}

void supercap_build_enable(uint8_t *data)
{
    /* 保留既有单次使能加重启帧及其余零字段，只增加新版反馈请求。 */
    data[0] = SUPERCAP_ENABLE_DCDC | SUPERCAP_RESTART | SUPERCAP_NEW_FEEDBACK;
    data[1] = 0U;
    data[2] = 0U;
    data[3] = 0U;
    data[4] = 0U;
    data[5] = 0U;
    data[6] = 0U;
    data[7] = 0U;
}
