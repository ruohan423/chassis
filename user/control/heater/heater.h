#ifndef SENTRY_CHASSIS_HEATER_H
#define SENTRY_CHASSIS_HEATER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    HEATER_FAULT_NONE = 0,
    HEATER_FAULT_INIT,          /* PWM 启动失败，heater_init 可重试清除 */
    HEATER_FAULT_OVERTEMP,      /* 超温，本次上电周期内粘滞，heater_init 不清除 */
    HEATER_FAULT_SENSOR_STREAK  /* 连续无效温度/读温失败达到门限 */
} heater_fault_t;

typedef struct
{
    heater_fault_t fault;
    uint8_t invalid_streak;     /* 当前连续无效控制周期数 */
    bool has_valid_temp;        /* 自 heater_init 起是否收到过有效温度 */
    bool temp_in_tol;           /* 最近一次有效温度满足 |T - TEMP_TARGET_C| <= TEMP_TOL_C */
    float last_valid_temp_c;
    float last_output;          /* 最近一次输出 [0, HEATER_OUT_MAX]，故障/瞬态无效时为 0 */
} heater_status_t;

/* 使能 TIM10_CH1 PWM 并清除非超温故障；已锁存超温时保持 PWM 为 0 并返回 false。 */
bool heater_init(void);
/* 每个温控周期至多调用一次（与 heater_report_read_error 二选一）。
 * 返回 true：未锁存（含瞬态无效当拍停加热）；false：已锁存故障。 */
bool heater_update(float temperature_c, float sample_period_s);
/* 本温控周期 bmi088_read_temp() 失败时调用：当拍关断 PWM 并累计 1 次。返回值同 heater_update。 */
bool heater_report_read_error(void);
void heater_stop(void);
/* 只读快照，供调试观测（EmberProbe/RTT）。 */
void heater_get_status(heater_status_t *out);
/* 安全调整恒温目标（0 °C = 主动关加热自然降温，[15, TEMP_LIMIT_C-5] °C = 受控目标，
 * 负值/NaN = 恢复 TEMP_TARGET_C）；仅更新目标参数，由温控任务在下拍生效，60 °C 硬超温保护始终有效。 */
void heater_set_target_temp(float target_c);

#endif
