#ifndef SENTRY_CHASSIS_CHASSIS_POWER_H
#define SENTRY_CHASSIS_CHASSIS_POWER_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_port_config.h"
#include "chassis_port.h"

/* 功率预算与硬件保护，策略详见 supercap_power.md。 */
void chassis_power_init(float period_s);
void chassis_power_reset(void);
float chassis_power_limit(bool power_unlimited, bool boost, const chassis_feedback_t *feedback,
                          const float wheel_speed[CHASSIS_MOTOR_COUNT],
                          const int16_t torque_current[CHASSIS_MOTOR_COUNT]);
void chassis_power_protect(float wheel_output[CHASSIS_MOTOR_COUNT],
                           const uint8_t temperature_c[CHASSIS_MOTOR_COUNT]);

#endif
