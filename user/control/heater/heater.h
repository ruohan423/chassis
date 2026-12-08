#ifndef SENTRY_CHASSIS_HEATER_H
#define SENTRY_CHASSIS_HEATER_H

#include <stdbool.h>

/* IMU 加热器闭环（TIM10_CH1）；温度超限或无效时关闭加热并锁存故障，由 heater_init 清除。 */
bool heater_init(void);
bool heater_update(float temperature_c, float sample_period_s);
void heater_stop(void);

#endif
