
#ifndef SENTRY_CHASSIS_RAMP_H
#define SENTRY_CHASSIS_RAMP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t start_tick;
    uint32_t duration_ticks;
    bool started;
} ramp_t;

/* 首次调用起由 0 匀速升至 1，单位与 now_tick 一致。 */
float ramp_slope(ramp_t *ramp, uint32_t now_tick);
void ramp_reset(ramp_t *ramp);

int16_t ramp_step(int16_t target, int16_t current, uint16_t step);
float ramp_step_float(float target, float current, float step);

/* 按最大变化率 rate_limit（单位/秒）逼近 target。 */
float ramp_limit(float target, float current, float rate_limit, float delta_s);

#endif
