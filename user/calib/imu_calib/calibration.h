#ifndef VQF_CALIBRATION_H
#define VQF_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#ifndef CAL_AXES
#define CAL_AXES 3U
#endif

typedef struct {
    float bias[CAL_AXES];
    float sigma;
    float ref_temp_c;
} gyro_bias_t;

typedef struct {
    uint32_t samples;
    float duration_s;
    float max_gap_s;
    float max_gyr_norm;
    float max_gyr_sigma;
    float acc_norm_tol;   /* m/s² */
    float acc_sigma_max;  /* m/s² */
    float max_temp_drift;
} gyro_cal_cfg_t;

void gyro_cal_default(gyro_cal_cfg_t *config);

typedef enum {
    CAL_OK = 0,
    CAL_BUSY,
    CAL_GYR_MOTION,
    CAL_GYR_NOISE,
    CAL_ACC_MOTION,
    CAL_TEMP,
    CAL_GAP,
    CAL_INVALID
} cal_status_t;

typedef struct {
    gyro_cal_cfg_t config;

    uint32_t gyr_n;
    uint32_t acc_n;
    float gyr_mean[CAL_AXES];
    float gyr_m2[CAL_AXES];
    float acc_mean[CAL_AXES];
    float acc_m2[CAL_AXES];

    float temp_mean;
    float temp_min;
    float temp_max;
    uint32_t temp_count;

    uint32_t start_ms;
    uint32_t last_ms;
    bool has_time;
} gyro_cal_t;

void gyro_cal_init(gyro_cal_t *cal, const gyro_cal_cfg_t *config);
cal_status_t gyro_cal_push(gyro_cal_t *cal, uint32_t time_ms, const float *gyr,
                           const float *acc, bool acc_ready, float temp_c);
cal_status_t gyro_cal_finish(const gyro_cal_t *cal, gyro_bias_t *result);

#endif
