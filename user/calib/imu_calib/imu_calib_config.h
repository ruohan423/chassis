#ifndef SENTRY_CHASSIS_IMU_CALIB_CONFIG_H
#define SENTRY_CHASSIS_IMU_CALIB_CONFIG_H

/* ============================================================================
 * IMU 离线静止校准默认阈值与预热判定配置
 *
 * - 离线校准总控开关见 user/calib/calib_config.h；
 * - 正式运行期 IMU 固定零偏、VQF 采样周期与加热器闭环参数见 user/control/imu/bias_config.h。
 * ============================================================================ */

/* 预热稳定确认配置（calibration_session.c 使用）。 */
#define TEMP_OBS_PERIOD_S   1.28f     /* 预热阶段温度观测反馈的最小间隔，单位 s（匹配 BMI088 1.28 s 温度刷新周期） */
#define TEMP_STABLE_N       5U        /* 预热每阶段需要的连续合格温度观测次数 */

/* 静止校准默认配置，加速度限制使用国际单位制（calibration.c / calibration_session.c / imu_thermal_id.c 使用）。 */
#define CAL_DURATION_S      10.0f     /* 静止校准采集窗口的最短时长，单位 s */
#define CAL_RATE_HZ         1000.0f   /* 校准器期望的有效陀螺采样率，单位 Hz */
#define CAL_SAMPLES         10000U    /* 完成静止统计所需的陀螺样本数 */
#define CAL_WARMUP_S        180.0f    /* 预热和温度稳定确认阶段的最长允许时间，单位 s */
#define CAL_GAP_S           0.02f     /* 校准会话相邻推送的最大允许间隔，单位 s */
#define CAL_TEMP_DRIFT_C    0.5f      /* 静止采样窗口内温度最高值与最低值的最大允许差，单位 °C */
#define CAL_ACC_TOL_MS2     0.5f      /* 单个有效加速度样本模长偏离重力参考的最大容差，单位 m/s² */
#define CAL_ACC_SIGMA_MS2   0.15f     /* 采集结束后三轴加速度样本标准差中最大值的上限，单位 m/s² */
#define CAL_GYR_MAX_RS      0.05f     /* 三轴角速度向量模长的上限，单位 rad/s */
#define CAL_GYR_SIGMA_MAX   0.0175f   /* 静止校准单样本三轴最大标准差验收上限，单位 rad/s（≈1.0 °/s），剔除振动污染 */
#define GRAVITY_MS2         9.80665f  /* 静止加速度模长的重力参考值，单位 m/s² */

#endif
