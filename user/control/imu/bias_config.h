#ifndef VQF_BIAS_CFG_H
#define VQF_BIAS_CFG_H

#ifndef CAL_AXES
#define CAL_AXES 3U
#endif

/* 使用静止校准结果替换这些值，单位为 rad/s。 */
#define GYR_BIAS_X     0.00155f   /* 不执行启动校准时使用的陀螺仪 X 轴零偏，单位 rad/s */
#define GYR_BIAS_Y     -0.0044f  /* 不执行启动校准时使用的陀螺仪 Y 轴零偏，单位 rad/s*/
#define GYR_BIAS_Z     -0.00075f  /* 不执行启动校准时使用的陀螺仪 Z 轴零偏，单位 rad/s*/
#define GYR_BIAS_PRIOR_SIGMA 0.0026f  /* 离线固定零偏传给 VQF 的先验标准差，单位 rad/s（≈0.15 °/s） */
#define GYRO_SIGMA_MIN       0.0010f  /* 传给 VQF 的零偏标准差下限，亦为启动校准结果的标准差，单位 rad/s（≈0.057 °/s），须 > 0 */

/* 启动静止校准与温漂标定等离线开关已统一收口至 user/calib/calib_config.h，
 * 静止校准默认阈值与预热判定配置见 user/calib/imu_calib/imu_calib_config.h。 */

/* VQF 采样周期，单位为秒。 */
#define VQF_GYR_DT 0.001f   /* 姿态滤波器的陀螺采样周期，单位 s，当前值对应 1000 Hz。 */
#define VQF_ACC_DT 0.0025f  /* 姿态滤波器的加速度采样周期，单位 s，当前值对应 400 Hz。 */

/* IMU 加热器配置。 */
#define TEMP_TARGET_C               40.0f    /* 加热目标及预热稳定判断的目标温度，单位 °C */
#define TEMP_LIMIT_C                60.0f    /* 加热安全温度上限，单位 °C*/
#define HEATER_CONTROL_PERIOD_S     0.25f    /* 温控闭环的最小更新间隔，单位 s */
#define HEATER_INVALID_FAULT_LIMIT  12U      /* 连续无效温控周期锁存门限，按 0.25 s 周期约 3.0 s（≥ 2 × 1.28 s 温度刷新周期） */
#define TEMP_TOL_C                  0.5f     /* 恒温达标及预热稳定判断的温度允许偏差，单位 °C */
#define HEATER_INTEGRAL_LIMIT_RATIO 0.5f     /* 温控积分项限幅占输出上限的非负比例，无量纲 */
#define HEATER_OUT_MAX              1000.0f  /* 温控器输出的正幅值上限，单位为归一化控制量 */
#define HEATER_KP                   330.0f   /* 温差比例增益，单位为控制量/°C，沿用 vqf 试验值，待本机标定 */
#define HEATER_KI                   24.0f    /* 温差积分增益，单位为控制量/(°C·s)，沿用 vqf 试验值，待本机标定 */
#define HEATER_KD                   0.0f     /* 温差微分增益，单位为控制量·s/°C*/

#endif
