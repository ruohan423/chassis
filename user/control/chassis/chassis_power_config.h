#ifndef SENTRY_CHASSIS_CHASSIS_POWER_CONFIG_H
#define SENTRY_CHASSIS_CHASSIS_POWER_CONFIG_H

/* 底盘功率模型、虚拟缓冲预算、超级电容放电与不限功率硬件保护配置。
 * 功率模型辨识、超电联调或赛规上限调整时仅需修改本文件。 */

/* 功率模型 P = k1·Στ² + Σ(τ·ω) + k2·Σω² + 空载功率，τ 为轮侧力矩 Nm，ω 为轮侧角速度 rad/s。
 * k1、k2 为 RMCS 辨识值，对应其电机与减速比；更换电机或减速比后必须重新辨识。 */
#define CHASSIS_POWER_K1                  2.958580f     /* 力矩平方损耗系数，单位 W/Nm²，须为正；待本车辨识 */
#define CHASSIS_POWER_K2                  3.082190e-3f  /* 角速度平方损耗系数，单位 W/(rad/s)²；待本车辨识 */
#define CHASSIS_POWER_NO_LOAD_W           2.7f          /* 整车空载功率，单位 W；模型中计入可用功率，待本车辨识 */

/* 功率预算：虚拟缓冲能量按 (期望上限 - 实测/估算功率) 积分，并受裁判缓冲能量限制。
 * 实测功率来自超级电容；电容离线时由 C620 实际转矩电流和轮速按功率模型估算，再乘保守裕量。 */
#define CHASSIS_POWER_BUFFER_LIMIT_J      30.0f   /* 虚拟缓冲能量上限，单位 J，须大于 0 */
#define CHASSIS_POWER_EXCESS_W            15.0f   /* 缓冲满时允许超出功率上限的功率，单位 W；裁判在线和离线都使用 */
#define CHASSIS_POWER_BOOST_EXCESS_W      50.0f   /* boost 允许超出基础上限的功率，单位 W；沿用旧工程 +50 W，电容在线且无错误时生效 */
#define CHASSIS_POWER_OFFLINE_LIMIT_W     85.0f   /* 裁判离线时的基础上限，单位 W；沿用原工程哨兵 100 W × 0.85，须按规则核对 */
#define CHASSIS_POWER_ESTIMATE_MARGIN     1.1f    /* 电容离线时电机反馈估算功率的保守裕量，无单位；待与电容实测对比后调整 */

/* 超级电容放电阈值：电量在起始与全开阈值之间线性放开 boost 功率，裁判离线不影响 boost。 */
#define CHASSIS_SUPERCAP_BOOST_START_ENERGY 9U    /* boost 额外功率关闭电量阈值，原始 0～255，待按电容板手册核对 */
#define CHASSIS_SUPERCAP_BOOST_FULL_ENERGY  255U  /* boost 额外功率全开电量阈值，原始 0～255，须大于起始阈值，待核对 */

/* 不限功率模式（遥控器 s2=1）的硬件保护：不看裁判功率上限和缓冲能量，只保护电源、电调和电机。 */
#define CHASSIS_SUPPLY_POWER_LIMIT_W      480.0f  /* 供电功率上限，单位 W，暂按 24 V × 20 A，待按电池与电源管理持续输出能力核对 */
#define CHASSIS_MOTOR_TEMP_DERATE_START_C 80.0f   /* 最热电机反馈温度高于该值后线性压低单轮电流上限，单位 ℃；待按 M3508 手册核对 */
#define CHASSIS_MOTOR_TEMP_CUTOFF_C       100.0f  /* 最热电机反馈温度达到该值时单轮电流上限降为零，单位 ℃，须大于起始值；待核对 */

#endif
