#ifndef SENTRY_CHASSIS_CHASSIS_POWER_H
#define SENTRY_CHASSIS_CHASSIS_POWER_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_port_config.h"
#include "chassis_port.h"

/* 底盘功率预算与硬件保护模块：仅由 Chassis_Task 经 chassis.c 串行调用，不访问 HAL/CAN/RTOS。
 * 负责虚拟缓冲能量积分、超电 boost 功率放开、电容离线电机功率模型估算，以及不限功率模式的温升/电流等比例限幅。 */

/* 初始化功率积分周期并复位虚拟缓冲能量；period_s 单位 s，与底盘控制周期一致。 */
void chassis_power_init(float period_s);
/* 停止态复位：虚拟缓冲能量恢复上限，期望功率清零。 */
void chassis_power_reset(void);
/* 计算本周期可用底盘功率 W；wheel_speed（rad/s）和 torque_current（原始电流）仅在调用期间只读借用。
 * power_unlimited 为真时返回供电功率上限，同时仍保持虚拟缓冲能量连续积分。 */
float chassis_power_update_limit(bool power_unlimited, bool boost, const chassis_feedback_t *feedback,
                                 const float wheel_speed[CHASSIS_MOTOR_COUNT],
                                 const int16_t torque_current[CHASSIS_MOTOR_COUNT]);
/* 不限功率模式的电机温升与电调电流保护：按最热电机温度压低单轮上限，超限时四轮同比例缩小保持合力方向。 */
void chassis_power_apply_protection(float wheel_output[CHASSIS_MOTOR_COUNT],
                                    const uint8_t temperature_c[CHASSIS_MOTOR_COUNT]);

#endif
