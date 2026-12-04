#ifndef SENTRY_CHASSIS_ANGLE_H
#define SENTRY_CHASSIS_ANGLE_H

#define ANGLE_PI     3.14159265358979323846f
#define ANGLE_TWO_PI 6.28318530717958647692f

/* 纯函数角度辅助：内部角度统一使用弧度，俯视逆时针为正。 */

/* 将角度归一化到 [-π, π)。 */
float angle_wrap(float rad);

/* 计算最短有向角差 wrap(target_rad - base_rad)，范围 [-π, π)。 */
float angle_diff(float target_rad, float base_rad);

/* 按最短角差插值 wrap(a_rad + lambda * angle_diff(b_rad, a_rad))，lambda 通常取 [0, 1]。 */
float angle_interp(float a_rad, float b_rad, float lambda);

#endif
