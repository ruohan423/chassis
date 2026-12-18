#ifndef SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H
#define SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H

/* 自动导航世界航向维护（雷达上电零参考 W 系）：仅在 CHASSIS_AUTO 且导航控制在线时激活，
 * 其余模式均沿用底盘本地 IMU 系 ψ_IB；退出自动导航时清缓存与对齐标志，不跨模式残留。
 * 世界系完全脱离底盘本地 IMU 融合，仅由“雷达 0x1004 + 云台相对角 0x320（有界 0~4 ms 线性外推）”
 * 直接合成 ψ_WB = wrap(r_latest - θ_BG_now - δ)，避免低质量/受撞击底盘 IMU 拖偏导航航向。 */

/* 雷达相对云台正前方固定安装偏角 δ：正装（+x 与云台正前方平行）或上位机已做外参旋转时保持 0.0f，
 * 机械斜装/反装且上位机发原始雷达系航向时，按机械角度或直行测试结果填入偏角。 */
#define WORLD_HEADING_RADAR_OFFSET_RAD          0.0f    /* δ，单位 rad，俯视逆时针为正，默认 0 */

/* 时效门限：时间戳均使用 osKernelGetTickCount()，单位 ms。 */
#define IMU_SAMPLE_TIMEOUT_MS                   100U    /* 本地 IMU 样本新鲜度上限，单位 ms，供遥控与 0x312 角速度门控，待上板验证 */
#define WORLD_HEADING_RADAR_TIMEOUT_MS          100U    /* 世界航向雷达新鲜度与整体样本过期上限，单位 ms（100 Hz 雷达约 10 帧） */
#define WORLD_HEADING_MAX_AGE_MS                100U    /* 允许采信的最大雷达观测年龄，单位 ms，拒绝过期雷达帧 */

/* 云台 0x320 相对角有界外推门限（250 Hz / 4 ms 周期，消除帧间阶梯误差，不额外引入低通滞后）。 */
#define WORLD_HEADING_GIMBAL_EXTRAP_MAX_MS      4U      /* 相对最新有效 0x320 帧的最大前向外推时长，单位 ms */
#define WORLD_HEADING_GIMBAL_EXTRAP_MIN_SPAN_MS 2U      /* 启用差分速率的最小相邻帧间隔，单位 ms，防 CAN 粘包/1 ms 抖动放大噪声 */
#define WORLD_HEADING_GIMBAL_EXTRAP_MAX_SPAN_MS 10U     /* 启用差分速率的最大相邻帧间隔，单位 ms，防跨丢包段盲推 */

/* 传感器跳变检测门限：仅拦截 VQF 复位/翻转或 CAN 编码器坏帧等非物理跳变，不误伤大加速度与碰撞冲击。 */
#define WORLD_HEADING_MAX_IMU_RATE_RAD_S        40.0f  /* 底盘 IMU 异常跳变角速度上限，单位 rad/s，覆盖碰撞瞬态冲击 */
#define WORLD_HEADING_IMU_JUMP_MARGIN_RAD       0.25f  /* 底盘 IMU 1 kHz 相邻样本跳变余量，单位 rad（约 14°） */
#define WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S     40.0f  /* 云台相对角 0x320 跳变上限与外推速率钳位上限，单位 rad/s，覆盖快甩加反旋 */
#define WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD    0.35f  /* 云台相对角 0x320 相邻样本跳变余量，单位 rad（约 20°） */

#endif
