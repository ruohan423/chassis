#ifndef SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H
#define SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H

/* 自动导航世界航向维护（雷达上电零参考 W 系）：仅在 CHASSIS_AUTO 且导航控制在线时激活，
 * 其余模式均沿用底盘本地 IMU 系 ψ_IB；退出自动导航时清偏置与对齐标志，不跨模式残留。
 * δ 未完成实车标定前须保持 WORLD_HEADING_RADAR_CALIBRATED 为 0，禁止进入世界系对齐。 */

/* 标定参数：雷达相对云台正前方安装偏角 δ。 */
#define WORLD_HEADING_RADAR_CALIBRATED          0U     /* 雷达安装偏角 δ 已标定开关，0 未标定（禁止对齐）、1 已标定启用，待实车标定后置 1 */
#define WORLD_HEADING_RADAR_OFFSET_RAD          0.0f   /* δ，雷达相对云台正前方固定安装偏角，单位 rad，俯视逆时针为正，待实车标定 */

/* 时效与历史插值门限：所有时间戳使用 osKernelGetTickCount()，单位 ms。 */
#define WORLD_HEADING_RADAR_TIMEOUT_MS          200U   /* 雷达融合超时判据，单位 ms，建议 150～200，待实测 */
#define WORLD_HEADING_MAX_AGE_MS                80U    /* 本侧融合允许的最大雷达观测年龄，单位 ms，须不大于历史窗口时长，待实测 */
#define WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS  10U    /* 0x301 插值样本距雷达测量时刻的最大允许年龄，单位 ms，建议 10（约 2 个 4 ms 周期） */
#define WORLD_HEADING_HISTORY_MS                100U   /* 底盘 IMU 与云台 0x301 历史窗口时长，单位 ms，建议 100，须覆盖最大延迟 */

/* 初次对齐与低频互补滤波参数。 */
#define WORLD_HEADING_ALIGN_RATE_RAD_S          0.15f  /* 初次对齐允许的底盘准静态角速度上限，单位 rad/s，待实测 */
#define WORLD_HEADING_ALIGN_STATIC_MS           150U   /* 初次对齐前持续准静态时长，单位 ms，防瞬时过零误对齐，待实测 */
#define WORLD_HEADING_CORR_RATE_GATE_RAD_S      0.50f  /* 允许低频互补滤波校正的底盘角速度上限，单位 rad/s，超限跳过本帧，待实测 */
#define WORLD_HEADING_TAU_S                     2.0f   /* 互补滤波时间常数 τ，单位 s，须大于 0，配合 K = 1 - exp(-Δt/τ)，待整定 */
#define WORLD_HEADING_RESIDUAL_GATE_RAD         0.35f  /* 雷达航向残差拒绝门限，单位 rad，超限丢弃本帧，待实测 */
#define WORLD_HEADING_MAX_CORRECTION_RAD        0.05f  /* 单帧最大偏置修正量，单位 rad，防航向阶跃，待整定 */

/* 传感器跳变检测门限。 */
#define WORLD_HEADING_MAX_IMU_RATE_RAD_S        20.0f  /* 底盘 IMU 异常跳变角速度上限，单位 rad/s，按机构上限核对，待实测 */
#define WORLD_HEADING_IMU_JUMP_MARGIN_RAD       0.05f  /* 底盘 IMU 1 kHz 相邻样本跳变余量，单位 rad，防采样抖动误判，待实测 */
#define WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S     20.0f  /* 云台相对角 0x301 异常跳变角速度上限，单位 rad/s，按云台机构上限核对，待实测 */
#define WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD    0.08f  /* 云台相对角 0x301 相邻样本跳变余量，单位 rad，防采样抖动误判，待实测 */

#endif
