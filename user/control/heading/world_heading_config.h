#ifndef SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H
#define SENTRY_CHASSIS_WORLD_HEADING_CONFIG_H

/* 自动导航世界航向维护（雷达上电零参考 W 系）：仅在 CHASSIS_AUTO 且导航控制在线时激活，
 * 其余模式均沿用底盘本地 IMU 系 ψ_IB；退出自动导航时清偏置与对齐标志，不跨模式残留。
 * 所有门限按宽松原则设定，避免正常小陀螺旋转、快速转向和大加速度/碰撞冲击被误拒。
 * 雷达观测按 100 Hz（10 ms）标称输入；互补滤波每帧增益由相邻接受的观测时间差现算，
 * 10 ms 时约 0.5 %，绝对校正时间常数仍为 τ，不随观测频率成比例加快。 */

/* 雷达相对云台正前方固定安装偏角 δ：正装（+x 与云台正前方平行）或上位机已做外参旋转时保持 0.0f，
 * 机械斜装/反装且上位机发原始雷达系航向时，按机械角度或直行测试结果填入偏角。 */
#define WORLD_HEADING_RADAR_OFFSET_RAD          0.0f   /* δ，单位 rad，俯视逆时针为正，默认 0 */

/* 时效与历史插值门限：时间戳均使用 osKernelGetTickCount()，单位 ms。 */
#define IMU_SAMPLE_TIMEOUT_MS                   100U   /* IMU 样本新鲜度上限，单位 ms，沿用姿态活动监督的 100 ms 容忍量；停更后不再用于控制或发送，待上板验证 */
#define WORLD_HEADING_MAX_AGE_MS                150U   /* 允许融合的最大雷达观测年龄，单位 ms，须不大于历史窗口时长；按延迟容忍设定，不随 100 Hz 观测频率收紧，相当于允许连续 15 帧不更新 */
#define WORLD_HEADING_MAX_GIMBAL_INTERP_AGE_MS  20U    /* 0x320 插值样本距雷达时刻最大年龄，单位 ms，与 0x320 超时一致 */
#define WORLD_HEADING_HISTORY_MS                180U   /* 底盘 IMU 历史窗口时长，单位 ms，须覆盖最大雷达延迟与抖动 */

/* 初次对齐与低频互补滤波参数：覆盖正常小陀螺（≤4.8 rad/s）与上限角速度（8 rad/s），不因旋转停更。 */
#define WORLD_HEADING_ALIGN_RATE_RAD_S          1.5f   /* 初次对齐底盘角速度上限，单位 rad/s，容忍轻微晃动与慢转 */
#define WORLD_HEADING_ALIGN_STATIC_MS           50U    /* 初次对齐前持续满足角速度门限的时长，单位 ms */
#define WORLD_HEADING_CORR_RATE_GATE_RAD_S      10.0f  /* 互补滤波校正底盘角速度上限，单位 rad/s，高于最大角速度 8 rad/s */
#define WORLD_HEADING_TAU_S                     2.0f   /* 互补滤波时间常数 τ，单位 s，须大于 0，配合 K = 1 - exp(-Δt/τ)；100 Hz 时每帧 K 约 0.5%，绝对校正收敛仍由 τ 决定 */
#define WORLD_HEADING_RESIDUAL_GATE_RAD         1.0f   /* 雷达航向残差拒绝门限，单位 rad（约 57°），防冲撞漂移后锁死 */
#define WORLD_HEADING_MAX_CORRECTION_RAD        0.10f  /* 单帧最大偏置修正量，单位 rad（约 5.7°），兼顾平滑与收敛速度；100 Hz 连续观测时单帧实际约 0.005 rad，限幅只在长时间无有效观测后的首帧起作用 */

/* 传感器跳变检测门限：仅拦截 VQF 复位/翻转或 CAN 编码器坏帧等非物理跳变，不误伤大加速度与碰撞冲击。 */
#define WORLD_HEADING_MAX_IMU_RATE_RAD_S        40.0f  /* 底盘 IMU 异常跳变角速度上限，单位 rad/s，覆盖碰撞瞬态冲击 */
#define WORLD_HEADING_IMU_JUMP_MARGIN_RAD       0.25f  /* 底盘 IMU 1 kHz 相邻样本跳变余量，单位 rad（约 14°） */
#define WORLD_HEADING_MAX_GIMBAL_RATE_RAD_S     40.0f  /* 云台相对角 0x320 异常跳变角速度上限，单位 rad/s，覆盖快甩加反旋 */
#define WORLD_HEADING_GIMBAL_JUMP_MARGIN_RAD    0.35f  /* 云台相对角 0x320 相邻样本跳变余量，单位 rad（约 20°） */

#endif
