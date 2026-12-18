#ifndef SENTRY_CHASSIS_CHASSIS_CONFIG_H
#define SENTRY_CHASSIS_CHASSIS_CONFIG_H

/* 底盘整车机械参数、运动约束与控制环整定配置*/

/* 机械：四轮 45° 对称布局全向轮。坐标系与 x 向前、y 向左，w 逆时针为正。
 * 质量、转动惯量和摩擦系数 */
#define CHASSIS_WHEEL_RADIUS_M          0.12835f  /* 车轮有效滚动半径，单位 m */
#define CHASSIS_RADIUS_X_M              0.2138f  /* 轮接地点到车体中心的前后向距离，单位 m */
#define CHASSIS_RADIUS_Y_M              0.2138f  /* 轮接地点到车体中心的左右向距离，单位 m */
#define CHASSIS_MASS_KG                 7.4f   /* 整车质量，单位 kg，须实车称量 */
#define CHASSIS_INERTIA_KGM2            0.4754f   /* 竖直轴转动惯量，单位 kg·m²，已标定 */
#define CHASSIS_FRICTION_COEFFICIENT    0.420f    /* 轮地摩擦系数，决定防滑力矩上限，待实测 */
#define CHASSIS_GRAVITY_MPS2            9.81f   /* 重力加速度，单位 m/s² */

/* 运动约束：平移按合速度模长限幅，自转按模式取值并限幅。 */
#define CHASSIS_MAX_TRANSLATION_MPS     7.0f    /* 平移合速度上限，单位 m/s；导航与摇杆输入分别限幅，摇杆满偏对应该速度 */
#define CHASSIS_MAX_ANGULAR_RAD_S       15.0f   /* 目标自转角速度幅值上限，单位 rad/s；同时是跟随角度环的输出限幅 */
#define CHASSIS_SPIN_FAST_RATIO         1.0f    /* 快速小陀螺角速度比例，范围 0～1，对应 12 rad/s */
#define CHASSIS_SPIN_SLOW_RATIO         0.6f    /* 慢速小陀螺角速度比例，范围 0～1，对应 4.8 rad/s */

/* 变速小陀螺：自转比例 = 中心值 + 幅度 × sin(2π × 频率 × t)，按独立中心与幅度摆动，方向仍由卡死换向维护。 */
#define CHASSIS_SPIN_VARIABLE_CENTER_RATIO    0.5f /* 中心自转比例，范围 0～1，对应 5.4 rad/s */
#define CHASSIS_SPIN_VARIABLE_AMPLITUDE_RATIO 0.15f /* 正弦幅度，范围 0～中心值，中心±幅度须落在 0～1，对应 ±1.8 rad/s */
#define CHASSIS_SPIN_VARIABLE_FREQ_HZ         0.5f  /* 正弦变化频率，单位 Hz，周期 2 s，待实车标定 */

/* 小陀螺卡死换向：实测 yaw 角速度低于目标自转的一定比例并持续一段时间后反转自转方向。 */
#define CHASSIS_SPIN_STUCK_SPEED_RATIO  0.2f    /* 卡死判据的实测/目标角速度上限，范围 0～1 */
#define CHASSIS_SPIN_STUCK_CONFIRM_S    0.3f    /* 低速持续至换向的时间，单位 s */
#define CHASSIS_SPIN_REVERSE_COOLDOWN_S 2.0f    /* 换向后的检测冷却时间，单位 s */

/* 速度环：物理时间型 PID（dt_s 由 chassis_init(period_s) 注入，增益均为 SI 物理单位）；
 * 积分直接以物理输出 i_out 限幅，误差超积分分离上限或内/外部饱和同向时冻结增大、允许向 0 退饱和。 */
#define CHASSIS_TRANSLATION_KP          10.0f    /* 平移速度环比例增益，单位 (m/s²)/(m/s) */
#define CHASSIS_TRANSLATION_KI          0.0f    /* 平移速度环积分增益，单位 (m/s²)/((m/s)·s)，0 关闭 */
#define CHASSIS_TRANSLATION_KD          0.0f    /* 平移速度环微分增益，单位 (m/s²)·s/(m/s)，0 关闭 */
#define CHASSIS_TRANSLATION_I_OUT_MAX   2.0f    /* 平移速度环积分输出上限，单位 m/s²，待实车标定 */
#define CHASSIS_TRANSLATION_I_SPLIT_MAX 1.5f    /* 平移速度环积分分离误差上限，单位 m/s，超限时禁止同向增大，待实车标定 */
#define CHASSIS_ANGULAR_KP              20.0f    /* 自转速度环比例增益，单位 (rad/s²)/(rad/s) */
#define CHASSIS_ANGULAR_KI              0.0f    /* 自转速度环积分增益，单位 (rad/s²)/((rad/s)·s)，0 关闭 */
#define CHASSIS_ANGULAR_KD              0.0f    /* 自转速度环微分增益，单位 (rad/s²)·s/(rad/s)，0 关闭 */
#define CHASSIS_ANGULAR_I_OUT_MAX       4.0f    /* 自转速度环积分输出上限，单位 rad/s²，待实车标定 */
#define CHASSIS_ANGULAR_I_SPLIT_MAX     2.5f    /* 自转速度环积分分离误差上限，单位 rad/s，超限时禁止同向增大，待实车标定 */
#define CHASSIS_WHEEL_KP                0.6f    /* 轮速环比例增益，单位 Nm/(rad/s) */
#define CHASSIS_WHEEL_KI                0.0f    /* 轮速环积分增益，单位 Nm/((rad/s)·s)，0 关闭 */
#define CHASSIS_WHEEL_KD                0.0f    /* 轮速环微分增益，单位 Nm·s/(rad/s)，0 关闭 */
#define CHASSIS_WHEEL_I_OUT_MAX         0.5f    /* 轮速环积分输出上限，单位 Nm，避免侵占过多功率预算，待实车标定 */
#define CHASSIS_WHEEL_I_SPLIT_MAX       4.0f    /* 轮速环积分分离误差上限，单位 rad/s，打滑超限时禁止同向增大，待实车标定 */
#define CHASSIS_WHEEL_OUT_MAX           3.0f    /* 轮速环总输出上限，单位 Nm，防止单轮纠偏失控，待实车标定 */

/* 驻车位置环：固定进入 HOLD 时的轮位置，位置环（含实测轮速阻尼 D 项）生成轮侧目标角速度，再由轮速 PID 输出力矩。 */
#define CHASSIS_HOLD_KP                 3.0f    /* 轮位置比例增益，单位 (rad/s)/rad，非负，初始值待实车标定 */
#define CHASSIS_HOLD_KI                 0.0f    /* 轮位置积分增益，单位 (rad/s)/(rad·s)，0 关闭，待实车标定 */
#define CHASSIS_HOLD_KD                 0.2f    /* 轮位置实测速率阻尼增益，无量纲（(rad/s)·s/rad），非负，0 关闭，待实车标定 */
#define CHASSIS_HOLD_I_OUT_MAX          0.3f    /* 轮位置积分输出上限，单位 rad/s，须非负，待实车标定 */
#define CHASSIS_HOLD_I_SPLIT_MAX        0.5f    /* 轮位置积分分离误差上限，单位 rad，须大于 0，待实车标定 */
#define CHASSIS_HOLD_SPEED_RAD_S        1.0f    /* 驻车位置恢复的轮侧角速度上限，单位 rad/s，须大于 0，初始值待实车标定 */

/* 自由模式自动驻车：仅 CHASSIS_FREE_UNLIMITED（不限功率直控）下，摇杆归零且实测车速低于阈值并持续确认时间后
 * 由 resolve_target 自动切入 HOLD（限制功率直控 CHASSIS_FREE 不自动驻车）；进入后滞回保持直至摇杆非零立即无延迟退出，阈值与确认时长待实车标定。 */
#define CHASSIS_AUTO_HOLD_ENABLE        1       /* 自由模式自动驻车开关，1 启用，0 关闭 */
#define CHASSIS_AUTO_HOLD_VX_MPS        0.08f   /* 自动驻车 x 向实测车速上限，单位 m/s，须大于 0，待实车标定 */
#define CHASSIS_AUTO_HOLD_VY_MPS        0.08f   /* 自动驻车 y 向实测车速上限，单位 m/s，须大于 0，待实车标定 */
#define CHASSIS_AUTO_HOLD_WZ_RAD_S      0.20f   /* 自动驻车自转实测角速度上限，单位 rad/s，须大于 0，待实车标定 */
#define CHASSIS_AUTO_HOLD_CONFIRM_S     0.06f   /* 归零且低速持续至切入 HOLD 的确认时间，单位 s（推荐 0.04～0.08 s），须大于 0，待实车标定 */

/* 云台跟随角度环：输入为角度误差，输出为目标自转角速度，限幅到 CHASSIS_MAX_ANGULAR_RAD_S。 */
#define CHASSIS_FOLLOW_KP               7.0f    /* 角度环比例增益，单位 (rad/s)/rad */
#define CHASSIS_FOLLOW_KI               0.0f    /* 角度环积分增益，单位 (rad/s)/(rad·s)，0 关闭 */
#define CHASSIS_FOLLOW_KD               0.0f    /* 角度环微分增益，单位 (rad/s)·s/rad，0 关闭 */
#define CHASSIS_FOLLOW_I_OUT_MAX        2.0f    /* 角度环积分输出上限，单位 rad/s，待实车标定 */
#define CHASSIS_FOLLOW_I_SPLIT_MAX      0.5f    /* 角度环积分分离误差上限，单位 rad，超限时禁止同向增大，待实车标定 */

#endif
