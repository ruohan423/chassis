/* 轮序固定为左前、左后、右后、右前；接线与安装方向只在 port 层处理。
 * 控制链路移植自 RMCS-main 全向轮底盘：行为模式与速度目标取自 ChassisController，
 * 功率预算取自 ChassisPowerController，力矩分配取自 OmniWheelController。 */
#include "chassis.h"

#include <math.h>

#include "chassis_config.h"
#include "chassis_port.h"
#include "chassis_port_config.h"
#include "chassis_power.h"
#include "chassis_power_config.h"
#include "pid.h"
#include "qcp_solver.h"

#define TWO_PI 6.28318530718f
#define SQRT2  1.41421356237f
/* 轮速与底盘速度、加速度与轮侧力矩之间的公共换算系数，单位 m。 */
#define VELOCITY_SCALE (-SQRT2 / 4.0f * CHASSIS_WHEEL_RADIUS_M)
/* 自转力臂：45° 对称布局下为两个方向轮距之和，单位 m。 */
#define SPIN_LEVER     (CHASSIS_RADIUS_X_M + CHASSIS_RADIUS_Y_M)

/* 底盘坐标系速度：vx 向前、vy 向左，单位 m/s；wz 逆时针为正，单位 rad/s。 */
typedef struct
{
    float vx;
    float vy;
    float wz;
} chassis_velocity_t;

/* 行为请求：resolve_target 中模式表的结果、行为表的输入，尚未做坐标系换算和限幅。
 * 每个周期由模式表完整写入；各行为只采用自己用到的字段，其余字段填零。 */
typedef struct
{
    float vx;         /* x 向平移请求，向前为正，单位 m/s；直控在底盘坐标系，跟随云台在云台坐标系，其余行为在上电世界系 */
    float vy;         /* y 向平移请求，向左为正，单位 m/s；坐标系同 vx */
    float wz;         /* 自转请求，逆时针为正，单位 rad/s；仅直控和世界系直控采用 */
    float target_yaw; /* 上电世界系下的目标朝向，单位 rad，与底盘 IMU 的 yaw 同一基准；仅单面对齐采用 */
} chassis_request_t;

volatile chassis_mode_t actChassis = CHASSIS_FREE;

static pid_calculator_t vx_pid;
static pid_calculator_t vy_pid;
static pid_calculator_t wz_pid;
static pid_calculator_t wheel_pid[CHASSIS_MOTOR_COUNT];
static pid_calculator_t follow_pid;
static uint32_t supercap_send_interval_cycles; /* 电容指令转发间隔，换算成控制周期数 */
static uint32_t supercap_send_cycle;           /* 距上次电容指令转发已过的控制周期数 */
static bool spin_forward = true;       /* 小陀螺方向，真为逆时针 */
static uint32_t spin_stuck_cycles;     /* 小陀螺低速已持续的周期数 */
static uint32_t spin_cooldown_cycles;  /* 换向后剩余的检测冷却周期数 */
static uint32_t spin_stuck_confirm_cycles;
static uint32_t spin_cooldown_reload_cycles;

static void reset_control(void);
static void update_spin_watchdog(chassis_behavior_t behavior, const chassis_feedback_t *feedback);
static void resolve_target(chassis_mode_t mode, const chassis_command_t *command,
                           const chassis_feedback_t *feedback, chassis_velocity_t *target);

bool chassis_init(float period_s)
{
    supercap_send_interval_cycles = (uint32_t)(CHASSIS_SUPERCAP_SEND_PERIOD_MS / (period_s * 1000.0f) + 0.5f);
    if (supercap_send_interval_cycles < 1U)
    {
        supercap_send_interval_cycles = 1U;
    }
    spin_stuck_confirm_cycles = (uint32_t)(CHASSIS_SPIN_STUCK_CONFIRM_S / period_s + 0.5f);
    spin_cooldown_reload_cycles = (uint32_t)(CHASSIS_SPIN_REVERSE_COOLDOWN_S / period_s + 0.5f);
    pid_calculator_init(&vx_pid, CHASSIS_TRANSLATION_KP, CHASSIS_TRANSLATION_KI, CHASSIS_TRANSLATION_KD);
    pid_calculator_init(&vy_pid, CHASSIS_TRANSLATION_KP, CHASSIS_TRANSLATION_KI, CHASSIS_TRANSLATION_KD);
    pid_calculator_init(&wz_pid, CHASSIS_ANGULAR_KP, CHASSIS_ANGULAR_KI, CHASSIS_ANGULAR_KD);
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        pid_calculator_init(&wheel_pid[i], CHASSIS_WHEEL_KP, CHASSIS_WHEEL_KI, CHASSIS_WHEEL_KD);
    }
    pid_calculator_init(&follow_pid, CHASSIS_FOLLOW_KP, CHASSIS_FOLLOW_KI, CHASSIS_FOLLOW_KD);
    follow_pid.output_min = -CHASSIS_MAX_ANGULAR_RAD_S;
    follow_pid.output_max = CHASSIS_MAX_ANGULAR_RAD_S;

    chassis_power_init(period_s);
    reset_control();
    return chassis_port_init();
}

bool chassis_update(const chassis_command_t *command, uint32_t tick)
{
    /* 各轮速度参考中 x、y 向底盘速度的符号，按逻辑轮序排列。 */
    static const float wheel_sign_x[CHASSIS_MOTOR_COUNT] = {-1.0f, -1.0f, 1.0f, 1.0f};
    static const float wheel_sign_y[CHASSIS_MOTOR_COUNT] = {1.0f, -1.0f, -1.0f, 1.0f};
    /* 底盘只由一个周期任务调用；控制周期工作区使用静态存储，避免占用任务栈。 */
    static chassis_feedback_t feedback;
    static float wheel_speed[CHASSIS_MOTOR_COUNT];  /* 轮侧角速度 rad/s */
    static float wheel_torque[CHASSIS_MOTOR_COUNT]; /* 轮速环输出的轮侧力矩 Nm */
    static float power_coeffs[6];
    static qcp_workspace_t qcp_workspace;
    static chassis_velocity_t target;

    const chassis_mode_t mode = actChassis;
    const bool power_unlimited = mode == CHASSIS_FREE_UNLIMITED || mode == CHASSIS_FOLLOW_UNLIMITED|| mode == CHASSIS_SPIN_UNLIMITED;
    int16_t wheel_torque_current[CHASSIS_MOTOR_COUNT];
    bool motors_online = true;

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        wheel_speed[i] = chassis_motors[i].speed_rad_s;
        wheel_torque_current[i] = chassis_motors[i].torque_current;
        if (!chassis_motor_is_online(&chassis_motors[i]))
        {
            motors_online = false;
        }
    }
    chassis_port_read_feedback(tick, mode == CHASSIS_AUTO && command->nav_online, &feedback);

    /* 电容指令按转发间隔把裁判功率上限和缓冲能量交给电容板，充电由电容板自行闭环。
     * 电容使能不依赖裁判，只由电容在线且无错误决定；裁判离线时上限按离线基础上限、缓冲能量按 0 转发。 */
    if (++supercap_send_cycle >= supercap_send_interval_cycles)
    {
        supercap_send_cycle = 0U;
        chassis_port_send_supercap(
            feedback.referee_online ? (uint16_t)feedback.power_limit_w : (uint16_t)CHASSIS_POWER_OFFLINE_LIMIT_W,
            feedback.referee_online ? (uint16_t)feedback.buffer_energy_j : 0U,
            feedback.supercap_online,
            feedback.supercap_enabled);
    }

    /* 底盘速度由四轮共同解算，任一轮无反馈时估计失效，四轮一起停止。 */
    if (mode == CHASSIS_STOP || !motors_online)
    {
        reset_control();
        return chassis_port_send();
    }

    /* 速度目标：模式、输入和反馈解算为底盘坐标系下的速度目标，模式表、卡死换向和行为表都在 resolve_target 里。 */
    resolve_target(mode, command, &feedback, &target);
    if (!isfinite(target.vx) || !isfinite(target.vy) || !isfinite(target.wz))
    {
        /* 目标无效时与停止态同样处理，对应 RMCS 对 NaN 速度目标的复位。 */
        reset_control();
        return chassis_port_send();
    }
    /* 功率预算：受功率约束模式自动请求 boost，具体放开比例、缓冲积分与电容离线估算由 chassis_power 负责。 */
    const float power_limit_w = chassis_power_update_limit(power_unlimited, !power_unlimited, &feedback,
                                                           wheel_speed, wheel_torque_current);

    /* 由轮速解算底盘实际速度。 */
    const float measured_vx = (-wheel_speed[0] - wheel_speed[1] + wheel_speed[2] + wheel_speed[3]) * VELOCITY_SCALE;
    const float measured_vy = (wheel_speed[0] - wheel_speed[1] - wheel_speed[2] + wheel_speed[3]) * VELOCITY_SCALE;
    const float measured_wz = (wheel_speed[0] + wheel_speed[1] + wheel_speed[2] + wheel_speed[3])
        / SPIN_LEVER * VELOCITY_SCALE;

    /* 平移、自转速度环，输出折算为轮侧力矩。lf_ratio、lb_ratio 是单位平移力矩在左前、左后轮上的分量，
     * 右后、右前轮分别与之反号。 */
    const float torque_x = VELOCITY_SCALE * CHASSIS_MASS_KG * pid_calculator_update(&vx_pid, target.vx - measured_vx);
    const float torque_y = VELOCITY_SCALE * CHASSIS_MASS_KG * pid_calculator_update(&vy_pid, target.vy - measured_vy);
    const float translation_torque = hypotf(torque_x, torque_y);
    const float spin_torque = VELOCITY_SCALE * (CHASSIS_INERTIA_KGM2 / SPIN_LEVER)
        * pid_calculator_update(&wz_pid, target.wz - measured_wz);
    const float spin_sign = spin_torque > 0.0f ? 1.0f : -1.0f;
    const float lf_ratio = translation_torque > 0.0f ? (-torque_x + torque_y) / translation_torque : -1.0f;
    const float lb_ratio = translation_torque > 0.0f ? (-torque_x - torque_y) / translation_torque : -1.0f;

    /* 轮速环：目标为实测底盘速度反解的轮速，只修正各轮相对整车运动的偏差。 */
    float torque_square_sum = 0.0f;
    float speed_square_sum = 0.0f;
    float mechanical_power_w = 0.0f;
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const float speed_reference = wheel_sign_x[i] * measured_vx + wheel_sign_y[i] * measured_vy
            + SPIN_LEVER * measured_wz;
        wheel_torque[i] = pid_calculator_update(&wheel_pid[i],
            speed_reference * (-1.0f / (SQRT2 * CHASSIS_WHEEL_RADIUS_M)) - wheel_speed[i]);
        torque_square_sum += wheel_torque[i] * wheel_torque[i];
        speed_square_sum += wheel_speed[i] * wheel_speed[i];
        mechanical_power_w += wheel_torque[i] * wheel_speed[i];
    }

    /* 在摩擦菱形和功率二次约束内，最大化平移与自转力矩。 */
    const float friction_torque = CHASSIS_FRICTION_COEFFICIENT * CHASSIS_MASS_KG * CHASSIS_GRAVITY_MPS2
        * CHASSIS_WHEEL_RADIUS_M / 4.0f;
    power_coeffs[0] = 4.0f * CHASSIS_POWER_K1;
    power_coeffs[1] = 0.0f;
    power_coeffs[2] = 4.0f * CHASSIS_POWER_K1;
    power_coeffs[3] = lf_ratio * (wheel_speed[0] - wheel_speed[2]
                                  + 2.0f * CHASSIS_POWER_K1 * (wheel_torque[0] - wheel_torque[2]))
        + lb_ratio * (wheel_speed[1] - wheel_speed[3]
                      + 2.0f * CHASSIS_POWER_K1 * (wheel_torque[1] - wheel_torque[3]));
    power_coeffs[4] = spin_sign
        * (2.0f * CHASSIS_POWER_K1 * (wheel_torque[0] + wheel_torque[1] + wheel_torque[2] + wheel_torque[3])
           + wheel_speed[0] + wheel_speed[1] + wheel_speed[2] + wheel_speed[3]);
    power_coeffs[5] = CHASSIS_POWER_K1 * torque_square_sum + mechanical_power_w
        + CHASSIS_POWER_K2 * speed_square_sum - CHASSIS_POWER_NO_LOAD_W - power_limit_w;
    const qcp_point_t solved = qcp_solve((qcp_point_t){1.0f, 1.0f}, translation_torque, fabsf(spin_torque),
                                         friction_torque / fmaxf(fabsf(lf_ratio), fabsf(lb_ratio)),
                                         friction_torque, power_coeffs, &qcp_workspace);
    const float solved_spin_torque = solved.y * spin_sign;

    float wheel_output[CHASSIS_MOTOR_COUNT] = {
        (lf_ratio * solved.x + solved_spin_torque + wheel_torque[0]) * CHASSIS_MOTOR_RAW_PER_NM,
        (lb_ratio * solved.x + solved_spin_torque + wheel_torque[1]) * CHASSIS_MOTOR_RAW_PER_NM,
        (-lf_ratio * solved.x + solved_spin_torque + wheel_torque[2]) * CHASSIS_MOTOR_RAW_PER_NM,
        (-lb_ratio * solved.x + solved_spin_torque + wheel_torque[3]) * CHASSIS_MOTOR_RAW_PER_NM,
    };

    /* 不限功率子模式的硬件保护：按最热电机温度压低单轮电流上限，超限时四轮同比例缩小保持合力方向。 */
    if (power_unlimited)
    {
        uint8_t wheel_temperature_c[CHASSIS_MOTOR_COUNT];
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            wheel_temperature_c[i] = chassis_motors[i].temperature_c;
        }
        chassis_power_apply_protection(wheel_output, wheel_temperature_c);
    }
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        chassis_motors[i].output = wheel_output[i];
    }

    if (!chassis_port_send())
    {
        reset_control();
        return false;
    }
    return true;
}

/* 停止态：清空环路状态、卡死检测和输出，虚拟缓冲能量恢复为上限；小陀螺方向保持。 */
static void reset_control(void)
{
    pid_calculator_reset(&vx_pid);
    pid_calculator_reset(&vy_pid);
    pid_calculator_reset(&wz_pid);
    pid_calculator_reset(&follow_pid);
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        pid_calculator_reset(&wheel_pid[i]);
        chassis_motors[i].output = 0.0f;
    }
    spin_stuck_cycles = 0U;
    spin_cooldown_cycles = 0U;
    chassis_power_reset();
}

/* 小陀螺卡死换向：实测 yaw 角速度持续远低于目标自转时反转方向，换向后的冷却期内不再检测。 */
static void update_spin_watchdog(chassis_behavior_t behavior, const chassis_feedback_t *feedback)
{
    if (spin_cooldown_cycles > 0U)
    {
        spin_cooldown_cycles--;
        spin_stuck_cycles = 0U;
        return;
    }

    /* 没有 IMU 数据时不判定，避免姿态解算启动前误换向。 */
    const float spin_speed = (behavior == CHASSIS_BEHAVIOR_SPIN_FAST ? CHASSIS_SPIN_FAST_RATIO : CHASSIS_SPIN_SLOW_RATIO)
        * CHASSIS_MAX_ANGULAR_RAD_S;
    if ((behavior != CHASSIS_BEHAVIOR_SPIN_FAST && behavior != CHASSIS_BEHAVIOR_SPIN_SLOW)
        || !feedback->imu_valid
        || fabsf(feedback->yaw_rate_rad_s) >= CHASSIS_SPIN_STUCK_SPEED_RATIO * spin_speed)
    {
        spin_stuck_cycles = 0U;
        return;
    }

    if (++spin_stuck_cycles < spin_stuck_confirm_cycles)
    {
        return;
    }
    spin_forward = !spin_forward;
    spin_cooldown_cycles = spin_cooldown_reload_cycles;
    spin_stuck_cycles = 0U;
}

/* 速度目标解算：模式 + 输入 + 反馈 → 底盘坐标系下的速度目标，每次调用完整写入 target。
 * 依次为模式表、上电世界系基准检查、小陀螺卡死换向、行为表：模式表定行为和请求，行为表把请求解算成 vx、vy、wz。
 * 两张表都是每个 case 独立写全、互不依赖，看一个模式或一个行为只需看它自己的 case。 */
static void resolve_target(chassis_mode_t mode, const chassis_command_t *command,
                           const chassis_feedback_t *feedback, chassis_velocity_t *target)
{
    chassis_behavior_t behavior;
    chassis_request_t request;

    /* 模式表：模式唯一决定“做哪种行为”和“请求取自哪个来源”，来源不叠加。
     * 这里只定行为、照抄请求，不做换算；行为用不到的请求字段填零。 */
    switch (mode)
    {
    case CHASSIS_FREE:
        /* 自由控制：直控，平移和自转取摇杆。 */
        behavior = CHASSIS_BEHAVIOR_DIRECT;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = command->stick_wz * CHASSIS_MAX_ANGULAR_RAD_S;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_AUTO:
        /* 全自动：隔离摇杆，仅采用在线上位机指定的子行为。 */
        if (command->nav_online)
        {
            /* 上位机在线：上位机指定的子行为，请求取上位机速度和目标朝向。 */
            behavior = command->nav_behavior;
            request.vx = command->nav_vx;
            request.vy = command->nav_vy;
            request.wz = command->nav_wz;
            request.target_yaw = command->nav_target_yaw;
        }
        else
        {
            /* 上位机离线：停止，请求为零。 */
            behavior = CHASSIS_BEHAVIOR_STOP;
            request.vx = 0.0f;
            request.vy = 0.0f;
            request.wz = 0.0f;
            request.target_yaw = 0.0f;
        }
        break;

    case CHASSIS_SPIN:
        /* 小陀螺：快速小陀螺，平移取摇杆。 */
        behavior = CHASSIS_BEHAVIOR_SPIN_FAST;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_FREE_UNLIMITED:
        /* 不限功率的自由控制：行为和请求同 CHASSIS_FREE。 */
        behavior = CHASSIS_BEHAVIOR_DIRECT;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = command->stick_wz * CHASSIS_MAX_ANGULAR_RAD_S;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_FOLLOW_UNLIMITED:
        /* 不限功率的跟随云台：跟随云台，平移取摇杆。 */
        behavior = CHASSIS_BEHAVIOR_GIMBAL_FOLLOW;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_SPIN_UNLIMITED:
        /* 不限功率的小陀螺：行为和请求同 CHASSIS_SPIN。 */
        behavior = CHASSIS_BEHAVIOR_SPIN_FAST;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_STOP:
    default:
        /* 停止：chassis_update 已提前返回，不会走到这里；非法模式值同样按停止处理。 */
        behavior = CHASSIS_BEHAVIOR_STOP;
        request.vx = 0.0f;
        request.vy = 0.0f;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;
    }

    /* 坐标系基准门控：除停止、直控和跟随云台外，其余行为依赖航向基准；
     * 遥控模式使用底盘本地 IMU 系（只受 imu_valid 约束），全自动模式世界系行为还须完成 W 系对齐。 */
    if (behavior != CHASSIS_BEHAVIOR_STOP && behavior != CHASSIS_BEHAVIOR_DIRECT
        && behavior != CHASSIS_BEHAVIOR_GIMBAL_FOLLOW
        && (!feedback->imu_valid || (mode == CHASSIS_AUTO && !feedback->heading_aligned)))
    {
        behavior = CHASSIS_BEHAVIOR_STOP;
    }

    /* 小陀螺卡死换向：每周期都要更新，且必须在行为确定之后、行为表用小陀螺方向之前。 */
    update_spin_watchdog(behavior, feedback);

    /* 行为表：每个行为写全 vx、vy、wz。平移请求在上电世界系的行为按底盘 IMU 的实时 yaw 转到底盘坐标系，
     * 跟随云台的平移请求在云台坐标系，按云台相对底盘的 yaw 角转到底盘坐标系；两种换算的旋转方向相反。 */
    switch (behavior)
    {
    case CHASSIS_BEHAVIOR_STOP:
    {
        /* 停止：平移和自转均为零。 */
        target->vx = 0.0f;
        target->vy = 0.0f;
        target->wz = 0.0f;
        break;
    }

    case CHASSIS_BEHAVIOR_DIRECT:
    {
        /* 直控：平移请求已在底盘坐标系，直接采用；自转采用请求，限幅到角速度上限。 */
        target->vx = request.vx;
        target->vy = request.vy;
        target->wz = float_constrain(request.wz, -CHASSIS_MAX_ANGULAR_RAD_S, CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_TRANSLATE:
    {
        /* 世界系直控：平移请求在上电世界系；自转采用请求，限幅到角速度上限。 */
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = float_constrain(request.wz, -CHASSIS_MAX_ANGULAR_RAD_S, CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_SPIN_SLOW:
    {
        /* 慢速小陀螺：平移请求在上电世界系；自转为固定角速度，方向取卡死换向维护的小陀螺方向。 */
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = CHASSIS_SPIN_SLOW_RATIO * (spin_forward ? CHASSIS_MAX_ANGULAR_RAD_S : -CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_SPIN_FAST:
    {
        /* 快速小陀螺：同慢速小陀螺，只是自转比例不同。 */
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = CHASSIS_SPIN_FAST_RATIO * (spin_forward ? CHASSIS_MAX_ANGULAR_RAD_S : -CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_LAUNCH_RAMP:
    {
        /* 单面对齐：平移请求在上电世界系；自转由角度环让底盘正前方转向目标朝向，
         * 角误差按 2π 周期折算到 -π～π。 */
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = pid_calculator_update(&follow_pid, remainderf(request.target_yaw - feedback->chassis_yaw, TWO_PI));
        break;
    }

    case CHASSIS_BEHAVIOR_GIMBAL_FOLLOW:
    {
        /* 跟随云台：平移请求在云台坐标系；自转由角度环让底盘正前方跟随云台朝向。 */
        const float cos_yaw = cosf(feedback->gimbal_yaw_angle);
        const float sin_yaw = sinf(feedback->gimbal_yaw_angle);
        /* 底盘相对云台目标朝向的无符号角误差，范围 0～2π。 */
        float yaw_error = feedback->gimbal_yaw_target_offset_rad;
        if (yaw_error < 0.0f)
        {
            yaw_error += TWO_PI;
        }
        yaw_error += feedback->gimbal_yaw_angle;
        if (yaw_error >= TWO_PI)
        {
            yaw_error -= TWO_PI;
        }
        /* 正前方对齐按 2π 周期折算到半圈以内。 */
        yaw_error = fmodf(yaw_error, TWO_PI);
        if (yaw_error > TWO_PI / 2.0f)
        {
            yaw_error -= TWO_PI;
        }
        target->vx = cos_yaw * request.vx - sin_yaw * request.vy;
        target->vy = sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = pid_calculator_update(&follow_pid, yaw_error);
        break;
    }

    }

    /* 平移限幅：合速度超过上限时两轴等比例缩小，保持方向。 */
    {
        const float speed = hypotf(target->vx, target->vy);
        if (speed > CHASSIS_MAX_TRANSLATION_MPS)
        {
            target->vx *= CHASSIS_MAX_TRANSLATION_MPS / speed;
            target->vy *= CHASSIS_MAX_TRANSLATION_MPS / speed;
        }
    }
}
