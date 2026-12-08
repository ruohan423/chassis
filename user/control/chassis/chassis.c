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
#define VELOCITY_SCALE (-SQRT2 / 4.0f * CHASSIS_WHEEL_RADIUS_M)
#define SPIN_LEVER     (CHASSIS_RADIUS_X_M + CHASSIS_RADIUS_Y_M)

typedef struct
{
    float vx;
    float vy;
    float wz;
} chassis_velocity_t;

typedef struct
{
    float vx;
    float vy;
    float wz;
    float target_yaw;
} chassis_request_t;

volatile chassis_mode_t actChassis = CHASSIS_FREE;

static pid_calculator_t vx_pid;
static pid_calculator_t vy_pid;
static pid_calculator_t wz_pid;
static pid_calculator_t wheel_pid[CHASSIS_MOTOR_COUNT];
static pid_calculator_t follow_pid;
static uint32_t cap_send_period;
static uint32_t cap_send_cycle;
static bool spin_forward = true;
static uint32_t spin_stuck_cycles;
static uint32_t spin_cooldown_cycles;
static uint32_t spin_stuck_limit;
static uint32_t spin_cooldown_limit;
static float spin_phase;
static float spin_phase_step;

static void reset_control(void);
static void update_spin_watchdog(chassis_behavior_t behavior, const chassis_feedback_t *feedback);
static void resolve_target(chassis_mode_t mode, const chassis_command_t *command,
                           const chassis_feedback_t *feedback, chassis_velocity_t *target);

bool chassis_init(float period_s)
{
    cap_send_period = (uint32_t)(CHASSIS_SUPERCAP_SEND_PERIOD_MS / (period_s * 1000.0f) + 0.5f);
    if (cap_send_period < 1U)
    {
        cap_send_period = 1U;
    }
    spin_stuck_limit = (uint32_t)(CHASSIS_SPIN_STUCK_CONFIRM_S / period_s + 0.5f);
    spin_cooldown_limit = (uint32_t)(CHASSIS_SPIN_REVERSE_COOLDOWN_S / period_s + 0.5f);
    spin_phase_step = TWO_PI * CHASSIS_SPIN_VARIABLE_FREQ_HZ * period_s;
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
    /* 逻辑轮序：左前、左后、右后、右前。 */
    static const float wheel_sign_x[CHASSIS_MOTOR_COUNT] = {-1.0f, -1.0f, 1.0f, 1.0f};
    static const float wheel_sign_y[CHASSIS_MOTOR_COUNT] = {1.0f, -1.0f, -1.0f, 1.0f};
    /* 仅 Chassis_Task 单任务调用，大工作区用静态存储降栈占用。 */
    static chassis_feedback_t feedback;
    static float wheel_speed[CHASSIS_MOTOR_COUNT];
    static float wheel_torque[CHASSIS_MOTOR_COUNT];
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
        if (!chassis_motor_online(&chassis_motors[i]))
        {
            motors_online = false;
        }
    }
    chassis_port_feedback(tick, mode == CHASSIS_AUTO && command->nav_online, &feedback);

    if (++cap_send_cycle >= cap_send_period)
    {
        cap_send_cycle = 0U;
        chassis_port_supercap(
            feedback.referee_online ? (uint16_t)feedback.power_limit_w : (uint16_t)CHASSIS_POWER_OFFLINE_LIMIT_W,
            feedback.referee_online ? (uint16_t)feedback.buffer_energy_j : 0U,
            feedback.supercap_online,
            feedback.supercap_enabled);
    }

    /* 四轮共同解算整车速度，任一轮离线则全部停机复位。 */
    if (mode == CHASSIS_STOP || !motors_online)
    {
        reset_control();
        return chassis_port_send();
    }

    resolve_target(mode, command, &feedback, &target);
    if (!isfinite(target.vx) || !isfinite(target.vy) || !isfinite(target.wz))
    {
        reset_control();
        return chassis_port_send();
    }
    const float power_limit_w = chassis_power_limit(power_unlimited, !power_unlimited, &feedback,
                                                    wheel_speed, wheel_torque_current);

    const float measured_vx = (-wheel_speed[0] - wheel_speed[1] + wheel_speed[2] + wheel_speed[3]) * VELOCITY_SCALE;
    const float measured_vy = (wheel_speed[0] - wheel_speed[1] - wheel_speed[2] + wheel_speed[3]) * VELOCITY_SCALE;
    const float measured_wz = (wheel_speed[0] + wheel_speed[1] + wheel_speed[2] + wheel_speed[3])
        / SPIN_LEVER * VELOCITY_SCALE;

    const float torque_x = VELOCITY_SCALE * CHASSIS_MASS_KG * pid_calculator_update(&vx_pid, target.vx - measured_vx);
    const float torque_y = VELOCITY_SCALE * CHASSIS_MASS_KG * pid_calculator_update(&vy_pid, target.vy - measured_vy);
    const float translation_torque = hypotf(torque_x, torque_y);
    const float spin_torque = VELOCITY_SCALE * (CHASSIS_INERTIA_KGM2 / SPIN_LEVER)
        * pid_calculator_update(&wz_pid, target.wz - measured_wz);
    const float spin_sign = spin_torque > 0.0f ? 1.0f : -1.0f;
    const float lf_ratio = translation_torque > 0.0f ? (-torque_x + torque_y) / translation_torque : -1.0f;
    const float lb_ratio = translation_torque > 0.0f ? (-torque_x - torque_y) / translation_torque : -1.0f;

    /* 轮速环仅修正各轮相对实测整车速度的偏差。 */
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

    /* 摩擦菱形与功率二次约束下的力矩优化。 */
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

    if (power_unlimited)
    {
        uint8_t wheel_temperature_c[CHASSIS_MOTOR_COUNT];
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            wheel_temperature_c[i] = chassis_motors[i].temperature_c;
        }
        chassis_power_protect(wheel_output, wheel_temperature_c);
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

static void update_spin_watchdog(chassis_behavior_t behavior, const chassis_feedback_t *feedback)
{
    if (spin_cooldown_cycles > 0U)
    {
        spin_cooldown_cycles--;
        spin_stuck_cycles = 0U;
        return;
    }

    float spin_ratio;
    switch (behavior)
    {
    case CHASSIS_BEHAVIOR_SPIN_SLOW:
        spin_ratio = CHASSIS_SPIN_SLOW_RATIO;
        break;
    case CHASSIS_BEHAVIOR_SPIN_FAST:
        spin_ratio = CHASSIS_SPIN_FAST_RATIO;
        break;
    case CHASSIS_BEHAVIOR_SPIN_VARIABLE:
        spin_ratio = CHASSIS_SPIN_VARIABLE_CENTER_RATIO;
        break;
    default:
        spin_stuck_cycles = 0U;
        return;
    }

    if (!feedback->imu_valid
        || fabsf(feedback->yaw_rate) >= CHASSIS_SPIN_STUCK_SPEED_RATIO * spin_ratio * CHASSIS_MAX_ANGULAR_RAD_S)
    {
        spin_stuck_cycles = 0U;
        return;
    }

    if (++spin_stuck_cycles < spin_stuck_limit)
    {
        return;
    }
    spin_forward = !spin_forward;
    spin_cooldown_cycles = spin_cooldown_limit;
    spin_stuck_cycles = 0U;
}

static void resolve_target(chassis_mode_t mode, const chassis_command_t *command,
                           const chassis_feedback_t *feedback, chassis_velocity_t *target)
{
    chassis_behavior_t behavior;
    chassis_request_t request;

    switch (mode)
    {
    case CHASSIS_FREE:
        behavior = CHASSIS_BEHAVIOR_DIRECT;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = command->stick_wz * CHASSIS_MAX_ANGULAR_RAD_S;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_AUTO:
        if (command->nav_online)
        {
            behavior = command->nav_behavior;
            request.vx = command->nav_vx;
            request.vy = command->nav_vy;
            request.wz = command->nav_wz;
            request.target_yaw = 0.0f;
        }
        else
        {
            behavior = CHASSIS_BEHAVIOR_STOP;
            request.vx = 0.0f;
            request.vy = 0.0f;
            request.wz = 0.0f;
            request.target_yaw = 0.0f;
        }
        break;

    case CHASSIS_SPIN:
        behavior = CHASSIS_BEHAVIOR_SPIN_FAST;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_FREE_UNLIMITED:
        behavior = CHASSIS_BEHAVIOR_DIRECT;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = command->stick_wz * CHASSIS_MAX_ANGULAR_RAD_S;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_FOLLOW_UNLIMITED:
        behavior = CHASSIS_BEHAVIOR_GIMBAL_FOLLOW;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_SPIN_UNLIMITED:
        behavior = CHASSIS_BEHAVIOR_SPIN_FAST;
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_STOP:
    default:
        behavior = CHASSIS_BEHAVIOR_STOP;
        request.vx = 0.0f;
        request.vy = 0.0f;
        request.wz = 0.0f;
        request.target_yaw = 0.0f;
        break;
    }

    /* 依赖世界系的行为在航向无效或全自动未对齐时降级停止。 */
    if (behavior != CHASSIS_BEHAVIOR_STOP && behavior != CHASSIS_BEHAVIOR_DIRECT
        && behavior != CHASSIS_BEHAVIOR_GIMBAL_FOLLOW
        && (!feedback->imu_valid || (mode == CHASSIS_AUTO && !feedback->heading_aligned)))
    {
        behavior = CHASSIS_BEHAVIOR_STOP;
    }

    update_spin_watchdog(behavior, feedback);

    switch (behavior)
    {
    case CHASSIS_BEHAVIOR_STOP:
    {
        target->vx = 0.0f;
        target->vy = 0.0f;
        target->wz = 0.0f;
        break;
    }

    case CHASSIS_BEHAVIOR_DIRECT:
    {
        target->vx = request.vx;
        target->vy = request.vy;
        target->wz = float_constrain(request.wz, -CHASSIS_MAX_ANGULAR_RAD_S, CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_TRANSLATE:
    {
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = float_constrain(request.wz, -CHASSIS_MAX_ANGULAR_RAD_S, CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_SPIN_SLOW:
    {
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = CHASSIS_SPIN_SLOW_RATIO * (spin_forward ? CHASSIS_MAX_ANGULAR_RAD_S : -CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_SPIN_FAST:
    {
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = CHASSIS_SPIN_FAST_RATIO * (spin_forward ? CHASSIS_MAX_ANGULAR_RAD_S : -CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_SPIN_VARIABLE:
    {
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        spin_phase += spin_phase_step;
        if (spin_phase >= TWO_PI)
        {
            spin_phase -= TWO_PI;
        }
        const float spin_ratio = CHASSIS_SPIN_VARIABLE_CENTER_RATIO
            + CHASSIS_SPIN_VARIABLE_AMPLITUDE_RATIO * sinf(spin_phase);
        target->wz = spin_ratio * (spin_forward ? CHASSIS_MAX_ANGULAR_RAD_S : -CHASSIS_MAX_ANGULAR_RAD_S);
        break;
    }

    case CHASSIS_BEHAVIOR_LAUNCH_RAMP:
    {
        const float cos_yaw = cosf(feedback->chassis_yaw);
        const float sin_yaw = sinf(feedback->chassis_yaw);
        target->vx = cos_yaw * request.vx + sin_yaw * request.vy;
        target->vy = -sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = pid_calculator_update(&follow_pid, remainderf(request.target_yaw - feedback->chassis_yaw, TWO_PI));
        break;
    }

    case CHASSIS_BEHAVIOR_GIMBAL_FOLLOW:
    {
        const float cos_yaw = cosf(feedback->gimbal_yaw_angle);
        const float sin_yaw = sinf(feedback->gimbal_yaw_angle);
        float yaw_error = feedback->gimbal_yaw_offset;
        if (yaw_error < 0.0f)
        {
            yaw_error += TWO_PI;
        }
        yaw_error += feedback->gimbal_yaw_angle;
        if (yaw_error >= TWO_PI)
        {
            yaw_error -= TWO_PI;
        }
        yaw_error = fmodf(yaw_error, TWO_PI);
        if (yaw_error > TWO_PI / 2.0f)
        {
            yaw_error -= TWO_PI;
        }
        /* 云台角相对底盘定义，旋转方向与世界系相反。 */
        target->vx = cos_yaw * request.vx - sin_yaw * request.vy;
        target->vy = sin_yaw * request.vx + cos_yaw * request.vy;
        target->wz = pid_calculator_update(&follow_pid, yaw_error);
        break;
    }

    }

    {
        const float speed = hypotf(target->vx, target->vy);
        if (speed > CHASSIS_MAX_TRANSLATION_MPS)
        {
            target->vx *= CHASSIS_MAX_TRANSLATION_MPS / speed;
            target->vy *= CHASSIS_MAX_TRANSLATION_MPS / speed;
        }
    }
}
