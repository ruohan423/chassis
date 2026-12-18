#include "chassis.h"
#include "cmsis_os2.h"

#include <float.h>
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
static pid_calculator_t hold_pid[CHASSIS_MOTOR_COUNT];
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
static int32_t hold_position[CHASSIS_MOTOR_COUNT];
static bool hold_active;
static uint32_t auto_hold_cycles;
static uint32_t auto_hold_confirm_limit;
static bool auto_hold_active;
static volatile uint32_t diag_packed;

static void publish_diag(chassis_mode_t mode, chassis_behavior_t behavior,
                         bool power_unlimited, bool zero_cmd_path)
{
    diag_packed = ((uint32_t)mode & 0xFFU)
        | (((uint32_t)behavior & 0xFFU) << 8U)
        | (power_unlimited ? (1UL << 16U) : 0UL)
        | (zero_cmd_path ? (1UL << 17U) : 0UL);
}

_Static_assert(CHASSIS_HOLD_KP >= 0.0f && CHASSIS_HOLD_KI >= 0.0f && CHASSIS_HOLD_KD >= 0.0f
               && CHASSIS_HOLD_I_OUT_MAX >= 0.0f && CHASSIS_HOLD_I_SPLIT_MAX > 0.0f
               && CHASSIS_HOLD_SPEED_RAD_S > 0.0f, "驻车位置环参数配置非法");
_Static_assert(CHASSIS_AUTO_HOLD_ENABLE == 0 || CHASSIS_AUTO_HOLD_ENABLE == 1, "DIRECT 自动驻车开关须为 0 或 1");
_Static_assert(CHASSIS_AUTO_HOLD_VX_MPS > 0.0f && CHASSIS_AUTO_HOLD_VY_MPS > 0.0f
               && CHASSIS_AUTO_HOLD_WZ_RAD_S > 0.0f && CHASSIS_AUTO_HOLD_CONFIRM_S > 0.0f,
               "DIRECT 自动驻车阈值与确认时间须为正");
_Static_assert(CHASSIS_TRANSLATION_I_OUT_MAX >= 0.0f && CHASSIS_TRANSLATION_I_SPLIT_MAX > 0.0f, "平移积分限幅须非负且分离阈值须为正");
_Static_assert(CHASSIS_ANGULAR_I_OUT_MAX >= 0.0f && CHASSIS_ANGULAR_I_SPLIT_MAX > 0.0f, "自转积分限幅须非负且分离阈值须为正");
_Static_assert(CHASSIS_WHEEL_I_OUT_MAX >= 0.0f && CHASSIS_WHEEL_I_SPLIT_MAX > 0.0f && CHASSIS_WHEEL_OUT_MAX > 0.0f,
               "轮速环积分与输出限幅配置非法");
_Static_assert(CHASSIS_FOLLOW_I_OUT_MAX >= 0.0f && CHASSIS_FOLLOW_I_SPLIT_MAX > 0.0f, "跟随积分限幅须非负且分离阈值须为正");

static int8_t sign_dir(float value)
{
    return (value > 0.0f) ? 1 : ((value < 0.0f) ? -1 : 0);
}

static void reset_control(void);
static chassis_velocity_t measure_velocity(const chassis_feedback_t *feedback);
static chassis_behavior_t select_free_behavior(const chassis_command_t *command, const chassis_feedback_t *feedback);
static void update_spin_watchdog(chassis_behavior_t behavior, const chassis_feedback_t *feedback);
static chassis_behavior_t resolve_target(chassis_mode_t mode, const chassis_command_t *command,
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
    auto_hold_confirm_limit = (uint32_t)(CHASSIS_AUTO_HOLD_CONFIRM_S / period_s + 0.5f);
    if (auto_hold_confirm_limit < 1U)
    {
        auto_hold_confirm_limit = 1U;
    }
    pid_calculator_init(&vx_pid, CHASSIS_TRANSLATION_KP, CHASSIS_TRANSLATION_KI, CHASSIS_TRANSLATION_KD, period_s);
    pid_calculator_set_limits(&vx_pid, -CHASSIS_TRANSLATION_I_OUT_MAX, CHASSIS_TRANSLATION_I_OUT_MAX,
                              -CHASSIS_TRANSLATION_I_SPLIT_MAX, CHASSIS_TRANSLATION_I_SPLIT_MAX,
                              -FLT_MAX, FLT_MAX);
    pid_calculator_init(&vy_pid, CHASSIS_TRANSLATION_KP, CHASSIS_TRANSLATION_KI, CHASSIS_TRANSLATION_KD, period_s);
    pid_calculator_set_limits(&vy_pid, -CHASSIS_TRANSLATION_I_OUT_MAX, CHASSIS_TRANSLATION_I_OUT_MAX,
                              -CHASSIS_TRANSLATION_I_SPLIT_MAX, CHASSIS_TRANSLATION_I_SPLIT_MAX,
                              -FLT_MAX, FLT_MAX);
    pid_calculator_init(&wz_pid, CHASSIS_ANGULAR_KP, CHASSIS_ANGULAR_KI, CHASSIS_ANGULAR_KD, period_s);
    pid_calculator_set_limits(&wz_pid, -CHASSIS_ANGULAR_I_OUT_MAX, CHASSIS_ANGULAR_I_OUT_MAX,
                              -CHASSIS_ANGULAR_I_SPLIT_MAX, CHASSIS_ANGULAR_I_SPLIT_MAX,
                              -FLT_MAX, FLT_MAX);
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        pid_calculator_init(&wheel_pid[i], CHASSIS_WHEEL_KP, CHASSIS_WHEEL_KI, CHASSIS_WHEEL_KD, period_s);
        pid_calculator_set_limits(&wheel_pid[i], -CHASSIS_WHEEL_I_OUT_MAX, CHASSIS_WHEEL_I_OUT_MAX,
                                  -CHASSIS_WHEEL_I_SPLIT_MAX, CHASSIS_WHEEL_I_SPLIT_MAX,
                                  -CHASSIS_WHEEL_OUT_MAX, CHASSIS_WHEEL_OUT_MAX);
        pid_calculator_init(&hold_pid[i], CHASSIS_HOLD_KP, CHASSIS_HOLD_KI, CHASSIS_HOLD_KD, period_s);
        pid_calculator_set_limits(&hold_pid[i], -CHASSIS_HOLD_I_OUT_MAX, CHASSIS_HOLD_I_OUT_MAX,
                                  -CHASSIS_HOLD_I_SPLIT_MAX, CHASSIS_HOLD_I_SPLIT_MAX,
                                  -CHASSIS_HOLD_SPEED_RAD_S, CHASSIS_HOLD_SPEED_RAD_S);
    }
    pid_calculator_init(&follow_pid, CHASSIS_FOLLOW_KP, CHASSIS_FOLLOW_KI, CHASSIS_FOLLOW_KD, period_s);
    pid_calculator_set_limits(&follow_pid, -CHASSIS_FOLLOW_I_OUT_MAX, CHASSIS_FOLLOW_I_OUT_MAX,
                              -CHASSIS_FOLLOW_I_SPLIT_MAX, CHASSIS_FOLLOW_I_SPLIT_MAX,
                              -CHASSIS_MAX_ANGULAR_RAD_S, CHASSIS_MAX_ANGULAR_RAD_S);

    chassis_power_init(period_s);
    publish_diag(CHASSIS_STOP, CHASSIS_BEHAVIOR_STOP, false, true);
    reset_control();
    return chassis_port_init();
}

bool chassis_update(const chassis_command_t *command, uint32_t tick)
{
    /* 逻辑轮序：左前、左后、右后、右前。 */
    static const float wheel_sign_x[CHASSIS_MOTOR_COUNT] = {-1.0f, -1.0f, 1.0f, 1.0f};
    static const float wheel_sign_y[CHASSIS_MOTOR_COUNT] = {1.0f, -1.0f, -1.0f, 1.0f};
    static const float zero_output[CHASSIS_MOTOR_COUNT] = {0};
    /* 仅 Chassis_Task 单任务调用，大工作区用静态存储降栈占用。 */
    static chassis_feedback_t feedback;
    static float wheel_torque[CHASSIS_MOTOR_COUNT];
    static float power_coeffs[6];
    static qcp_workspace_t qcp_workspace;
    static chassis_velocity_t target;

    chassis_mode_t mode = CHASSIS_STOP;
    /* 模式只有任务侧写入，短调度锁固定本周期值；失败时保持零输出模式。 */
    const int32_t lock_state = osKernelLock();
    if (lock_state >= 0)
    {
        mode = actChassis;
    }
    if (lock_state == 0)
    {
        (void)osKernelRestoreLock(lock_state);
    }
    const bool power_unlimited = mode == CHASSIS_FREE_UNLIMITED || mode == CHASSIS_FOLLOW_UNLIMITED|| mode == CHASSIS_SPIN_UNLIMITED;
    bool motors_online = true;

    chassis_port_feedback(tick, mode == CHASSIS_AUTO && command->nav_online, &feedback);
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        if (!feedback.motors[i].online)
        {
            motors_online = false;
        }
    }

    if (++cap_send_cycle >= cap_send_period)
    {
        cap_send_cycle = 0U;
        chassis_port_supercap(
            power_unlimited ? (uint16_t)CHASSIS_SUPPLY_POWER_LIMIT_W
                : (feedback.referee_online ? (uint16_t)feedback.power_limit_w : (uint16_t)CHASSIS_POWER_OFFLINE_LIMIT_W),
            feedback.referee_online ? (uint16_t)feedback.buffer_energy_j : CHASSIS_SUPERCAP_OFFLINE_BUFFER_J,
            feedback.supercap_online,
            feedback.supercap_allow);
    }

    /* 四轮共同解算整车速度，任一轮离线则全部停机复位。 */
    if (mode == CHASSIS_STOP || !motors_online)
    {
        publish_diag(mode, CHASSIS_BEHAVIOR_STOP, power_unlimited, true);
        reset_control();
        return chassis_port_send(zero_output);
    }

    const chassis_behavior_t behavior = resolve_target(mode, command, &feedback, &target);
    if (behavior == CHASSIS_BEHAVIOR_STOP || (behavior == CHASSIS_BEHAVIOR_HOLD && !feedback.position_valid)
        || !isfinite(target.vx) || !isfinite(target.vy) || !isfinite(target.wz))
    {
        publish_diag(mode, CHASSIS_BEHAVIOR_STOP, power_unlimited, true);
        reset_control();
        return chassis_port_send(zero_output);
    }
    if (hold_active && behavior != CHASSIS_BEHAVIOR_HOLD)
    {
        reset_control();
    }
    if (behavior == CHASSIS_BEHAVIOR_HOLD && !hold_active)
    {
        const bool entering_auto_hold = auto_hold_active;
        reset_control();
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            hold_position[i] = feedback.motors[i].position;
        }
        hold_active = true;
        auto_hold_active = entering_auto_hold;
    }
    const float power_limit_w = chassis_power_limit(power_unlimited, !power_unlimited, &feedback);

    if (behavior == CHASSIS_BEHAVIOR_HOLD)
    {
        float wheel_output[CHASSIS_MOTOR_COUNT];
        bool hold_wheel_clipped[CHASSIS_MOTOR_COUNT] = {false};
        const float friction_torque = CHASSIS_FRICTION_COEFFICIENT * CHASSIS_MASS_KG * CHASSIS_GRAVITY_MPS2
            * CHASSIS_WHEEL_RADIUS_M / 4.0f;
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            int32_t position_error = hold_position[i] - feedback.motors[i].position;
            /* 原始累计圈数为 int16_t，按 2^29 个转子编码器计数处理其正反回绕。 */
            if (position_error > 268435456)
            {
                position_error -= 536870912;
            }
            else if (position_error < -268435456)
            {
                position_error += 536870912;
            }
            const float position_fdb_rad = -(float)position_error
                * (TWO_PI / (8192.0f * CHASSIS_MOTOR_REDUCTION_RATIO));
            const float speed_reference = pid_calculator_calculate_rate(&hold_pid[i], 0.0f, position_fdb_rad,
                feedback.motors[i].speed_rad_s);
            const float raw_torque = pid_calculator_calculate(&wheel_pid[i], speed_reference,
                feedback.motors[i].speed_rad_s);
            const float clamped_torque = float_constrain(raw_torque, -friction_torque, friction_torque);
            hold_wheel_clipped[i] = fabsf(clamped_torque) + 1e-4f < fabsf(raw_torque);
            wheel_output[i] = clamped_torque * CHASSIS_MOTOR_RAW_PER_NM;
        }
        float pre_limit_output[CHASSIS_MOTOR_COUNT];
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            pre_limit_output[i] = wheel_output[i];
        }
        chassis_power_protect(wheel_output, &feedback);

        /* 复用功率系数工作区，四轮力矩统一缩放，0/3/5 分别为二次项、一次项与常数项。 */
        power_coeffs[0] = 0.0f;
        power_coeffs[3] = 0.0f;
        power_coeffs[5] = CHASSIS_POWER_NO_LOAD_W - power_limit_w;
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            const float torque_nm = wheel_output[i] / CHASSIS_MOTOR_RAW_PER_NM;
            power_coeffs[0] += CHASSIS_POWER_K1 * torque_nm * torque_nm;
            power_coeffs[3] += torque_nm * feedback.motors[i].speed_rad_s;
            power_coeffs[5] += CHASSIS_POWER_K2 * feedback.motors[i].speed_rad_s * feedback.motors[i].speed_rad_s;
        }
        if (power_coeffs[0] > 0.0f && power_coeffs[0] + power_coeffs[3] + power_coeffs[5] > 0.0f)
        {
            const float discriminant = power_coeffs[3] * power_coeffs[3] - 4.0f * power_coeffs[0] * power_coeffs[5];
            /* 原输出已超预算且可行区间在 s>1 时，0～1 内无可行缩放，回退零输出。 */
            const float scale = discriminant >= 0.0f && power_coeffs[3] >= -2.0f * power_coeffs[0]
                ? float_constrain((sqrtf(discriminant) - power_coeffs[3]) / (2.0f * power_coeffs[0]), 0.0f, 1.0f) : 0.0f;
            for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
            {
                wheel_output[i] *= scale;
            }
        }
        for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
        {
            const bool ext_sat = hold_wheel_clipped[i]
                || (fabsf(wheel_output[i]) >= CHASSIS_MOTOR_OUTPUT_LIMIT)
                || (fabsf(wheel_output[i]) + 1e-3f < fabsf(pre_limit_output[i]));
            pid_calculator_set_ext_sat(&wheel_pid[i], ext_sat ? sign_dir(wheel_pid[i].output) : 0);
            pid_calculator_set_ext_sat(&hold_pid[i], ext_sat ? sign_dir(hold_pid[i].output) : 0);
        }
        publish_diag(mode, CHASSIS_BEHAVIOR_HOLD, power_unlimited, false);
        if (!chassis_port_send(wheel_output))
        {
            reset_control();
            return false;
        }
        return true;
    }

    const chassis_velocity_t measured = measure_velocity(&feedback);
    const float measured_vx = measured.vx;
    const float measured_vy = measured.vy;
    const float measured_wz = measured.wz;

    const float torque_x = VELOCITY_SCALE * CHASSIS_MASS_KG
        * pid_calculator_calculate(&vx_pid, target.vx, measured_vx);
    const float torque_y = VELOCITY_SCALE * CHASSIS_MASS_KG
        * pid_calculator_calculate(&vy_pid, target.vy, measured_vy);
    const float translation_torque = hypotf(torque_x, torque_y);
    const float spin_torque = VELOCITY_SCALE * (CHASSIS_INERTIA_KGM2 / SPIN_LEVER)
        * pid_calculator_calculate(&wz_pid, target.wz, measured_wz);
    const float spin_sign = spin_torque > 0.0f ? 1.0f : -1.0f;
    const float lf_ratio = translation_torque > 0.0f ? (-torque_x + torque_y) / translation_torque : -1.0f;
    const float lb_ratio = translation_torque > 0.0f ? (-torque_x - torque_y) / translation_torque : -1.0f;

    /* 轮速环仅修正各轮相对实测整车速度的偏差。 */
    float torque_square_sum = 0.0f;
    float speed_square_sum = 0.0f;
    float mechanical_power_w = 0.0f;
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const float speed_rad_s = feedback.motors[i].speed_rad_s;
        const float speed_reference = wheel_sign_x[i] * measured_vx + wheel_sign_y[i] * measured_vy
            + SPIN_LEVER * measured_wz;
        const float wheel_speed_ref = speed_reference * (-1.0f / (SQRT2 * CHASSIS_WHEEL_RADIUS_M));
        wheel_torque[i] = pid_calculator_calculate(&wheel_pid[i], wheel_speed_ref, speed_rad_s);
        torque_square_sum += wheel_torque[i] * wheel_torque[i];
        speed_square_sum += speed_rad_s * speed_rad_s;
        mechanical_power_w += wheel_torque[i] * speed_rad_s;
    }

    /* 摩擦菱形与功率二次约束下的力矩优化。 */
    const float friction_torque = CHASSIS_FRICTION_COEFFICIENT * CHASSIS_MASS_KG * CHASSIS_GRAVITY_MPS2
        * CHASSIS_WHEEL_RADIUS_M / 4.0f;
    power_coeffs[0] = 4.0f * CHASSIS_POWER_K1;
    power_coeffs[1] = 0.0f;
    power_coeffs[2] = 4.0f * CHASSIS_POWER_K1;
    power_coeffs[3] = lf_ratio * (feedback.motors[0].speed_rad_s - feedback.motors[2].speed_rad_s
                                  + 2.0f * CHASSIS_POWER_K1 * (wheel_torque[0] - wheel_torque[2]))
        + lb_ratio * (feedback.motors[1].speed_rad_s - feedback.motors[3].speed_rad_s
                      + 2.0f * CHASSIS_POWER_K1 * (wheel_torque[1] - wheel_torque[3]));
    power_coeffs[4] = spin_sign
        * (2.0f * CHASSIS_POWER_K1 * (wheel_torque[0] + wheel_torque[1] + wheel_torque[2] + wheel_torque[3])
           + feedback.motors[0].speed_rad_s + feedback.motors[1].speed_rad_s
           + feedback.motors[2].speed_rad_s + feedback.motors[3].speed_rad_s);
    power_coeffs[5] = CHASSIS_POWER_K1 * torque_square_sum + mechanical_power_w
        + CHASSIS_POWER_K2 * speed_square_sum + CHASSIS_POWER_NO_LOAD_W - power_limit_w;
    const qcp_point_t solved = qcp_solve((qcp_point_t){1.0f, 1.0f}, translation_torque, fabsf(spin_torque),
                                         friction_torque / fmaxf(fabsf(lf_ratio), fabsf(lb_ratio)),
                                         friction_torque, power_coeffs, &qcp_workspace);
    const float solved_spin_torque = solved.y * spin_sign;

    /* 将 QCP 摩擦/功率裁剪状态反馈给整车速度环，实现外部条件积分抗饱和。 */
    const bool trans_sat = (translation_torque > 0.0f) && (solved.x + 1e-4f < translation_torque);
    const bool spin_sat = (fabsf(spin_torque) > 0.0f) && (solved.y + 1e-4f < fabsf(spin_torque));
    pid_calculator_set_ext_sat(&vx_pid, trans_sat ? sign_dir(vx_pid.output) : 0);
    pid_calculator_set_ext_sat(&vy_pid, trans_sat ? sign_dir(vy_pid.output) : 0);
    pid_calculator_set_ext_sat(&wz_pid, spin_sat ? sign_dir(wz_pid.output) : 0);

    float wheel_output[CHASSIS_MOTOR_COUNT] = {
        (lf_ratio * solved.x + solved_spin_torque + wheel_torque[0]) * CHASSIS_MOTOR_RAW_PER_NM,
        (lb_ratio * solved.x + solved_spin_torque + wheel_torque[1]) * CHASSIS_MOTOR_RAW_PER_NM,
        (-lf_ratio * solved.x + solved_spin_torque + wheel_torque[2]) * CHASSIS_MOTOR_RAW_PER_NM,
        (-lb_ratio * solved.x + solved_spin_torque + wheel_torque[3]) * CHASSIS_MOTOR_RAW_PER_NM,
    };
    float pre_protect_output[CHASSIS_MOTOR_COUNT];
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        pre_protect_output[i] = wheel_output[i];
    }

    if (power_unlimited)
    {
        chassis_power_protect(wheel_output, &feedback);
    }
    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        const bool wheel_sat = (fabsf(wheel_output[i]) >= CHASSIS_MOTOR_OUTPUT_LIMIT)
            || (fabsf(wheel_output[i]) + 1e-3f < fabsf(pre_protect_output[i]));
        pid_calculator_set_ext_sat(&wheel_pid[i], wheel_sat ? sign_dir(pre_protect_output[i]) : 0);
    }

    publish_diag(mode, behavior, power_unlimited, false);
    if (!chassis_port_send(wheel_output))
    {
        reset_control();
        return false;
    }
    return true;
}

void chassis_get_diag(chassis_diag_t *out)
{
    if (out == NULL)
    {
        return;
    }
    const uint32_t packed = diag_packed;
    out->mode = (chassis_mode_t)(packed & 0xFFU);
    out->behavior = (chassis_behavior_t)((packed >> 8U) & 0xFFU);
    out->power_unlimited = (packed & (1UL << 16U)) != 0UL;
    out->zero_cmd_path = (packed & (1UL << 17U)) != 0UL;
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
        pid_calculator_reset(&hold_pid[i]);
    }
    spin_stuck_cycles = 0U;
    spin_cooldown_cycles = 0U;
    hold_active = false;
    auto_hold_cycles = 0U;
    auto_hold_active = false;
    chassis_power_reset();
}

static chassis_velocity_t measure_velocity(const chassis_feedback_t *feedback)
{
    return (chassis_velocity_t){
        .vx = (-feedback->motors[0].speed_rad_s - feedback->motors[1].speed_rad_s
            + feedback->motors[2].speed_rad_s + feedback->motors[3].speed_rad_s) * VELOCITY_SCALE,
        .vy = (feedback->motors[0].speed_rad_s - feedback->motors[1].speed_rad_s
            - feedback->motors[2].speed_rad_s + feedback->motors[3].speed_rad_s) * VELOCITY_SCALE,
        .wz = (feedback->motors[0].speed_rad_s + feedback->motors[1].speed_rad_s
            + feedback->motors[2].speed_rad_s + feedback->motors[3].speed_rad_s)
            / SPIN_LEVER * VELOCITY_SCALE,
    };
}

static chassis_behavior_t select_free_behavior(const chassis_command_t *command, const chassis_feedback_t *feedback)
{
    if (CHASSIS_AUTO_HOLD_ENABLE == 0 || command->remote_lost || !feedback->position_valid
        || command->stick_x != 0.0f || command->stick_y != 0.0f || command->stick_wz != 0.0f)
    {
        auto_hold_cycles = 0U;
        auto_hold_active = false;
        return CHASSIS_BEHAVIOR_DIRECT;
    }

    /* 已切入自动驻车后保持滞回锁轮，仅在摇杆非零、离开自由模式或位置无效时立即退出。 */
    if (auto_hold_active)
    {
        return CHASSIS_BEHAVIOR_HOLD;
    }

    const chassis_velocity_t measured = measure_velocity(feedback);
    const bool low_speed = (fabsf(measured.vx) < CHASSIS_AUTO_HOLD_VX_MPS)
        && (fabsf(measured.vy) < CHASSIS_AUTO_HOLD_VY_MPS)
        && (fabsf(measured.wz) < CHASSIS_AUTO_HOLD_WZ_RAD_S);
    if (!low_speed)
    {
        auto_hold_cycles = 0U;
        return CHASSIS_BEHAVIOR_DIRECT;
    }

    if (++auto_hold_cycles >= auto_hold_confirm_limit)
    {
        auto_hold_cycles = auto_hold_confirm_limit;
        auto_hold_active = true;
        return CHASSIS_BEHAVIOR_HOLD;
    }
    return CHASSIS_BEHAVIOR_DIRECT;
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

static chassis_behavior_t resolve_target(chassis_mode_t mode, const chassis_command_t *command,
                           const chassis_feedback_t *feedback, chassis_velocity_t *target)
{
    chassis_behavior_t behavior;
    chassis_request_t request;

    if (mode != CHASSIS_FREE_UNLIMITED)
    {
        auto_hold_cycles = 0U;
        auto_hold_active = false;
    }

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
        behavior = select_free_behavior(command, feedback);
        request.vx = command->stick_x * CHASSIS_MAX_TRANSLATION_MPS;
        request.vy = command->stick_y * CHASSIS_MAX_TRANSLATION_MPS;
        request.wz = command->stick_wz * CHASSIS_MAX_ANGULAR_RAD_S;
        request.target_yaw = 0.0f;
        break;

    case CHASSIS_FOLLOW_UNLIMITED:
        behavior = CHASSIS_BEHAVIOR_SPIN_VARIABLE;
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

    if (mode != CHASSIS_STOP && command->remote_lost)
    {
        auto_hold_cycles = 0U;
        auto_hold_active = false;
        behavior = CHASSIS_BEHAVIOR_HOLD;
    }

    /* 依赖世界系的行为：全自动仅要求世界航向新鲜对齐（不因本地 IMU 异常拉停），遥控等模式仍要求本地 IMU 有效。 */
    const bool heading_ready = (mode == CHASSIS_AUTO) ? feedback->heading_aligned : feedback->imu_valid;
    if (behavior != CHASSIS_BEHAVIOR_STOP && behavior != CHASSIS_BEHAVIOR_HOLD && behavior != CHASSIS_BEHAVIOR_DIRECT
        && behavior != CHASSIS_BEHAVIOR_GIMBAL_FOLLOW && !heading_ready)
    {
        behavior = CHASSIS_BEHAVIOR_STOP;
    }

    update_spin_watchdog(behavior, feedback);

    switch (behavior)
    {
    case CHASSIS_BEHAVIOR_STOP:
        target->vx = 0.0f;
        target->vy = 0.0f;
        target->wz = 0.0f;
        return CHASSIS_BEHAVIOR_STOP;

    case CHASSIS_BEHAVIOR_HOLD:
        target->vx = 0.0f;
        target->vy = 0.0f;
        target->wz = 0.0f;
        return CHASSIS_BEHAVIOR_HOLD;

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
        target->wz = pid_calculator_update_error(&follow_pid, request.target_yaw, feedback->chassis_yaw,
            remainderf(request.target_yaw - feedback->chassis_yaw, TWO_PI));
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
        target->wz = pid_calculator_update_error(&follow_pid, -feedback->gimbal_yaw_offset,
            feedback->gimbal_yaw_angle, yaw_error);
        break;
    }

    default:
        target->vx = 0.0f;
        target->vy = 0.0f;
        target->wz = 0.0f;
        return CHASSIS_BEHAVIOR_STOP;
    }

    const float speed = hypotf(target->vx, target->vy);
    if (speed > CHASSIS_MAX_TRANSLATION_MPS)
    {
        target->vx *= CHASSIS_MAX_TRANSLATION_MPS / speed;
        target->vy *= CHASSIS_MAX_TRANSLATION_MPS / speed;
    }
    return behavior;
}
