#include "chassis_power_id.h"

#if CHASSIS_POWER_ID_ENABLE

#include <math.h>
#include <string.h>

#include "pid.h"

_Static_assert(CHASSIS_POWER_ID_DECIMATION >= 1U && CHASSIS_POWER_ID_DECIMATION <= 250U,
               "功率标定窗口聚合周期数须在 1..250 内");
_Static_assert(sizeof(chassis_power_id_header_t) == 64U, "功率标定文件头须为 64 字节");
_Static_assert(sizeof(chassis_power_id_sample_t) == 40U, "功率标定单条样本须为 40 字节");
_Static_assert(sizeof(chassis_power_id_live_t) == 52U, "功率标定实时遥测块须为 52 字节");
_Static_assert(sizeof(chassis_power_id_log_t) <= 65536U, "功率标定缓冲不得超过 64 KiB CCMRAM");

#if defined(__arm__) && defined(__GNUC__)
#define POWER_ID_CCMRAM_ATTR __attribute__((section(".ccmram"), aligned(4)))
#else
#define POWER_ID_CCMRAM_ATTR
#endif

/* 位于 CCMRAM（STM32F407 上为 0x10000000，不可 DMA 访问），仅 Chassis_Task 写入；
 * 启动汇编不对 .ccmram 清零，须由 chassis_power_id_init() 显式初始化。 */
chassis_power_id_log_t chassis_power_id_log POWER_ID_CCMRAM_ATTR;
chassis_power_id_ctrl_t chassis_power_id_ctrl;
chassis_power_id_live_t chassis_power_id_live;

typedef struct
{
    uint32_t tick_start_ms;
    uint32_t tick_end_ms;
    float p_cap_sum;
    float p_ref_sum;
    float fdb_sq_sum;
    float fdb_w_sum;
    float cmd_sq_sum;
    float cmd_w_sum;
    float w_sq_sum;
    uint32_t cycles;
    uint8_t valid_count;
    uint8_t flags;
    uint8_t motor_age_max_ms;
    uint8_t peak_temp_c;
    uint8_t cap_age_ms;
    uint8_t cap_energy;
    uint16_t cap_rx_seq;
    uint8_t mode_behavior;
} window_accum_t;

static window_accum_t window_accum;
static bool id_initialized;
static bool has_prev_cap_seq;
static uint32_t prev_cap_seq;
static uint32_t active_decimation = CHASSIS_POWER_ID_DECIMATION;
static bool live_has_cap_seq;
static uint32_t live_last_cap_seq;
static uint32_t live_last_cap_rx_tick;
static bool exit_requested;

static uint32_t clamp_decimation(uint32_t value)
{
    if (value < 1U)
    {
        return 1U;
    }
    if (value > 250U)
    {
        return 250U;
    }
    return value;
}

static void sync_ctrl_mirror(void)
{
    chassis_power_id_ctrl.state = chassis_power_id_log.header.state;
    chassis_power_id_ctrl.count = chassis_power_id_log.header.count;
    chassis_power_id_ctrl.run_id = chassis_power_id_log.header.run_id;
    chassis_power_id_live.state = (uint8_t)chassis_power_id_log.header.state;
    chassis_power_id_live.progress_pct = (chassis_power_id_log.header.count * 100U) / CHASSIS_POWER_ID_CAPACITY;
}

static void reset_window(void)
{
    memset(&window_accum, 0, sizeof(window_accum));
    /* 全窗布尔属性初始置位，窗内任一拍不满足即清零。 */
    window_accum.flags = CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE
        | CHASSIS_POWER_ID_FLAG_CAP_ONLINE
        | CHASSIS_POWER_ID_FLAG_CAP_NO_ERROR
        | CHASSIS_POWER_ID_FLAG_CAP_OUTPUT_ON;
}

static void reset_log_for_state(chassis_power_id_state_t next_state, uint32_t tick, bool increment_run)
{
    const float period_s = chassis_power_id_log.header.period_s;
    const uint32_t next_run = increment_run ? (chassis_power_id_log.header.run_id + 1U) : chassis_power_id_log.header.run_id;
    active_decimation = clamp_decimation(chassis_power_id_ctrl.decimation);
    chassis_power_id_ctrl.decimation = active_decimation;

    memset(&chassis_power_id_log.header, 0, sizeof(chassis_power_id_log.header));
    chassis_power_id_log.header.magic = CHASSIS_POWER_ID_MAGIC;
    chassis_power_id_log.header.version = CHASSIS_POWER_ID_VERSION;
    chassis_power_id_log.header.header_size = sizeof(chassis_power_id_header_t);
    chassis_power_id_log.header.sample_size = sizeof(chassis_power_id_sample_t);
    chassis_power_id_log.header.capacity = CHASSIS_POWER_ID_CAPACITY;
    chassis_power_id_log.header.decimation = active_decimation;
    chassis_power_id_log.header.state = (uint32_t)next_state;
    chassis_power_id_log.header.start_tick_ms = (next_state == CHASSIS_POWER_ID_RECORDING) ? tick : 0U;
    chassis_power_id_log.header.stop_tick_ms = 0U;
    chassis_power_id_log.header.period_s = period_s;
    chassis_power_id_log.header.raw_per_nm = CHASSIS_MOTOR_RAW_PER_NM;
    chassis_power_id_log.header.reduction_ratio = CHASSIS_MOTOR_REDUCTION_RATIO;
    chassis_power_id_log.header.run_id = next_run;

    reset_window();
    has_prev_cap_seq = false;
    prev_cap_seq = 0U;
    sync_ctrl_mirror();
}

static void flush_window(void)
{
    if (window_accum.cycles == 0U || chassis_power_id_log.header.count >= CHASSIS_POWER_ID_CAPACITY)
    {
        reset_window();
        return;
    }

    chassis_power_id_sample_t *dst = &chassis_power_id_log.samples[chassis_power_id_log.header.count];
    const uint32_t span = window_accum.tick_end_ms - window_accum.tick_start_ms;
    dst->tick_start_ms = window_accum.tick_start_ms;

    if (window_accum.valid_count > 0U)
    {
        const float inv_n = 1.0f / (float)window_accum.valid_count;
        dst->p_cap_w = window_accum.p_cap_sum * inv_n;
        dst->sum_tau_fdb_sq = window_accum.fdb_sq_sum * inv_n;
        dst->sum_tau_fdb_w = window_accum.fdb_w_sum * inv_n;
        dst->sum_tau_cmd_sq = window_accum.cmd_sq_sum * inv_n;
        dst->sum_tau_cmd_w = window_accum.cmd_w_sum * inv_n;
        dst->sum_w_sq = window_accum.w_sq_sum * inv_n;
        const float p_ref_scaled = float_constrain(window_accum.p_ref_sum * inv_n * 32.0f, -32768.0f, 32767.0f);
        dst->p_ref_q5 = (int16_t)float_rounding(p_ref_scaled);
    }
    else
    {
        dst->p_cap_w = 0.0f;
        dst->sum_tau_fdb_sq = 0.0f;
        dst->sum_tau_fdb_w = 0.0f;
        dst->sum_tau_cmd_sq = 0.0f;
        dst->sum_tau_cmd_w = 0.0f;
        dst->sum_w_sq = 0.0f;
        dst->p_ref_q5 = 0;
    }

    dst->cap_rx_seq = window_accum.cap_rx_seq;
    dst->cap_age_ms = window_accum.cap_age_ms;
    dst->motor_age_max_ms = window_accum.motor_age_max_ms;
    dst->flags = window_accum.flags;
    dst->cap_energy = window_accum.cap_energy;
    dst->window_span_ms = (uint8_t)(span > 255U ? 255U : span);
    dst->valid_count = window_accum.valid_count;
    dst->peak_temp_c = window_accum.peak_temp_c;
    dst->mode_behavior = window_accum.mode_behavior;

    chassis_power_id_log.header.count++;
    reset_window();
}

static void finish_recording(uint32_t tick)
{
    if (window_accum.cycles > 0U && chassis_power_id_log.header.count < CHASSIS_POWER_ID_CAPACITY)
    {
        flush_window();
    }
    chassis_power_id_log.header.state = (uint32_t)CHASSIS_POWER_ID_DONE;
    chassis_power_id_log.header.stop_tick_ms = tick;
    sync_ctrl_mirror();
}

static void update_live_telemetry(uint32_t tick, chassis_mode_t mode, chassis_behavior_t behavior,
                                  bool power_unlimited, bool zero_cmd_path,
                                  bool all_motors_online, bool cmd_saturated, uint8_t peak_temp_c,
                                  float fdb_sq, float fdb_w, float w_sq,
                                  const chassis_power_id_input_t *feedback)
{
    uint8_t live_flags = 0U;
    if (all_motors_online)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE;
    }
    if (feedback->supercap_online)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_CAP_ONLINE;
    }
    if (feedback->supercap_allow)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_CAP_NO_ERROR;
    }
    if (feedback->supercap_enabled)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_CAP_OUTPUT_ON;
    }
    if (power_unlimited)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_UNLIMITED;
    }
    if (zero_cmd_path)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_ZERO_CMD;
    }
    if (cmd_saturated)
    {
        live_flags |= CHASSIS_POWER_ID_FLAG_CMD_SATURATED;
    }

    uint8_t cap_age_u8 = 255U;
    if (feedback->supercap_online)
    {
        const uint32_t cap_age = tick - feedback->supercap_rx_tick;
        cap_age_u8 = (uint8_t)(cap_age > 255U ? 255U : cap_age);
        if (live_has_cap_seq && feedback->supercap_rx_seq != live_last_cap_seq)
        {
            live_flags |= CHASSIS_POWER_ID_FLAG_CAP_UPDATED;
            const uint32_t d_seq = feedback->supercap_rx_seq - live_last_cap_seq;
            const uint32_t d_tick = feedback->supercap_rx_tick - live_last_cap_rx_tick;
            if (d_seq > 0U && d_seq <= 100U && d_tick > 0U && d_tick <= 500U)
            {
                const float inst_hz = 1000.0f * (float)d_seq / (float)d_tick;
                if (chassis_power_id_live.cap_hz_est <= 0.0f)
                {
                    chassis_power_id_live.cap_hz_est = inst_hz;
                }
                else
                {
                    chassis_power_id_live.cap_hz_est += 0.2f * (inst_hz - chassis_power_id_live.cap_hz_est);
                }
            }
            live_last_cap_seq = feedback->supercap_rx_seq;
            live_last_cap_rx_tick = feedback->supercap_rx_tick;
        }
        else if (!live_has_cap_seq)
        {
            live_last_cap_seq = feedback->supercap_rx_seq;
            live_last_cap_rx_tick = feedback->supercap_rx_tick;
            live_has_cap_seq = true;
        }
    }
    else
    {
        chassis_power_id_live.cap_hz_est = 0.0f;
        live_has_cap_seq = false;
    }

    const float pk1 = isfinite(chassis_power_id_ctrl.preview_k1) ? chassis_power_id_ctrl.preview_k1 : CHASSIS_POWER_K1;
    const float pk2 = isfinite(chassis_power_id_ctrl.preview_k2) ? chassis_power_id_ctrl.preview_k2 : CHASSIS_POWER_K2;
    const float pp0 = isfinite(chassis_power_id_ctrl.preview_p0) ? chassis_power_id_ctrl.preview_p0 : CHASSIS_POWER_NO_LOAD_W;
    const float p_model = pk1 * fdb_sq + fdb_w + pk2 * w_sq + pp0;

    chassis_power_id_live.p_cap_w = feedback->chassis_power_w;
    chassis_power_id_live.p_ref_w = feedback->referee_power_w;
    chassis_power_id_live.p_model_w = p_model;
    chassis_power_id_live.p_err_w = feedback->supercap_online ? (feedback->chassis_power_w - p_model) : 0.0f;
    chassis_power_id_live.p_mech_w = fdb_w;
    chassis_power_id_live.sum_tau_sq = fdb_sq;
    chassis_power_id_live.sum_w_sq = w_sq;
    chassis_power_id_live.tick_ms = tick;
    chassis_power_id_live.cap_rx_seq = feedback->supercap_rx_seq;
    chassis_power_id_live.cap_age_ms = cap_age_u8;
    chassis_power_id_live.motor_age_max_ms = feedback->motor_age_max_ms;
    chassis_power_id_live.peak_temp_c = peak_temp_c;
    chassis_power_id_live.cap_energy = feedback->cap_energy;
    chassis_power_id_live.flags = live_flags;
    chassis_power_id_live.mode = (uint8_t)mode;
    chassis_power_id_live.behavior = (uint8_t)behavior;
}

void chassis_power_id_init(float period_s)
{
    if (!id_initialized)
    {
        /* 仅首次上电初始化，避免运行时 CAN 重试清空已录完冻结的数据。 */
        memset(&chassis_power_id_log, 0, sizeof(chassis_power_id_log));
        memset(&chassis_power_id_ctrl, 0, sizeof(chassis_power_id_ctrl));
        memset(&chassis_power_id_live, 0, sizeof(chassis_power_id_live));
        chassis_power_id_log.header.period_s = period_s;
        chassis_power_id_ctrl.trigger_mode = (uint32_t)CHASSIS_POWER_ID_TRIG_AUTO_ACTIVE;
        chassis_power_id_ctrl.decimation = CHASSIS_POWER_ID_DECIMATION;
        chassis_power_id_ctrl.preview_k1 = CHASSIS_POWER_K1;
        chassis_power_id_ctrl.preview_k2 = CHASSIS_POWER_K2;
        chassis_power_id_ctrl.preview_p0 = CHASSIS_POWER_NO_LOAD_W;
        chassis_power_id_ctrl.log_addr = (uintptr_t)&chassis_power_id_log;
        chassis_power_id_ctrl.log_size_bytes = (uint32_t)sizeof(chassis_power_id_log);
        live_has_cap_seq = false;
        exit_requested = false;
        reset_log_for_state(CHASSIS_POWER_ID_ARMED, 0U, false);
        id_initialized = true;
    }
    else
    {
        exit_requested = false;
        chassis_power_id_log.header.period_s = period_s;
        sync_ctrl_mirror();
    }
}

void chassis_power_id_note_missed(uint32_t missed_cycles)
{
    if (id_initialized && chassis_power_id_log.header.state == (uint32_t)CHASSIS_POWER_ID_RECORDING)
    {
        chassis_power_id_log.header.dropped_cycles += missed_cycles;
        chassis_power_id_log.header.total_cycles += missed_cycles;
    }
}

bool chassis_power_id_exit_requested(void)
{
    return exit_requested;
}

void chassis_power_id_record(uint32_t tick, chassis_mode_t mode, chassis_behavior_t behavior,
                             bool power_unlimited, bool zero_cmd_path,
                             const chassis_power_id_input_t *feedback,
                             const float wheel_output[CHASSIS_MOTOR_COUNT])
{
    if (!id_initialized)
    {
        return;
    }

    bool all_motors_online = true;
    bool cmd_saturated = false;
    uint8_t peak_temp_c = 0U;
    float fdb_sq = 0.0f;
    float fdb_w = 0.0f;
    float cmd_sq = 0.0f;
    float cmd_w = 0.0f;
    float w_sq = 0.0f;

    for (uint32_t i = 0U; i < CHASSIS_MOTOR_COUNT; i++)
    {
        if (!feedback->motors[i].online)
        {
            all_motors_online = false;
        }
        if (feedback->motors[i].temperature_c > peak_temp_c)
        {
            peak_temp_c = feedback->motors[i].temperature_c;
        }
        const float omega = feedback->motors[i].speed_rad_s;
        const float tau_fdb = (float)feedback->motors[i].torque_current / CHASSIS_MOTOR_RAW_PER_NM;
        float cmd_raw = 0.0f;
        if (!zero_cmd_path && feedback->motors[i].online)
        {
            if (isfinite(wheel_output[i]))
            {
                cmd_raw = float_constrain(wheel_output[i], -CHASSIS_MOTOR_OUTPUT_LIMIT, CHASSIS_MOTOR_OUTPUT_LIMIT);
                if (fabsf(wheel_output[i]) >= CHASSIS_MOTOR_OUTPUT_LIMIT)
                {
                    cmd_saturated = true;
                }
            }
            else
            {
                cmd_saturated = true;
            }
        }
        const float tau_cmd = cmd_raw / CHASSIS_MOTOR_RAW_PER_NM;

        fdb_sq += tau_fdb * tau_fdb;
        fdb_w += tau_fdb * omega;
        cmd_sq += tau_cmd * tau_cmd;
        cmd_w += tau_cmd * omega;
        w_sq += omega * omega;
    }

    /* 无论是否处于录制态，始终刷新实时遥测块，供 EmberProbe 曲线图与 Studio 看板实时观察。 */
    update_live_telemetry(tick, mode, behavior, power_unlimited, zero_cmd_path,
                          all_motors_online, cmd_saturated, peak_temp_c,
                          fdb_sq, fdb_w, w_sq, feedback);

    const uint32_t cmd = chassis_power_id_ctrl.cmd;
    if (cmd != (uint32_t)CHASSIS_POWER_ID_CMD_NONE)
    {
        chassis_power_id_ctrl.cmd = (uint32_t)CHASSIS_POWER_ID_CMD_NONE;
        if (cmd == (uint32_t)CHASSIS_POWER_ID_CMD_START)
        {
            reset_log_for_state(CHASSIS_POWER_ID_RECORDING, tick, true);
        }
        else if (cmd == (uint32_t)CHASSIS_POWER_ID_CMD_ARM)
        {
            reset_log_for_state(CHASSIS_POWER_ID_ARMED, tick, false);
            return;
        }
        else if (cmd == (uint32_t)CHASSIS_POWER_ID_CMD_STOP)
        {
            if (chassis_power_id_log.header.state == (uint32_t)CHASSIS_POWER_ID_RECORDING)
            {
                finish_recording(tick);
            }
            return;
        }
        else if (cmd == (uint32_t)CHASSIS_POWER_ID_CMD_EXIT)
        {
            if (chassis_power_id_log.header.state == (uint32_t)CHASSIS_POWER_ID_RECORDING)
            {
                finish_recording(tick);
            }
            exit_requested = true;
            return;
        }
    }

    if (chassis_power_id_log.header.state == (uint32_t)CHASSIS_POWER_ID_ARMED)
    {
        const uint32_t trig = chassis_power_id_ctrl.trigger_mode;
        const bool auto_trigger = (trig == (uint32_t)CHASSIS_POWER_ID_TRIG_AUTO_ACTIVE) && (mode != CHASSIS_STOP);
        const bool immediate_trigger = (trig == (uint32_t)CHASSIS_POWER_ID_TRIG_IMMEDIATE);
        if (!auto_trigger && !immediate_trigger)
        {
            return;
        }
        reset_log_for_state(CHASSIS_POWER_ID_RECORDING, tick, true);
    }

    if (chassis_power_id_log.header.state != (uint32_t)CHASSIS_POWER_ID_RECORDING)
    {
        return;
    }

    if (window_accum.cycles == 0U)
    {
        window_accum.tick_start_ms = tick;
    }
    window_accum.tick_end_ms = tick;
    window_accum.cycles++;
    chassis_power_id_log.header.total_cycles++;

    if (!all_motors_online)
    {
        window_accum.flags &= (uint8_t)~CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE;
    }
    if (!feedback->supercap_online)
    {
        window_accum.flags &= (uint8_t)~CHASSIS_POWER_ID_FLAG_CAP_ONLINE;
    }
    if (!feedback->supercap_allow)
    {
        window_accum.flags &= (uint8_t)~CHASSIS_POWER_ID_FLAG_CAP_NO_ERROR;
    }
    if (!feedback->supercap_enabled)
    {
        window_accum.flags &= (uint8_t)~CHASSIS_POWER_ID_FLAG_CAP_OUTPUT_ON;
    }
    if (power_unlimited)
    {
        window_accum.flags |= CHASSIS_POWER_ID_FLAG_UNLIMITED;
    }
    else
    {
        window_accum.flags &= (uint8_t)~CHASSIS_POWER_ID_FLAG_UNLIMITED;
    }
    if (zero_cmd_path)
    {
        window_accum.flags |= CHASSIS_POWER_ID_FLAG_ZERO_CMD;
    }
    if (cmd_saturated)
    {
        window_accum.flags |= CHASSIS_POWER_ID_FLAG_CMD_SATURATED;
    }

    if (feedback->supercap_online)
    {
        if (!has_prev_cap_seq || feedback->supercap_rx_seq != prev_cap_seq)
        {
            window_accum.flags |= CHASSIS_POWER_ID_FLAG_CAP_UPDATED;
            prev_cap_seq = feedback->supercap_rx_seq;
            has_prev_cap_seq = true;
        }
        const uint32_t cap_age = tick - feedback->supercap_rx_tick;
        window_accum.cap_age_ms = (uint8_t)(cap_age > 255U ? 255U : cap_age);
    }
    else
    {
        window_accum.cap_age_ms = 255U;
    }

    window_accum.cap_rx_seq = (uint16_t)(feedback->supercap_rx_seq & 0xFFFFU);
    window_accum.cap_energy = feedback->cap_energy;
    if (feedback->motor_age_max_ms > window_accum.motor_age_max_ms)
    {
        window_accum.motor_age_max_ms = feedback->motor_age_max_ms;
    }
    if (peak_temp_c > window_accum.peak_temp_c)
    {
        window_accum.peak_temp_c = peak_temp_c;
    }
    window_accum.mode_behavior = (uint8_t)(((uint32_t)mode & 0x0FU) | (((uint32_t)behavior & 0x0FU) << 4U));

    const bool sample_valid = all_motors_online && feedback->supercap_online
        && isfinite(feedback->chassis_power_w) && isfinite(feedback->referee_power_w)
        && isfinite(fdb_sq) && isfinite(fdb_w) && isfinite(cmd_sq) && isfinite(cmd_w) && isfinite(w_sq);
    if (sample_valid)
    {
        window_accum.p_cap_sum += feedback->chassis_power_w;
        window_accum.p_ref_sum += feedback->referee_power_w;
        window_accum.fdb_sq_sum += fdb_sq;
        window_accum.fdb_w_sum += fdb_w;
        window_accum.cmd_sq_sum += cmd_sq;
        window_accum.cmd_w_sum += cmd_w;
        window_accum.w_sq_sum += w_sq;
        window_accum.valid_count++;
    }
    else
    {
        chassis_power_id_log.header.dropped_cycles++;
    }

    if (window_accum.cycles >= active_decimation)
    {
        flush_window();
        if (chassis_power_id_log.header.count >= CHASSIS_POWER_ID_CAPACITY)
        {
            finish_recording(tick);
            return;
        }
        sync_ctrl_mirror();
    }
}

#else

typedef int chassis_power_id_disabled_t;

#endif
