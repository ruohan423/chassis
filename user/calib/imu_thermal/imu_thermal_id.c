#include "imu_thermal_id.h"

#if IMU_THERMAL_ID_ENABLE

#include <math.h>
#include <string.h>

#include "chassis_power_config.h"
#include "heater.h"
#include "imu_calib_config.h"

_Static_assert(!(CHASSIS_POWER_ID_ENABLE && IMU_THERMAL_ID_ENABLE),
               "功率标定与 IMU 温漂标定共用 64 KiB CCMRAM，不可同时开启");
_Static_assert(IMU_THERMAL_ID_WINDOW_MS >= 100U && IMU_THERMAL_ID_WINDOW_MS <= 10000U,
               "温漂标定聚合窗口须在 100..10000 ms 内");
_Static_assert(sizeof(imu_thermal_id_header_t) == 64U, "温漂标定文件头须为 64 字节");
_Static_assert(sizeof(imu_thermal_id_sample_t) == 44U, "温漂标定单条样本须为 44 字节");
_Static_assert(sizeof(imu_thermal_id_live_t) == 44U, "温漂标定实时观测块须为 44 字节");
_Static_assert(sizeof(imu_thermal_id_log_t) <= 65536U, "温漂标定缓冲不得超过 64 KiB CCMRAM");

#if defined(__arm__) && defined(__GNUC__)
#define THERMAL_ID_CCMRAM_ATTR __attribute__((section(".ccmram"), aligned(4)))
#else
#define THERMAL_ID_CCMRAM_ATTR
#endif

/* 位于 CCMRAM（STM32F407 上为 0x10000000，不可 DMA 访问），仅 INS_Task 写入；
 * 启动汇编不对 .ccmram 清零，须由 imu_thermal_id_init() 显式初始化。 */
imu_thermal_id_log_t imu_thermal_id_log THERMAL_ID_CCMRAM_ATTR;
imu_thermal_id_ctrl_t imu_thermal_id_ctrl;
imu_thermal_id_live_t imu_thermal_id_live;

typedef struct
{
    uint32_t tick_start_ms;
    uint32_t tick_end_ms;
    uint32_t temp_edge_tick_ms;
    double gyr_sum[3];
    double gyr_sq_sum[3];
    double temp_sum;
    double heater_sum;
    uint32_t gyr_count;
    uint32_t temp_count;
    uint32_t heater_count;
    float acc_dev_max_mps2;
    uint8_t flags;
    bool started;
} thermal_win_t;

static thermal_win_t win;
static bool thermal_initialized;
static uint32_t active_window_ms = IMU_THERMAL_ID_WINDOW_MS;
static bool has_last_edge_temp;
static float last_edge_temp_c;
static float last_applied_target_c;
static float nominal_gyro_rate_hz = 1.0f / VQF_GYR_DT;
static bool exit_requested;

static uint32_t clamp_window_ms(uint32_t ms)
{
    if (ms < 100U)
    {
        return 100U;
    }
    if (ms > 10000U)
    {
        return 10000U;
    }
    return ms;
}

static void sync_ctrl_mirror(void)
{
    imu_thermal_id_ctrl.state = imu_thermal_id_log.header.state;
    imu_thermal_id_ctrl.count = imu_thermal_id_log.header.count;
    imu_thermal_id_ctrl.run_id = imu_thermal_id_log.header.run_id;
    imu_thermal_id_live.state = (uint8_t)imu_thermal_id_log.header.state;
    imu_thermal_id_live.progress_pct = (imu_thermal_id_log.header.count * 100U) / IMU_THERMAL_ID_CAPACITY;
}

static void reset_window(void)
{
    memset(&win, 0, sizeof(win));
}

static void apply_target_override(void)
{
    const float req = imu_thermal_id_ctrl.target_temp_c;
    if (isfinite(req) && fabsf(req - last_applied_target_c) < 1e-4f)
    {
        return;
    }
    heater_set_target_temp(req);
    if (!isfinite(req) || req < 0.0f)
    {
        last_applied_target_c = TEMP_TARGET_C;
        imu_thermal_id_live.target_temp_c = TEMP_TARGET_C;
    }
    else if (req == 0.0f)
    {
        last_applied_target_c = 0.0f;
        imu_thermal_id_live.target_temp_c = 0.0f;
    }
    else
    {
        const float clamped = fminf(fmaxf(req, 15.0f), TEMP_LIMIT_C - 5.0f);
        last_applied_target_c = clamped;
        imu_thermal_id_live.target_temp_c = clamped;
    }
}

static void start_new_run(uint32_t tick_ms)
{
    const uint32_t next_run = imu_thermal_id_log.header.run_id + 1U;
    active_window_ms = clamp_window_ms(imu_thermal_id_ctrl.window_ms);
    imu_thermal_id_ctrl.window_ms = active_window_ms;

    memset(&imu_thermal_id_log.header, 0, sizeof(imu_thermal_id_log.header));
    imu_thermal_id_log.header.magic = IMU_THERMAL_ID_MAGIC;
    imu_thermal_id_log.header.version = IMU_THERMAL_ID_VERSION;
    imu_thermal_id_log.header.header_size = sizeof(imu_thermal_id_header_t);
    imu_thermal_id_log.header.sample_size = sizeof(imu_thermal_id_sample_t);
    imu_thermal_id_log.header.capacity = IMU_THERMAL_ID_CAPACITY;
    imu_thermal_id_log.header.window_ms = active_window_ms;
    imu_thermal_id_log.header.state = (uint32_t)IMU_THERMAL_ID_RECORDING;
    imu_thermal_id_log.header.start_tick_ms = tick_ms;
    imu_thermal_id_log.header.ref_temp_target_c = TEMP_TARGET_C;
    imu_thermal_id_log.header.heater_out_max = HEATER_OUT_MAX;
    imu_thermal_id_log.header.gyro_rate_hz = nominal_gyro_rate_hz;
    imu_thermal_id_log.header.run_id = next_run;

    reset_window();
    sync_ctrl_mirror();
}

static void flush_window(void)
{
    if (!win.started || imu_thermal_id_log.header.count >= IMU_THERMAL_ID_CAPACITY)
    {
        reset_window();
        return;
    }

    imu_thermal_id_sample_t *dst = &imu_thermal_id_log.samples[imu_thermal_id_log.header.count];
    const uint32_t span = win.tick_end_ms - win.tick_start_ms;
    dst->tick_start_ms = win.tick_start_ms;
    dst->temp_edge_tick_ms = win.temp_edge_tick_ms;

    float std_max = 0.0f;
    float mean_axis[3] = {0.0f, 0.0f, 0.0f};
    float std_axis[3] = {0.0f, 0.0f, 0.0f};
    if (win.gyr_count > 0U)
    {
        const double inv_n = 1.0 / (double)win.gyr_count;
        for (uint32_t a = 0U; a < 3U; a++)
        {
            const double mean = win.gyr_sum[a] * inv_n;
            /* 逐样本平方和计算方差，绝不以均值平方替代平方均值。 */
            double var = win.gyr_sq_sum[a] * inv_n - mean * mean;
            if (var < 0.0)
            {
                var = 0.0;
            }
            mean_axis[a] = (float)mean;
            std_axis[a] = (float)sqrt(var);
            if (std_axis[a] > std_max)
            {
                std_max = std_axis[a];
            }
        }
        imu_thermal_id_live.gyr_mean_x = mean_axis[0];
        imu_thermal_id_live.gyr_mean_y = mean_axis[1];
        imu_thermal_id_live.gyr_mean_z = mean_axis[2];
    }
    dst->gyr_mean_x = mean_axis[0];
    dst->gyr_mean_y = mean_axis[1];
    dst->gyr_mean_z = mean_axis[2];
    dst->gyr_std_x = std_axis[0];
    dst->gyr_std_y = std_axis[1];
    dst->gyr_std_z = std_axis[2];

    dst->temp_mean_c = (win.temp_count > 0U) ? (float)(win.temp_sum / (double)win.temp_count) : imu_thermal_id_live.temp_c;
    dst->window_span_ms = (uint16_t)(span > 65535U ? 65535U : span);
    dst->gyr_count = (uint16_t)(win.gyr_count > 65535U ? 65535U : win.gyr_count);
    const float h_mean = (win.heater_count > 0U) ? (float)(win.heater_sum / (double)win.heater_count) : imu_thermal_id_live.heater_out;
    const float h_clamped = fminf(fmaxf(h_mean, 0.0f), 65535.0f);
    dst->heater_out_mean = (uint16_t)(h_clamped + 0.5f);

    const float dev_cm = win.acc_dev_max_mps2 * 100.0f;
    dst->acc_dev_cmps2 = (uint8_t)(dev_cm > 255.0f ? 255U : (uint32_t)(dev_cm + 0.5f));
    dst->flags = win.flags;

    imu_thermal_id_live.gyr_std_max = std_max;
    imu_thermal_id_live.acc_dev_cmps2 = dst->acc_dev_cmps2;
    imu_thermal_id_live.flags = dst->flags;

    imu_thermal_id_log.header.count++;
    reset_window();
}

static void finish_run(uint32_t tick_ms)
{
    if (win.started && win.gyr_count > 0U && imu_thermal_id_log.header.count < IMU_THERMAL_ID_CAPACITY)
    {
        flush_window();
    }
    imu_thermal_id_log.header.state = (uint32_t)IMU_THERMAL_ID_DONE;
    imu_thermal_id_log.header.stop_tick_ms = tick_ms;
    sync_ctrl_mirror();
}

static void process_cmd(uint32_t tick_ms)
{
    apply_target_override();
    const uint32_t cmd = imu_thermal_id_ctrl.cmd;
    if (cmd == (uint32_t)IMU_THERMAL_ID_CMD_NONE)
    {
        return;
    }
    imu_thermal_id_ctrl.cmd = (uint32_t)IMU_THERMAL_ID_CMD_NONE;
    if (cmd == (uint32_t)IMU_THERMAL_ID_CMD_START)
    {
        start_new_run(tick_ms);
    }
    else if (cmd == (uint32_t)IMU_THERMAL_ID_CMD_STOP)
    {
        if (imu_thermal_id_log.header.state == (uint32_t)IMU_THERMAL_ID_RECORDING)
        {
            finish_run(tick_ms);
        }
    }
    else if (cmd == (uint32_t)IMU_THERMAL_ID_CMD_EXIT)
    {
        if (imu_thermal_id_log.header.state == (uint32_t)IMU_THERMAL_ID_RECORDING)
        {
            finish_run(tick_ms);
        }
        heater_set_target_temp(-1.0f);
        last_applied_target_c = TEMP_TARGET_C;
        imu_thermal_id_live.target_temp_c = TEMP_TARGET_C;
        exit_requested = true;
    }
}

bool imu_thermal_id_exit_requested(void)
{
    return exit_requested;
}

void imu_thermal_id_init(float gyro_rate_hz)
{
    if (!thermal_initialized)
    {
        nominal_gyro_rate_hz = (isfinite(gyro_rate_hz) && gyro_rate_hz > 1.0f)
            ? gyro_rate_hz : (1.0f / VQF_GYR_DT);
        memset(&imu_thermal_id_log, 0, sizeof(imu_thermal_id_log));
        memset(&imu_thermal_id_ctrl, 0, sizeof(imu_thermal_id_ctrl));
        memset(&imu_thermal_id_live, 0, sizeof(imu_thermal_id_live));
        imu_thermal_id_ctrl.window_ms = IMU_THERMAL_ID_WINDOW_MS;
        imu_thermal_id_ctrl.target_temp_c = TEMP_TARGET_C;
        imu_thermal_id_ctrl.log_addr = (uintptr_t)&imu_thermal_id_log;
        imu_thermal_id_ctrl.log_size_bytes = (uint32_t)sizeof(imu_thermal_id_log);
        imu_thermal_id_live.target_temp_c = TEMP_TARGET_C;
        last_applied_target_c = TEMP_TARGET_C;
        has_last_edge_temp = false;
        last_edge_temp_c = 0.0f;
        exit_requested = false;
        /* 上电即自动开始冷机升温全程录制（~23.3 min），不错过上电冷态段。 */
        start_new_run(0U);
        thermal_initialized = true;
    }
}

void imu_thermal_id_push_gyro(uint32_t tick_ms, const float gyr[3], bool saturated)
{
    if (!thermal_initialized)
    {
        return;
    }
    imu_thermal_id_live.tick_ms = tick_ms;
    process_cmd(tick_ms);

    if (imu_thermal_id_log.header.state != (uint32_t)IMU_THERMAL_ID_RECORDING)
    {
        return;
    }

    if (!win.started)
    {
        win.tick_start_ms = tick_ms;
        win.tick_end_ms = tick_ms;
        win.started = true;
        if (imu_thermal_id_log.header.count == 0U && imu_thermal_id_log.header.start_tick_ms == 0U)
        {
            imu_thermal_id_log.header.start_tick_ms = tick_ms;
        }
    }

    if ((uint32_t)(tick_ms - win.tick_start_ms) >= active_window_ms)
    {
        flush_window();
        if (imu_thermal_id_log.header.count >= IMU_THERMAL_ID_CAPACITY)
        {
            finish_run(tick_ms);
            return;
        }
        sync_ctrl_mirror();
        win.tick_start_ms = tick_ms;
        win.started = true;
    }

    win.tick_end_ms = tick_ms;
    if (imu_thermal_id_live.target_temp_c == 0.0f)
    {
        win.flags |= IMU_THERMAL_ID_FLAG_PASSIVE_COOL;
    }
    if (saturated || !isfinite(gyr[0]) || !isfinite(gyr[1]) || !isfinite(gyr[2]))
    {
        win.flags |= IMU_THERMAL_ID_FLAG_GYRO_SAT;
        imu_thermal_id_log.header.dropped_gyro++;
        return;
    }

    for (uint32_t a = 0U; a < 3U; a++)
    {
        const double v = (double)gyr[a];
        win.gyr_sum[a] += v;
        win.gyr_sq_sum[a] += v * v;
    }
    win.gyr_count++;
}

void imu_thermal_id_push_accel(const float acc[3])
{
    if (!thermal_initialized || imu_thermal_id_log.header.state != (uint32_t)IMU_THERMAL_ID_RECORDING)
    {
        return;
    }
    if (!isfinite(acc[0]) || !isfinite(acc[1]) || !isfinite(acc[2]))
    {
        return;
    }
    const float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    const float dev = fabsf(norm - GRAVITY_MS2);
    if (dev > win.acc_dev_max_mps2)
    {
        win.acc_dev_max_mps2 = dev;
    }
    if (dev > CAL_ACC_TOL_MS2)
    {
        win.flags |= IMU_THERMAL_ID_FLAG_ACC_MOTION;
    }
}

void imu_thermal_id_push_temp(uint32_t tick_ms, float temp_c, bool valid,
                              float heater_output, bool heater_fault, bool temp_in_tol)
{
    if (!thermal_initialized)
    {
        return;
    }
    process_cmd(tick_ms);

    if (valid && isfinite(temp_c))
    {
        imu_thermal_id_live.temp_c = temp_c;
        if (!has_last_edge_temp)
        {
            has_last_edge_temp = true;
            last_edge_temp_c = temp_c;
        }
        else if (fabsf(temp_c - last_edge_temp_c) >= 0.05f)
        {
            /* BMI088 温度分辨率 0.125 °C/LSB，捕捉真实 1.28 s 片上刷新跳变沿时刻。 */
            last_edge_temp_c = temp_c;
            imu_thermal_id_live.temp_edge_count++;
            if (imu_thermal_id_log.header.state == (uint32_t)IMU_THERMAL_ID_RECORDING)
            {
                win.temp_edge_tick_ms = tick_ms;
                win.flags |= IMU_THERMAL_ID_FLAG_TEMP_EDGE;
                imu_thermal_id_log.header.temp_edge_total++;
            }
        }
    }
    if (isfinite(heater_output))
    {
        imu_thermal_id_live.heater_out = heater_output;
    }

    if (imu_thermal_id_log.header.state != (uint32_t)IMU_THERMAL_ID_RECORDING)
    {
        return;
    }
    if (valid && isfinite(temp_c))
    {
        win.temp_sum += (double)temp_c;
        win.temp_count++;
        win.flags |= IMU_THERMAL_ID_FLAG_TEMP_VALID;
    }
    if (isfinite(heater_output))
    {
        win.heater_sum += (double)heater_output;
        win.heater_count++;
    }
    if (heater_fault)
    {
        win.flags |= IMU_THERMAL_ID_FLAG_HEATER_FAULT;
    }
    if (temp_in_tol)
    {
        win.flags |= IMU_THERMAL_ID_FLAG_TEMP_IN_TOL;
    }
    else
    {
        win.flags &= (uint8_t)~IMU_THERMAL_ID_FLAG_TEMP_IN_TOL;
    }
}

#else

typedef int imu_thermal_id_disabled_t;

#endif
