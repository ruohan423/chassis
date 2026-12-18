#!/usr/bin/env python3
"""功率标定 CCMRAM 采集前端（C 源码 + ASan/UBSan）与离线辨识脚本（tools/chassis_power_id.py）联合回归。

覆盖：
1. CHASSIS_POWER_ID_DECIMATION=1 (500 Hz) 状态机（ARMED/自动触发/录满冻结/防重试清空/SWD CMD_START/CMD_STOP/CMD_ARM）；
2. CHASSIS_POWER_ID_DECIMATION=5 (100 Hz) 逐样本非线性特征先平方后聚合（验证 mean(tau^2) != mean(tau)^2）与缺帧统计；
3. C 端真实 supercap_update_status + chassis_port_feedback + chassis_power_id_record 产出 .bin dump，
   经 tools/chassis_power_id.py 端到端解包、0x052 帧率测量、+14 ms 延迟对齐、鲁棒约束拟合（含制动非线性与离群点）及留出集验证；
4. uint32 tick 回绕展开与 CSV 导出。
"""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import chassis_power_id as pid_tool  # noqa: E402
import chassis_power_id_studio as studio_tool  # noqa: E402


HARNESS_C = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chassis.h"
#include "chassis_port.h"
#include "chassis_power_config.h"
#include "chassis_power_id.h"
#include "super_capacitor.h"
#include "world_heading.h"
#include "world_heading_config.h"

#define configTICK_RATE_HZ 1000U
#define CAN_COMMUN_GIMBAL_TIMEOUT_MS 20U
#define TWO_PI 6.28318530718f
#define JUDGE_DATA_ROBOT_STATUS 0U
#define JUDGE_DATA_POWER_HEAT 1U

typedef uint32_t UBaseType_t;
static uint32_t clock_tick;
static unsigned critical_depth;

static uint32_t osKernelGetTickCount(void) { return clock_tick; }
static void taskENTER_CRITICAL(void) { critical_depth++; }
static void taskEXIT_CRITICAL(void) { assert(critical_depth > 0U); critical_depth--; }
static UBaseType_t taskENTER_CRITICAL_FROM_ISR(void) { critical_depth++; return 0U; }
static void taskEXIT_CRITICAL_FROM_ISR(UBaseType_t m) { (void)m; assert(critical_depth > 0U); critical_depth--; }

static const float motor_directions[4] = {1.0f, 1.0f, 1.0f, 1.0f};
static struct {
    struct { int16_t TorqueCurrent, Speed; uint8_t temp; int32_t Angle; uint16_t MchanicalAngle; } raw;
    bool has_feedback;
    uint32_t feedback_tick;
} motor_state[4];
static float last_send_output[4];
static uint32_t last_send_tick;
static uint32_t send_seq;

#include "super_capacitor.c"
#include "chassis_power_id.c"

/* 提取真实 chassis_port_get_snapshot 实现（与 PowerId_Task 完全同源） */
__CHASSIS_PORT_SNAPSHOT__

static void build_power_id_input(const float cmd_raw[4], chassis_power_id_input_t *out)
{
    for (uint32_t i = 0U; i < 4U; i++)
    {
        last_send_output[i] = cmd_raw[i];
    }
    last_send_tick = clock_tick;
    send_seq++;

    chassis_port_snapshot_t snap;
    supercap_data_t cap;
    chassis_port_get_snapshot(&snap);
    supercap_get_data(&cap);

    for (uint32_t i = 0U; i < 4U; i++)
    {
        out->motors[i] = snap.motors[i];
    }
    out->chassis_power_w = cap.chassis_power_w;
    out->referee_power_w = cap.referee_power_w;
    out->supercap_rx_tick = cap.rx_tick;
    out->supercap_rx_seq = cap.rx_seq;
    out->cap_energy = cap.cap_energy;
    out->motor_age_max_ms = snap.motor_age_max_ms;
    out->supercap_online = cap.online;
    out->supercap_allow = cap.online && !cap.error;
    out->supercap_enabled = out->supercap_allow && cap.output_on;
}

static void encode_supercap(uint8_t out[8], uint8_t status, float p_cap_w, float p_ref_w, uint16_t limit_w, uint8_t energy)
{
    int32_t c_raw = (int32_t)lroundf((p_cap_w + 256.0f) * 64.0f);
    int32_t r_raw = (int32_t)lroundf((p_ref_w + 256.0f) * 64.0f);
    if (c_raw < 0) c_raw = 0;
    if (c_raw > 65535) c_raw = 65535;
    if (r_raw < 0) r_raw = 0;
    if (r_raw > 65535) r_raw = 65535;
    out[0] = status;
    out[1] = (uint8_t)(c_raw & 0xFF);
    out[2] = (uint8_t)((c_raw >> 8) & 0xFF);
    out[3] = (uint8_t)(r_raw & 0xFF);
    out[4] = (uint8_t)((r_raw >> 8) & 0xFF);
    out[5] = (uint8_t)(limit_w & 0xFF);
    out[6] = (uint8_t)((limit_w >> 8) & 0xFF);
    out[7] = energy;
}

static void write_dump_file(const char *path)
{
    FILE *fp = fopen(path, "wb");
    assert(fp != NULL);
    const size_t written = fwrite(&chassis_power_id_log, 1U, sizeof(chassis_power_id_log), fp);
    assert(written == sizeof(chassis_power_id_log));
    assert(fclose(fp) == 0);
}

static void set_motors(const float omega[4], const float tau_fdb[4], uint8_t temp, uint32_t age_ms)
{
    const float rad_s_to_rpm = (30.0f * CHASSIS_MOTOR_REDUCTION_RATIO) / 3.14159265f;
    for (uint32_t i = 0U; i < 4U; i++)
    {
        motor_state[i].raw.Speed = (int16_t)lroundf(omega[i] * rad_s_to_rpm);
        motor_state[i].raw.TorqueCurrent = (int16_t)lroundf(tau_fdb[i] * CHASSIS_MOTOR_RAW_PER_NM);
        motor_state[i].raw.temp = temp;
        motor_state[i].raw.MchanicalAngle = 100U;
        motor_state[i].has_feedback = true;
        motor_state[i].feedback_tick = clock_tick - age_ms;
    }
}

#if CHASSIS_POWER_ID_DECIMATION == 1U

/* 模拟真实底盘功率曲线（含 +14 ms 超电延迟、100 Hz 0x052 上报、制动非线性与单点离群毛刺）。 */
static void run_synthetic_capture(const char *out_path, int scenario, uint32_t start_tick)
{
    const float k1_true = 4.35f;
    const float k2_true = 0.0062f;
    const float p0_true = 6.80f;
    const int lag_steps = 7; /* 7 * 2 ms = +14 ms */
    const int total_steps = 1620;
    float p_true_hist[1700];
    memset(p_true_hist, 0, sizeof(p_true_hist));

    clock_tick = start_tick;
    /* 重置为 START/ARM 测试 */
    if (scenario == 0)
    {
        /* 静止空载（CHASSIS_STOP + CMD_START 立即录制） */
        chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_START;
    }
    else
    {
        chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_ARM;
        /* 先在 STOP 下跑 5 拍确认不会误触发 */
        for (int k = 0; k < 5; k++)
        {
            float z[4] = {0};
            chassis_power_id_input_t inp;
            uint8_t frame[8];
            encode_supercap(frame, 0xC0U, p0_true, p0_true + 1.5f, 150U, 220U);
            supercap_update_status(frame);
            set_motors(z, z, 36U, 1U);
            build_power_id_input(z, &inp);
            chassis_power_id_record(clock_tick, CHASSIS_STOP, CHASSIS_BEHAVIOR_STOP, false, true, &inp, z);
            assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_ARMED);
            assert(chassis_power_id_ctrl.count == 0U);
            clock_tick += 2U;
        }
    }

    for (int k = 0; k < total_steps; k++)
    {
        const float t = (float)k * 0.002f;
        float omega[4] = {0};
        float tau_fdb[4] = {0};
        float cmd_raw[4] = {0};
        chassis_mode_t mode = CHASSIS_FREE_UNLIMITED;
        chassis_behavior_t beh = CHASSIS_BEHAVIOR_DIRECT;
        bool zero_cmd = false;

        if (scenario == 0)
        {
            /* 纯静止空载 */
            mode = CHASSIS_STOP;
            beh = CHASSIS_BEHAVIOR_STOP;
            zero_cmd = true;
        }
        else if (scenario == 1)
        {
            /* 悬空多档空转（高 ω²、极低 τ） */
            float w = (k < 500) ? 10.0f : ((k < 1050) ? 24.0f : -30.0f);
            for (int i = 0; i < 4; i++) { omega[i] = w; tau_fdb[i] = (w > 0 ? 0.08f : -0.08f); }
        }
        else if (scenario == 2)
        {
            /* 低速大扭矩 + 动态急加速/急停混合（含制动回馈区与单点离群点） */
            float w, tau;
            if (k < 450)
            {
                /* 低速大扭矩 */
                w = 1.5f + 1.0f * sinf(4.0f * t);
                tau = 1.8f + 1.2f * sinf(6.0f * t);
            }
            else if (k < 1150)
            {
                /* 强动态正驱动加速 */
                w = 14.0f + 10.0f * sinf(9.0f * t);
                tau = 1.2f + 1.1f * cosf(13.0f * t);
            }
            else
            {
                /* 制动回馈区（tau 与 omega 异号） */
                w = 18.0f;
                tau = -1.6f;
            }
            for (int i = 0; i < 4; i++) { omega[i] = w; tau_fdb[i] = tau; }
        }
        else
        {
            /* 独立验证集（变速小陀螺 + 急加速） */
            float w = 12.0f + 8.0f * sinf(7.5f * t + 0.7f);
            float tau = 1.0f + 0.9f * sinf(11.0f * t + 0.3f);
            mode = CHASSIS_SPIN;
            beh = CHASSIS_BEHAVIOR_SPIN_FAST;
            for (int i = 0; i < 4; i++) { omega[i] = w; tau_fdb[i] = tau; }
        }

        float sum_t2 = 0.0f, sum_tw = 0.0f, sum_w2 = 0.0f;
        for (int i = 0; i < 4; i++)
        {
            cmd_raw[i] = zero_cmd ? 0.0f : (tau_fdb[i] * CHASSIS_MOTOR_RAW_PER_NM);
            sum_t2 += tau_fdb[i] * tau_fdb[i];
            sum_tw += tau_fdb[i] * omega[i];
            sum_w2 += omega[i] * omega[i];
        }
        float p_inst = k1_true * sum_t2 + sum_tw + k2_true * sum_w2 + p0_true;
        /* 制动区故意注入非线性偏差，验证主拟合过滤制动区且不被污染 */
        if (sum_tw < -5.0f)
        {
            p_inst = p0_true + 0.35f * k1_true * sum_t2 + 12.0f;
        }
        /* 注入 3 个单点离群毛刺，验证 Huber 抗噪 */
        if (scenario == 2 && (k == 300 || k == 650 || k == 900))
        {
            p_inst += 140.0f;
        }
        p_true_hist[k] = p_inst;

        /* 模拟超电 0x052 每 10 ms（每 5 拍）更新一次，并带 +14 ms (lag_steps=7) 测量延迟 */
        if (k % 5 == 0)
        {
            const int src_idx = (k >= lag_steps) ? (k - lag_steps) : 0;
            uint8_t frame[8];
            encode_supercap(frame, 0xC0U, p_true_hist[src_idx], p_true_hist[src_idx] + 2.0f, 150U, 210U);
            supercap_update_status(frame);
        }

        set_motors(omega, tau_fdb, (uint8_t)(42U + (scenario == 3 ? 6U : 0U)), 1U);
        chassis_power_id_input_t inp;
        build_power_id_input(cmd_raw, &inp);
        chassis_power_id_record(clock_tick, mode, beh, mode == CHASSIS_FREE_UNLIMITED, zero_cmd, &inp, cmd_raw);

        if (scenario == 0 && k == 299)
        {
            /* 静止工况测试提前 CMD_STOP 冻结（300 拍 = 0.6 s） */
            chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_STOP;
            clock_tick += 2U;
            chassis_power_id_record(clock_tick, mode, beh, false, true, &inp, cmd_raw);
            assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_DONE);
            assert(chassis_power_id_ctrl.count == 300U);
            break;
        }
        clock_tick += 2U;
    }

    if (scenario != 0)
    {
        assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_DONE);
        assert(chassis_power_id_ctrl.count == CHASSIS_POWER_ID_CAPACITY);
        /* 再次调用 chassis_init 不得清空已录完冻结的缓冲 */
        const uint32_t saved_run = chassis_power_id_log.header.run_id;
        chassis_power_id_init(0.002f);
        assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_DONE);
        assert(chassis_power_id_ctrl.count == CHASSIS_POWER_ID_CAPACITY);
        assert(chassis_power_id_log.header.run_id == saved_run);
    }

    write_dump_file(out_path);
}

int main(int argc, char **argv)
{
    assert(argc == 5);
    chassis_power_id_init(0.002f);
    assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_ARMED);
    assert(chassis_power_id_ctrl.log_addr == (uintptr_t)&chassis_power_id_log);
    assert(chassis_power_id_ctrl.log_size_bytes == sizeof(chassis_power_id_log));

    run_synthetic_capture(argv[1], 0, 1000U);
    run_synthetic_capture(argv[2], 1, 20000U);
    /* 测试 uint32 tick 回绕（跨 0xFFFFFFFF） */
    run_synthetic_capture(argv[3], 2, 0xFFFFFF00U);
    run_synthetic_capture(argv[4], 3, 50000U);

    /* 验证实时遥测块 chassis_power_id_live 与免重烧 preview_* / decimation 动态切换。 */
    assert(fabsf(chassis_power_id_live.cap_hz_est - 100.0f) < 10.0f);
    assert(chassis_power_id_live.progress_pct == 100U);
    chassis_power_id_ctrl.preview_k1 = 4.35f;
    chassis_power_id_ctrl.preview_k2 = 0.0062f;
    chassis_power_id_ctrl.preview_p0 = 6.80f;
    chassis_power_id_ctrl.decimation = 5U;
    chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_START;
    for (int k = 0; k < 5; k++)
    {
        float w[4] = {10.0f, 10.0f, 10.0f, 10.0f};
        float t[4] = {1.0f, 1.0f, 1.0f, 1.0f};
        float cmd[4] = {t[0] * CHASSIS_MOTOR_RAW_PER_NM, t[1] * CHASSIS_MOTOR_RAW_PER_NM,
                        t[2] * CHASSIS_MOTOR_RAW_PER_NM, t[3] * CHASSIS_MOTOR_RAW_PER_NM};
        uint8_t frame[8];
        const float p_exp = 4.35f * 4.0f + 40.0f + 0.0062f * 400.0f + 6.80f;
        encode_supercap(frame, 0xC0U, p_exp, p_exp, 150U, 210U);
        supercap_update_status(frame);
        set_motors(w, t, 45U, 1U);
        chassis_power_id_input_t inp;
        build_power_id_input(cmd, &inp);
        chassis_power_id_record(clock_tick, CHASSIS_FREE_UNLIMITED, CHASSIS_BEHAVIOR_DIRECT, true, false, &inp, cmd);
        clock_tick += 2U;
    }
    assert(chassis_power_id_log.header.decimation == 5U);
    assert(chassis_power_id_log.header.count == 1U);
    assert(fabsf(chassis_power_id_live.p_err_w) < 0.25f);

    /* 验证 CMD_EXIT 触发独立任务退出标志。 */
    chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_EXIT;
    chassis_power_id_input_t exit_inp;
    float z_exit[4] = {0};
    build_power_id_input(z_exit, &exit_inp);
    chassis_power_id_record(clock_tick, CHASSIS_STOP, CHASSIS_BEHAVIOR_STOP, false, true, &exit_inp, z_exit);
    assert(chassis_power_id_exit_requested());

    assert(critical_depth == 0U);
    puts("C-500Hz: 状态机/防清空/回绕/4组合成录制/实时预览与免重烧分频切换全部通过");
    return 0;
}

#else

/* decimation = 5 (100 Hz) 验证逐样本先平方后聚合，以及单拍掉线统计。 */
int main(int argc, char **argv)
{
    assert(argc == 2);
    chassis_power_id_init(0.002f);
    clock_tick = 1000U;
    chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_START;

    /* 窗 0（5 拍）：tau 在 +2 Nm 与 -2 Nm 间交替，平均 tau 接近 0，但 mean(sum(tau^2)) 必须等于 4 * 4 = 16 Nm^2！ */
    const float signs[5] = {1.0f, -1.0f, 1.0f, -1.0f, 1.0f};
    for (int k = 0; k < 5; k++)
    {
        uint8_t frame[8];
        encode_supercap(frame, 0xC0U, 50.0f, 48.0f, 150U, 200U);
        supercap_update_status(frame);
        float w[4] = {10.0f, -10.0f, 10.0f, -10.0f};
        float t[4] = {2.0f * signs[k], 2.0f * signs[k], 2.0f * signs[k], 2.0f * signs[k]};
        float cmd[4] = {t[0] * CHASSIS_MOTOR_RAW_PER_NM, t[1] * CHASSIS_MOTOR_RAW_PER_NM,
                        t[2] * CHASSIS_MOTOR_RAW_PER_NM, t[3] * CHASSIS_MOTOR_RAW_PER_NM};
        set_motors(w, t, 40U, 2U);
        chassis_power_id_input_t inp;
        build_power_id_input(cmd, &inp);
        chassis_power_id_record(clock_tick, CHASSIS_FREE, CHASSIS_BEHAVIOR_DIRECT, false, false, &inp, cmd);
        clock_tick += 2U;
    }
    assert(chassis_power_id_log.header.count == 1U);
    const chassis_power_id_sample_t *s0 = &chassis_power_id_log.samples[0];
    assert(s0->valid_count == 5U);
    assert(s0->window_span_ms == 8U);
    assert(fabsf(s0->sum_tau_fdb_sq - 16.0f) < 0.05f);
    assert(fabsf(s0->sum_tau_cmd_sq - 16.0f) < 1e-3f);
    assert(fabsf(s0->sum_w_sq - 400.0f) < 1.0f);
    assert((s0->flags & CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE) != 0U);
    assert((s0->flags & CHASSIS_POWER_ID_FLAG_CAP_ONLINE) != 0U);

    /* 窗 1（5 拍）：其中 1 拍单轮离线 -> valid_count=4，dropped_cycles=1，MOTORS_ONLINE 清零。 */
    for (int k = 0; k < 5; k++)
    {
        uint8_t frame[8];
        encode_supercap(frame, 0xC0U, 20.0f, 20.0f, 150U, 200U);
        supercap_update_status(frame);
        float w[4] = {5.0f, 5.0f, 5.0f, 5.0f};
        float t[4] = {0.5f, 0.5f, 0.5f, 0.5f};
        float cmd[4] = {t[0] * CHASSIS_MOTOR_RAW_PER_NM, t[1] * CHASSIS_MOTOR_RAW_PER_NM,
                        t[2] * CHASSIS_MOTOR_RAW_PER_NM, t[3] * CHASSIS_MOTOR_RAW_PER_NM};
        set_motors(w, t, 40U, 1U);
        if (k == 2)
        {
            motor_state[1].feedback_tick = clock_tick - 100U; /* 超时离线 */
        }
        chassis_power_id_input_t inp;
        build_power_id_input(cmd, &inp);
        chassis_power_id_record(clock_tick, CHASSIS_FREE, CHASSIS_BEHAVIOR_DIRECT, false, false, &inp, cmd);
        clock_tick += 2U;
    }
    assert(chassis_power_id_log.header.count == 2U);
    assert(chassis_power_id_log.header.dropped_cycles == 1U);
    assert(chassis_power_id_log.samples[1].valid_count == 4U);
    assert((chassis_power_id_log.samples[1].flags & CHASSIS_POWER_ID_FLAG_MOTORS_ONLINE) == 0U);

    chassis_power_id_ctrl.cmd = CHASSIS_POWER_ID_CMD_STOP;
    chassis_power_id_input_t stop_inp;
    float z[4] = {0};
    build_power_id_input(z, &stop_inp);
    chassis_power_id_record(clock_tick, CHASSIS_STOP, CHASSIS_BEHAVIOR_STOP, false, true, &stop_inp, z);
    assert(chassis_power_id_ctrl.state == CHASSIS_POWER_ID_DONE);
    write_dump_file(argv[1]);
    assert(critical_depth == 0U);
    puts("C-100Hz: 逐样本先平方后聚合与缺帧统计通过");
    return 0;
}

#endif
'''


def extract(path: str, signature: str) -> str:
    text = (ROOT / path).read_text(encoding="utf-8")
    start = text.index(signature + "\n{")
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def compile_and_run(tmp: Path, decimation: int, args: list[str]) -> None:
    src_text = HARNESS_C.replace(
        "__CHASSIS_PORT_SNAPSHOT__",
        extract(
            "user/control/chassis/chassis_port.c",
            "void chassis_port_get_snapshot(chassis_port_snapshot_t *out)",
        ),
    )
    for hdr in ("cmsis_os2.h", "FreeRTOS.h", "task.h"):
        (tmp / hdr).write_text("/* host stub */\n", encoding="utf-8")
    src = tmp / f"harness_d{decimation}.c"
    exe = tmp / f"harness_d{decimation}"
    src.write_text(src_text, encoding="utf-8")

    cmd = [
        "gcc",
        "-std=c11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fsanitize=address,undefined",
        "-DCHASSIS_POWER_ID_ENABLE=1",
        f"-DCHASSIS_POWER_ID_DECIMATION={decimation}U",
        f"-I{tmp}",
        f"-I{ROOT / 'user/control/chassis'}",
        f"-I{ROOT / 'user/calib'}",
        f"-I{ROOT / 'user/calib/power_id'}",
        f"-I{ROOT / 'user/module/supercapacitor'}",
        f"-I{ROOT / 'user/algorithm/pid'}",
        f"-I{ROOT / 'user/control/heading'}",
        str(src),
        str(ROOT / "user/algorithm/pid/pid.c"),
        "-lm",
        "-o",
        str(exe),
    ]
    subprocess.run(cmd, check=True)
    subprocess.run([str(exe), *args], check=True)


def main() -> None:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        f_idle = tmp / "idle.bin"
        f_air = tmp / "air.bin"
        f_dyn = tmp / "dyn.bin"
        f_val = tmp / "val.bin"
        f_dec5 = tmp / "dec5.bin"

        compile_and_run(tmp, 1, [str(f_idle), str(f_air), str(f_dyn), str(f_val)])
        compile_and_run(tmp, 5, [str(f_dec5)])

        runs_train = [pid_tool.load_dump(p) for p in (f_idle, f_air, f_dyn)]
        runs_val = [pid_tool.load_dump(f_val)]

        # 1) 验证 0x052 帧率测量（模拟 10 ms = 100 Hz）
        timing = pid_tool.summarize_supercap_timing(runs_train[2])
        assert timing["est_hz"] is not None and abs(timing["est_hz"] - 100.0) < 2.0, timing
        assert timing["median_dt_ms"] == 10.0, timing

        # 2) 验证延迟对齐 (+14 ms) 与 (k1, k2, P0) 辨识精度（含回绕、制动非线性、离群毛刺）
        for src in ("fdb", "cmd"):
            res = pid_tool.identify_power_model(
                train_runs=runs_train,
                val_runs=runs_val,
                source=src,
                delay_min_ms=-30,
                delay_max_ms=30,
                delay_step_ms=1,
            )
            assert abs(res.delay_ms - 14.0) <= 2.0, res
            assert abs(res.k1 - 4.35) < 0.08, res
            assert abs(res.k2 - 0.0062) < 0.0005, res
            assert abs(res.p_no_load_w - 6.80) < 0.35, res
            assert res.val_metrics is not None and res.val_metrics.rmse_w < 2.5, res
            assert res.regen_metrics is not None and res.regen_metrics.n_samples > 100, res
            assert res.cond_number < 20.0, res

        # 3) 验证固定 P0 分层辨识模式
        res_fixed = pid_tool.identify_power_model(
            train_runs=runs_train[1:],
            val_runs=runs_val,
            source="fdb",
            fixed_p0=6.80,
            delay_min_ms=-30,
            delay_max_ms=30,
        )
        assert abs(res_fixed.k1 - 4.35) < 0.08, res_fixed
        assert abs(res_fixed.k2 - 0.0062) < 0.0005, res_fixed

        # 4) 验证 decimation=5 解包、CLI inspect/fit/export-csv
        run_d5 = pid_tool.load_dump(f_dec5)
        assert run_d5.header.decimation == 5 and run_d5.header.count == 2
        assert abs(run_d5.sum_tau_fdb_sq[0] - 16.0) < 0.05

        csv_out = tmp / "dyn.csv"
        assert pid_tool.main(["export-csv", str(f_dyn), "-o", str(csv_out)]) == 0
        assert len(csv_out.read_text(encoding="utf-8").splitlines()) == 1601
        assert pid_tool.main(["inspect", str(f_idle), str(f_dyn)]) == 0
        assert pid_tool.main(["fit", str(f_idle), str(f_air), str(f_dyn), "--val", str(f_val), "--balanced"]) == 0

        # 5) 验证四象限覆盖评分、独立 HTML 报告与 VS Code 原生 DASHBOARD.md + SVG 生成
        cov = pid_tool.compute_coverage(runs_train)
        assert cov["score_pct"] == 100, cov
        html_out = tmp / "report.html"
        vis = studio_tool.export_standalone_report(html_out, [f_idle, f_air, f_dyn], [f_val])
        assert html_out.exists() and html_out.stat().st_size > 15000
        assert (tmp / "DASHBOARD.md").exists() and "<svg" in (tmp / "_charts/series.svg").read_text(encoding="utf-8")
        assert "<svg" in (tmp / "_charts/delay.svg").read_text(encoding="utf-8")
        assert abs(vis["k1"] - 4.35) < 0.10, vis
        assert len(vis["series"]["t"]) > 100

        # 6) 验证一阶低通滤波 (tau_lpf=12 ms) + 纯延迟联合辨识
        lpf_run = pid_tool.load_dump(f_dyn)
        p_inst = 4.35 * lpf_run.sum_tau_fdb_sq + lpf_run.sum_tau_fdb_w + 0.0062 * lpf_run.sum_w_sq + 6.80
        lpf_run.p_cap_w = pid_tool.apply_causal_lpf(lpf_run.t_center_ms, p_inst, 12.0)
        res_no_lpf = pid_tool.identify_power_model(
            [runs_train[0], runs_train[1], lpf_run], source="fdb", delay_min_ms=-15, delay_max_ms=15, lpf_tau_grid_ms=(0.0,)
        )
        res_lpf = pid_tool.identify_power_model(
            [runs_train[0], runs_train[1], lpf_run],
            source="fdb",
            delay_min_ms=-15,
            delay_max_ms=15,
            lpf_tau_grid_ms=(0.0, 6.0, 12.0, 18.0),
        )
        assert res_lpf.lpf_tau_ms > 0.0 and res_lpf.train_metrics.rmse_w < res_no_lpf.train_metrics.rmse_w, (res_no_lpf, res_lpf)
        assert abs(res_lpf.k1 - 4.35) < 0.08, res_lpf

        # 7) 验证 pack_dump_bytes 字节级往返一致性
        repacked = pid_tool.pack_dump_bytes(
            run_d5.header,
            [
                (
                    int(run_d5.tick_start_ms[i]),
                    float(run_d5.p_cap_w[i]),
                    float(run_d5.sum_tau_fdb_sq[i]),
                    float(run_d5.sum_tau_fdb_w[i]),
                    float(run_d5.sum_tau_cmd_sq[i]),
                    float(run_d5.sum_tau_cmd_w[i]),
                    float(run_d5.sum_w_sq[i]),
                    int(round(run_d5.p_ref_w[i] * 32.0)),
                    int(run_d5.cap_rx_seq[i]),
                    int(run_d5.cap_age_ms[i]),
                    int(run_d5.motor_age_max_ms[i]),
                    int(run_d5.flags[i]),
                    int(run_d5.cap_energy[i]),
                    int(run_d5.window_span_ms[i]),
                    int(run_d5.valid_count[i]),
                    int(run_d5.peak_temp_c[i]),
                    int(run_d5.mode[i]) | (int(run_d5.behavior[i]) << 4),
                )
                for i in range(run_d5.header.count)
            ],
        )
        f_repack = tmp / "repack.bin"
        f_repack.write_bytes(repacked)
        r_repack = pid_tool.load_dump(f_repack)
        assert r_repack.header.count == run_d5.header.count
        assert abs(r_repack.sum_tau_fdb_sq[0] - run_d5.sum_tau_fdb_sq[0]) < 1e-6

        # 8) 验证 VS Code 面板 <-> AI 协同会话持久化（session.json / rev / roles / save-report / power_id_cmd 离线回退）
        import json
        import shutil
        import power_id_cmd as cmd_tool

        sess_dir = tmp / "studio_session"
        sess_dir.mkdir()
        for src_p in (f_idle, f_air, f_dyn, f_val):
            shutil.copy2(src_p, sess_dir / src_p.name)
        ctx = studio_tool.StudioContext(sess_dir)
        rev0 = ctx.rev
        ctx.set_roles({"idle.bin": "train", "air.bin": "train", "dyn.bin": "train", "val.bin": "val"}, actor="UI")
        assert ctx.rev == rev0 + 1
        # AI 经 power_id_cmd 触发 fit（不重复指定文件名，自动继承 UI 持久化的 roles）
        assert cmd_tool.main(["--studio", "http://127.0.0.1:1", "--dir", str(sess_dir), "fit", "--source", "fdb"]) == 0
        sess_data = json.loads((sess_dir / "session.json").read_text(encoding="utf-8"))
        assert sess_data["summary"] is not None and abs(sess_data["summary"]["k1"] - 4.35) < 0.10
        assert any(ev["actor"] == "AI" for ev in sess_data["events"])
        assert (sess_dir / "DASHBOARD.md").exists()
        # 面板重新加载同一 session 后保存离线报告
        ctx2 = studio_tool.StudioContext(sess_dir)
        ctx2.fit({"actor": "UI"})
        saved = ctx2.save_reports_to_workspace()
        assert Path(saved["html"]).exists() and Path(saved["markdown"]).exists()

        print("PASS: 功率标定前端、一阶滤波延迟联合辨识、可视化工作台与人机双向同步回归全部通过")


if __name__ == "__main__":
    main()
