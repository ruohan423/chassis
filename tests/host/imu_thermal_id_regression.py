#!/usr/bin/env python3
"""IMU 宽温区温漂标定前端（imu_thermal_id.c）与离线辨识脚本（tools/imu_thermal_id.py）联合回归。"""
from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import imu_thermal_id as tid  # noqa: E402


TIM_STUB = r"""
#ifndef TEST_TIM_H
#define TEST_TIM_H
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { uint32_t arr; uint32_t ccr1; } TIM_HandleTypeDef;

#define TIM_CHANNEL_1 0U
extern TIM_HandleTypeDef htim10;

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare);
uint32_t __HAL_TIM_GET_AUTORELOAD(const TIM_HandleTypeDef *htim);
#endif
"""

C_TEST_SOURCE = r"""
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bias_config.h"
#include "heater.h"
#include "imu_calib_config.h"
#include "imu_thermal_id.h"
#include "tim.h"

TIM_HandleTypeDef htim10 = {.arr = 1999U, .ccr1 = 0U};

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return HAL_OK;
}

void __HAL_TIM_SET_COMPARE(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t compare)
{
    (void)channel;
    htim->ccr1 = compare;
}

uint32_t __HAL_TIM_GET_AUTORELOAD(const TIM_HandleTypeDef *htim)
{
    return htim->arr;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    assert(heater_init());
    imu_thermal_id_init(1000.0f);

    assert(imu_thermal_id_log.header.magic == IMU_THERMAL_ID_MAGIC);
    assert(imu_thermal_id_log.header.state == IMU_THERMAL_ID_RECORDING);
    assert(imu_thermal_id_ctrl.log_addr == (uintptr_t)&imu_thermal_id_log);
    assert(imu_thermal_id_ctrl.log_size_bytes == sizeof(imu_thermal_id_log));

    const float acc_still[3] = {0.0f, 0.0f, GRAVITY_MS2};
    const float acc_bump[3] = {0.0f, 0.0f, GRAVITY_MS2 + 2.0f};

    /* 窗口 0（0..999 ms）：1 kHz 交替 +-0.01 rad/s，验证逐样本平方和 std == 0.01 而非 0，且捕捉温度跳变沿。 */
    imu_thermal_id_push_temp(0U, 26.000f, true, 500.0f, false, false);
    for (uint32_t ms = 0U; ms < 1000U; ms++)
    {
        const float gx = (ms % 2U == 0U) ? 0.01f : -0.01f;
        const float gyr[3] = {gx, 0.002f, -0.003f};
        imu_thermal_id_push_gyro(ms, gyr, false);
        imu_thermal_id_push_accel(acc_still);
        if (ms == 500U)
        {
            imu_thermal_id_push_temp(ms, 26.125f, true, 520.0f, false, false);
        }
    }

    /* 窗口 1（1000..1999 ms）：注入一次 2 m/s² 加速度冲击 -> FLAG_ACC_MOTION 置位。 */
    for (uint32_t ms = 1000U; ms < 2000U; ms++)
    {
        const float gyr[3] = {0.001f, 0.002f, -0.003f};
        imu_thermal_id_push_gyro(ms, gyr, false);
        imu_thermal_id_push_accel((ms == 1200U) ? acc_bump : acc_still);
        if (ms == 1500U)
        {
            imu_thermal_id_push_temp(ms, 26.250f, true, 480.0f, false, false);
        }
    }

    /* 窗口 2（2000..2999 ms）：SWD 写 target_temp_c = 0.0f -> 自然降温模式，加热 PWM 关断。 */
    imu_thermal_id_ctrl.target_temp_c = 0.0f;
    for (uint32_t ms = 2000U; ms < 3000U; ms++)
    {
        const float gyr[3] = {0.001f, 0.002f, -0.003f};
        imu_thermal_id_push_gyro(ms, gyr, false);
        imu_thermal_id_push_accel(acc_still);
        if (ms == 2250U)
        {
            heater_status_t hst;
            assert(heater_update(26.250f, 0.25f));
            heater_get_status(&hst);
            assert(hst.last_output == 0.0f && htim10.ccr1 == 0U);
            imu_thermal_id_push_temp(ms, 26.250f, true, hst.last_output, false, hst.temp_in_tol);
        }
    }

    /* 窗口 3：测试超限目标 70 °C 被安全钳位至 55 °C，再发 STOP 冻结到 DONE。 */
    imu_thermal_id_ctrl.target_temp_c = 70.0f;
    const float gyr_end[3] = {0.001f, 0.002f, -0.003f};
    imu_thermal_id_push_gyro(3000U, gyr_end, false);
    assert(fabsf(imu_thermal_id_live.target_temp_c - (TEMP_LIMIT_C - 5.0f)) < 1e-4f);
    imu_thermal_id_push_temp(3000U, 26.250f, true, 100.0f, false, false);

    imu_thermal_id_ctrl.cmd = IMU_THERMAL_ID_CMD_STOP;
    imu_thermal_id_push_gyro(3050U, gyr_end, false);
    assert(imu_thermal_id_log.header.state == IMU_THERMAL_ID_DONE);
    assert(imu_thermal_id_log.header.count == 4U);

    /* 检验窗口 0 逐样本标准差与温度跳变沿。 */
    const imu_thermal_id_sample_t *s0 = &imu_thermal_id_log.samples[0];
    assert(fabsf(s0->gyr_mean_x) < 1e-5f);
    assert(fabsf(s0->gyr_std_x - 0.01f) < 1e-4f);
    assert(s0->gyr_count == 1000U);
    assert((s0->flags & IMU_THERMAL_ID_FLAG_TEMP_EDGE) != 0U);
    assert(s0->temp_edge_tick_ms == 500U);
    assert((s0->flags & IMU_THERMAL_ID_FLAG_ACC_MOTION) == 0U);

    /* 检验窗口 1 运动检测与窗口 2 主动降温标志。 */
    assert((imu_thermal_id_log.samples[1].flags & IMU_THERMAL_ID_FLAG_ACC_MOTION) != 0U);
    assert(imu_thermal_id_log.samples[1].acc_dev_cmps2 >= 195U);
    assert((imu_thermal_id_log.samples[2].flags & IMU_THERMAL_ID_FLAG_PASSIVE_COOL) != 0U);
    assert(imu_thermal_id_log.samples[2].heater_out_mean == 0U);

    /* 验证 CMD_EXIT 恢复默认目标并置位退出请求。 */
    imu_thermal_id_ctrl.cmd = IMU_THERMAL_ID_CMD_EXIT;
    imu_thermal_id_push_gyro(3100U, gyr_end, false);
    assert(imu_thermal_id_exit_requested());
    assert(fabsf(imu_thermal_id_live.target_temp_c - TEMP_TARGET_C) < 1e-4f);

    /* 导出原始内存布局为 .bin 供 Python 侧校验二进制契约一致。 */
    FILE *fp = fopen(argv[1], "wb");
    assert(fp != NULL);
    const size_t nbytes = sizeof(imu_thermal_id_header_t)
        + imu_thermal_id_log.header.count * sizeof(imu_thermal_id_sample_t);
    assert(fwrite(&imu_thermal_id_log, 1U, nbytes, fp) == nbytes);
    fclose(fp);
    return 0;
}
"""


def build_synthetic_sweep(
    path: Path,
    k_heat: tuple[float, float, float],
    k_cool: tuple[float, float, float],
    b0: tuple[float, float, float] = (0.004, -0.002, 0.005),
    noise_std: float = 4e-5,
    seed: int = 42,
    inject_motion: bool = True,
) -> Path:
    rng = np.random.default_rng(seed)
    ref_c = 36.0
    n_heat = 200
    n_cool = 200
    total = n_heat + n_cool
    t_true_heat = np.linspace(24.0, 52.0, n_heat)
    t_true_cool = np.linspace(52.0, 26.0, n_cool)
    t_true = np.concatenate((t_true_heat, t_true_cool))

    # 模拟 1.28 s 刷新 + 0.125 °C/LSB 阶梯量化，延迟约 0.76 s
    t_meas = np.empty(total, dtype=np.float64)
    edge_ticks = np.zeros(total, dtype=np.uint32)
    last_q = math.floor(t_true[0] * 8.0 + 0.5) / 8.0
    last_refresh_s = -10.0
    for i in range(total):
        t_center = i + 0.5
        if t_center - last_refresh_s >= 1.28:
            # ZOH 采样自 t_center - 0.125s 的物理温度
            src_idx = max(0, min(total - 1, int(round(t_center - 0.125 - 0.5))))
            q = math.floor(t_true[src_idx] * 8.0 + 0.5) / 8.0
            last_refresh_s = t_center
            if abs(q - last_q) >= 0.05:
                edge_ticks[i] = int(round(t_center * 1000.0))
                last_q = q
        t_meas[i] = last_q

    samples = []
    for i in range(total):
        is_cool = i >= n_heat
        kt = k_cool if is_cool else k_heat
        dT = t_true[i] - ref_c
        gyr = [b0[a] + kt[a] * dT + float(rng.normal(0.0, noise_std)) for a in range(3)]
        flags = tid.FLAG_TEMP_VALID
        if edge_ticks[i] != 0:
            flags |= tid.FLAG_TEMP_EDGE
        if is_cool:
            flags |= tid.FLAG_PASSIVE_COOL
        acc_dev_cm = 5
        g_std = [0.002, 0.002, 0.002]
        if inject_motion and i in (30, 31, 250):
            # 注入强冲击异常窗，应被 static_valid_mask 彻底剔除
            gyr = [0.5, -0.5, 0.8]
            flags |= tid.FLAG_ACC_MOTION
            acc_dev_cm = 220
            g_std = [0.15, 0.15, 0.15]
        samples.append(
            (
                i * 1000,
                int(edge_ticks[i]),
                gyr[0],
                gyr[1],
                gyr[2],
                g_std[0],
                g_std[1],
                g_std[2],
                float(t_meas[i]),
                999,
                1000,
                0 if is_cool else 1200,
                acc_dev_cm,
                flags,
            )
        )

    header = tid.ThermalIdHeader(
        magic=tid.TMID_MAGIC,
        version=tid.TMID_VERSION,
        header_size=tid.HEADER_SIZE,
        sample_size=tid.SAMPLE_SIZE,
        capacity=1400,
        count=len(samples),
        window_ms=1000,
        state=2,
        start_tick_ms=0,
        stop_tick_ms=total * 1000,
        dropped_gyro=0,
        temp_edge_total=int(np.count_nonzero(edge_ticks)),
        ref_temp_target_c=ref_c,
        heater_out_max=1999.0,
        gyro_rate_hz=1000.0,
        run_id=1,
    )
    path.write_bytes(tid.pack_thermal_bytes(header, samples))
    return path


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="sentry-thermal-id-") as tmp:
        d = Path(tmp)
        (d / "tim.h").write_text(TIM_STUB, encoding="utf-8")
        (d / "test.c").write_text(C_TEST_SOURCE, encoding="utf-8")
        c_bin = d / "thermal_id_c_test"
        dump_bin = d / "c_dump.bin"

        cmd = [
            "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-fno-pie", "-no-pie",
            "-DIMU_THERMAL_ID_ENABLE=1U",
            "-DCHASSIS_POWER_ID_ENABLE=0U",
            "-I", str(d),
            "-I", str(ROOT / "user/control/imu"),
            "-I", str(ROOT / "user/control/heater"),
            "-I", str(ROOT / "user/control/chassis"),
            "-I", str(ROOT / "user/calib"),
            "-I", str(ROOT / "user/calib/imu_calib"),
            "-I", str(ROOT / "user/calib/imu_thermal"),
            str(ROOT / "user/control/heater/heater.c"),
            str(ROOT / "user/calib/imu_thermal/imu_thermal_id.c"),
            str(d / "test.c"),
            "-lm", "-o", str(c_bin),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(c_bin), str(dump_bin)], check=True)

        # 验证 Python 端无损解析 C 端真实 CCMRAM 结构体二进制输出
        c_run = tid.load_thermal_dump(dump_bin)
        assert c_run.header.count == 4
        assert abs(float(c_run.gyr_std[0, 0]) - 0.01) < 1e-4
        assert abs(float(c_run.temp_edge_tick_ms[0]) - 500.0) < 1e-3
        vm = tid.static_valid_mask(c_run)
        assert bool(vm[0]) is True and bool(vm[1]) is False and bool(vm[2]) is True

        # 场景 A：真实温漂 + 升/降温往返 + 1.28 s 阶梯量化 + 运动异常窗剔除
        true_kt = (1.8e-4, -1.2e-4, 2.6e-4)
        sweep_path = build_synthetic_sweep(d / "sweep_ok.bin", true_kt, true_kt, seed=11)
        run_ok = tid.load_thermal_dump(sweep_path)
        for mode in ("shift", "edge"):
            res = tid.identify_thermal_drift([run_ok], align_mode=mode)
            assert res["n_valid"] == 397  # 400 - 3 个运动异常窗
            for a_idx, ax in enumerate(res["axes"]):
                assert abs(ax.k_t - true_kt[a_idx]) < 1.5e-5, f"mode={mode} axis={ax.axis} got={ax.k_t}"
                assert ax.hysteresis_ok is True
                assert ax.recommend_write is True

        # 校验看板 Markdown + SVG 与 CSV 导出
        dash_dir = d / "dash"
        md_path = tid.write_thermal_dashboard([run_ok], res, dash_dir)
        assert md_path.exists() and (dash_dir / "_charts/thermal_drift_z.svg").exists()
        assert "Gyro Z" in md_path.read_text(encoding="utf-8")
        csv_path = d / "sweep_ok.csv"
        tid.export_csv(run_ok, csv_path)
        assert len(csv_path.read_text(encoding="utf-8").splitlines()) == 401

        # 场景 B：纯噪声无温漂 -> 拒绝写入补偿（95% CI 含 0）
        zero_path = build_synthetic_sweep(d / "sweep_zero.bin", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), noise_std=2e-4, seed=22)
        res_zero = tid.identify_thermal_drift([tid.load_thermal_dump(zero_path)])
        for ax in res_zero["axes"]:
            assert ax.recommend_write is False

        # 场景 C：显著升/降温回滞（升温斜率 3e-4 vs 降温 0.5e-4）-> 拒签回滞检验
        hyst_path = build_synthetic_sweep(
            d / "sweep_hyst.bin",
            (3.0e-4, 3.0e-4, 3.0e-4),
            (0.5e-4, 0.5e-4, 0.5e-4),
            seed=33,
        )
        res_hyst = tid.identify_thermal_drift([tid.load_thermal_dump(hyst_path)])
        for ax in res_hyst["axes"]:
            assert ax.hysteresis_ok is False
            assert ax.recommend_write is False

    print("IMU 温漂标定回归: C前端(逐样本std/跳变沿/运动检测/扫温安全钳位/二进制布局) + 离线辨识(显著性/回滞/看板导出) 全部通过")


if __name__ == "__main__":
    main()
