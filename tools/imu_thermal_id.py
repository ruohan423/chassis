#!/usr/bin/env python3
"""IMU 宽温区温漂 CCMRAM 录包无线拉取与离线辨识工具（遵循 local_imu_solution.md §5.3–5.4）。

对应固件 CCMRAM 采集前端：user/calib/imu_thermal/imu_thermal_id.h/.c
模型定义：
  - 单变量线性温补：omega_a(t) = b0_a + kT_a * (T(t + dt_lag) - T_ref)
  - 双变量热梯度对比：omega_a(t) = b0_a + kT_a * (T - T_ref) + kdT_a * (dT/dt)

写入判据（§5.4）：
  1. |kT| <= 0.001 rad/(s·°C)；
  2. 考虑一阶自相关有效样本数 N_eff 后的斜率 95% 置信区间不含 0（不使用 R² 门限）；
  3. 升温与降温两段斜率无显著回滞分歧；
  不满足任一条件时对应轴保持 0.0f，且任何写入参数均须经冷机运动 E4 复测验证。
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any, Sequence

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import emberprobe_bridge as ep  # noqa: E402
from emberprobe_ui_theme import (  # noqa: E402
    PALETTE,
    svg_esc,
    svg_frame_open,
    svg_grid,
    svg_polyline,
)

TMID_MAGIC = 0x44494D54
TMID_VERSION = 1
HEADER_FMT = "<12I3fI"
SAMPLE_FMT = "<2I7f3H2B"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)
assert HEADER_SIZE == 64
assert SAMPLE_SIZE == 44

FLAG_TEMP_VALID = 1 << 0
FLAG_TEMP_EDGE = 1 << 1
FLAG_HEATER_FAULT = 1 << 2
FLAG_GYRO_SAT = 1 << 3
FLAG_ACC_MOTION = 1 << 4
FLAG_PASSIVE_COOL = 1 << 5
FLAG_TEMP_IN_TOL = 1 << 6

STATE_NAMES = {0: "IDLE", 1: "RECORDING", 2: "DONE"}
AXES = ("X", "Y", "Z")


@dataclass(frozen=True)
class ThermalIdHeader:
    magic: int
    version: int
    header_size: int
    sample_size: int
    capacity: int
    count: int
    window_ms: int
    state: int
    start_tick_ms: int
    stop_tick_ms: int
    dropped_gyro: int
    temp_edge_total: int
    ref_temp_target_c: float
    heater_out_max: float
    gyro_rate_hz: float
    run_id: int


@dataclass
class ThermalIdRun:
    path: Path
    header: ThermalIdHeader
    tick_start_ms: np.ndarray
    t_center_s: np.ndarray
    temp_edge_tick_ms: np.ndarray
    gyr_mean: np.ndarray  # shape (N, 3)
    gyr_std: np.ndarray   # shape (N, 3)
    temp_mean_c: np.ndarray
    window_span_ms: np.ndarray
    gyr_count: np.ndarray
    heater_out_mean: np.ndarray
    acc_dev_mps2: np.ndarray
    flags: np.ndarray


@dataclass(frozen=True)
class AxisFitResult:
    axis: str
    b0_at_ref: float
    k_t: float
    k_t_se_eff: float
    ci95_lo: float
    ci95_hi: float
    k_t_heat: float | None
    k_t_cool: float | None
    k_t_with_dt: float
    k_dt: float
    rmse_raw: float
    rmse_linear: float
    rmse_with_dt: float
    n_samples: int
    n_eff: float
    lag1_rho: float
    significant: bool
    magnitude_ok: bool
    hysteresis_ok: bool
    recommend_write: bool
    recommended_k_t: float
    note: str


def unwrap_u32_ms(raw_ticks: np.ndarray) -> np.ndarray:
    if raw_ticks.size == 0:
        return np.empty(0, dtype=np.float64)
    diffs = (raw_ticks[1:].astype(np.int64) - raw_ticks[:-1].astype(np.int64)) & 0xFFFFFFFF
    diffs = np.where(diffs >= 0x80000000, diffs - 0x100000000, diffs)
    out = np.empty(raw_ticks.size, dtype=np.float64)
    out[0] = 0.0
    out[1:] = np.cumsum(diffs, dtype=np.float64)
    return out


def pack_thermal_bytes(header: ThermalIdHeader, samples: Sequence[tuple[Any, ...]]) -> bytes:
    buf = bytearray(HEADER_SIZE + len(samples) * SAMPLE_SIZE)
    struct.pack_into(
        HEADER_FMT,
        buf,
        0,
        header.magic,
        header.version,
        header.header_size,
        header.sample_size,
        header.capacity,
        len(samples),
        header.window_ms,
        header.state,
        header.start_tick_ms,
        header.stop_tick_ms,
        header.dropped_gyro,
        header.temp_edge_total,
        header.ref_temp_target_c,
        header.heater_out_max,
        header.gyro_rate_hz,
        header.run_id,
    )
    for i, rec in enumerate(samples):
        struct.pack_into(SAMPLE_FMT, buf, HEADER_SIZE + i * SAMPLE_SIZE, *rec)
    return bytes(buf)


def load_thermal_dump(path: Path) -> ThermalIdRun:
    raw = path.read_bytes()
    if len(raw) < HEADER_SIZE:
        raise ValueError(f"{path}: 文件小于 64 B 文件头")
    header = ThermalIdHeader(*struct.unpack_from(HEADER_FMT, raw, 0))
    if header.magic != TMID_MAGIC:
        raise ValueError(f"{path}: 魔数不匹配 (got 0x{header.magic:08X}, expect 0x{TMID_MAGIC:08X})")
    if header.version != TMID_VERSION or header.header_size != HEADER_SIZE or header.sample_size != SAMPLE_SIZE:
        raise ValueError(f"{path}: 版本或结构体尺寸不匹配")
    if header.count > header.capacity or len(raw) < HEADER_SIZE + header.count * SAMPLE_SIZE:
        raise ValueError(f"{path}: count={header.count} 非法或文件截断")

    n = header.count
    t_raw = np.empty(n, dtype=np.uint32)
    edge_raw = np.empty(n, dtype=np.uint32)
    gyr_mean = np.empty((n, 3), dtype=np.float64)
    gyr_std = np.empty((n, 3), dtype=np.float64)
    temp_mean = np.empty(n, dtype=np.float64)
    span_ms = np.empty(n, dtype=np.uint16)
    gyr_cnt = np.empty(n, dtype=np.uint16)
    heater_out = np.empty(n, dtype=np.float64)
    acc_dev = np.empty(n, dtype=np.float64)
    flags = np.empty(n, dtype=np.uint8)

    for i in range(n):
        rec = struct.unpack_from(SAMPLE_FMT, raw, HEADER_SIZE + i * SAMPLE_SIZE)
        t_raw[i] = rec[0]
        edge_raw[i] = rec[1]
        gyr_mean[i, 0] = rec[2]
        gyr_mean[i, 1] = rec[3]
        gyr_mean[i, 2] = rec[4]
        gyr_std[i, 0] = rec[5]
        gyr_std[i, 1] = rec[6]
        gyr_std[i, 2] = rec[7]
        temp_mean[i] = rec[8]
        span_ms[i] = rec[9]
        gyr_cnt[i] = rec[10]
        heater_out[i] = float(rec[11])
        acc_dev[i] = rec[12] / 100.0
        flags[i] = rec[13]

    t_ms = unwrap_u32_ms(t_raw)
    t_center_s = (t_ms + 0.5 * span_ms.astype(np.float64)) / 1000.0
    # 相对首拍的跳变沿时间（ms）
    edge_rel_ms = np.full(n, np.nan, dtype=np.float64)
    if n > 0:
        base_u32 = int(t_raw[0])
        has_edge = (flags & FLAG_TEMP_EDGE) != 0
        for i in np.flatnonzero(has_edge):
            diff = (int(edge_raw[i]) - base_u32) & 0xFFFFFFFF
            if diff >= 0x80000000:
                diff -= 0x100000000
            edge_rel_ms[i] = float(diff)

    return ThermalIdRun(
        path=path,
        header=header,
        tick_start_ms=t_ms,
        t_center_s=t_center_s,
        temp_edge_tick_ms=edge_rel_ms,
        gyr_mean=gyr_mean,
        gyr_std=gyr_std,
        temp_mean_c=temp_mean,
        window_span_ms=span_ms,
        gyr_count=gyr_cnt,
        heater_out_mean=heater_out,
        acc_dev_mps2=acc_dev,
        flags=flags,
    )


def static_valid_mask(run: ThermalIdRun, max_gyr_sigma: float = 0.0175, max_acc_dev: float = 0.5) -> np.ndarray:
    min_gyr = max(20, int(0.5 * run.header.window_ms * run.header.gyro_rate_hz / 1000.0))
    bad_flags = FLAG_HEATER_FAULT | FLAG_GYRO_SAT | FLAG_ACC_MOTION
    m = ((run.flags & FLAG_TEMP_VALID) != 0) & ((run.flags & bad_flags) == 0)
    m &= run.gyr_count >= min_gyr
    m &= np.all(np.isfinite(run.gyr_mean), axis=1) & np.all(np.isfinite(run.gyr_std), axis=1)
    m &= np.isfinite(run.temp_mean_c)
    m &= np.max(run.gyr_std, axis=1) <= max_gyr_sigma
    m &= run.acc_dev_mps2 <= max_acc_dev
    return m


def align_temperature(run: ThermalIdRun, mode: str = "shift", zoh_shift_s: float = 0.76) -> np.ndarray:
    """按 local_imu_solution.md §5.3 对齐 0.78 Hz 温度与 1 kHz 陀螺窗口中心。"""
    t_s = run.t_center_s
    temp = run.temp_mean_c
    if t_s.size < 2:
        return temp.copy()
    if mode == "edge":
        edges = np.flatnonzero(np.isfinite(run.temp_edge_tick_ms))
        if edges.size >= 3:
            t_knots = (run.temp_edge_tick_ms[edges] - 125.0) / 1000.0
            v_knots = temp[edges]
            keep = np.concatenate(([True], np.diff(t_knots) > 0.05))
            if np.count_nonzero(keep) >= 3:
                return np.interp(t_s, t_knots[keep], v_knots[keep])
    # 默认半周期平移（消除 1.28 s 片上刷新 + 0.25 s 轮询的 ~0.76 s ZOH 延迟）
    return np.interp(t_s + zoh_shift_s, t_s, temp)


def estimate_dtemp_dt(t_s: np.ndarray, temp_c: np.ndarray, half_win_s: float = 6.0) -> np.ndarray:
    """在 >= 12 s 窗口内做局部最小二乘斜率，规避 1.28 s 阶梯假导数。"""
    n = t_s.size
    out = np.zeros(n, dtype=np.float64)
    if n < 3:
        return out
    for i in range(n):
        lo = np.searchsorted(t_s, t_s[i] - half_win_s, side="left")
        hi = np.searchsorted(t_s, t_s[i] + half_win_s, side="right")
        if hi - lo < 3:
            continue
        ts = t_s[lo:hi] - t_s[i]
        vs = temp_c[lo:hi]
        denom = float(np.dot(ts, ts))
        if denom > 1e-6:
            out[i] = float(np.dot(ts, vs - np.mean(vs))) / denom
    return out


def _ols_slope(dt: np.ndarray, y: np.ndarray) -> tuple[float, float] | None:
    if dt.size < 8 or float(np.ptp(dt)) < 3.0:
        return None
    X = np.column_stack((np.ones_like(dt), dt))
    sol, _, _, _ = np.linalg.lstsq(X, y, rcond=None)
    return float(sol[0]), float(sol[1])


def identify_thermal_drift(
    runs: Sequence[ThermalIdRun],
    ref_temp_c: float | None = None,
    align_mode: str = "shift",
) -> dict[str, Any]:
    t_all: list[np.ndarray] = []
    dt_all: list[np.ndarray] = []
    gyr_all: list[np.ndarray] = []
    cool_all: list[np.ndarray] = []
    ref_c = ref_temp_c if ref_temp_c is not None else float(runs[0].header.ref_temp_target_c)

    for run in runs:
        vm = static_valid_mask(run)
        if np.count_nonzero(vm) < 5:
            continue
        t_aligned = align_temperature(run, mode=align_mode)
        dtemp = estimate_dtemp_dt(run.t_center_s, t_aligned, half_win_s=6.0)
        t_all.append(t_aligned[vm])
        dt_all.append(dtemp[vm])
        gyr_all.append(run.gyr_mean[vm])
        cool_all.append((run.flags[vm] & FLAG_PASSIVE_COOL) != 0)

    if not t_all:
        raise ValueError("有效静止温漂样本不足（请检查静止判据、温度有效位与加热器故障标志）")

    temp = np.concatenate(t_all)
    dtemp_dt = np.concatenate(dt_all)
    gyr = np.concatenate(gyr_all, axis=0)
    passive_cool = np.concatenate(cool_all)
    dT = temp - ref_c
    n = int(temp.size)
    temp_span = float(np.max(temp) - np.min(temp))

    heat_mask = (~passive_cool) & (dtemp_dt > 0.005)
    cool_mask = passive_cool | (dtemp_dt < -0.005)

    axes_res: list[AxisFitResult] = []
    for a_idx, name in enumerate(AXES):
        y = gyr[:, a_idx]
        # 1) 单变量线性模型：y = b0 + kT * (T - T_ref)
        X1 = np.column_stack((np.ones(n), dT))
        sol1, _, _, _ = np.linalg.lstsq(X1, y, rcond=None)
        b0, k_t = float(sol1[0]), float(sol1[1])
        pred1 = X1 @ sol1
        err1 = y - pred1
        rmse_raw = float(np.std(y))
        rmse_lin = float(np.sqrt(np.mean(err1 * err1)))

        # 有效样本数与自相关修正 95% 置信区间
        if n >= 4 and np.std(err1[:-1]) > 1e-12 and np.std(err1[1:]) > 1e-12:
            rho = max(-0.98, min(0.98, float(np.corrcoef(err1[:-1], err1[1:])[0, 1])))
        else:
            rho = 0.0
        n_eff = max(3.0, min(float(n), float(n) * (1.0 - rho) / (1.0 + rho)))

        sxx = float(np.sum((dT - np.mean(dT)) ** 2))
        if sxx > 1e-9 and n > 2:
            s2 = float(np.dot(err1, err1)) / (n - 2)
            se_ols = math.sqrt(s2 / sxx)
            se_eff = se_ols * math.sqrt(float(n) / n_eff)
        else:
            se_eff = math.inf

        # 自由度小样本 t 分位保守修正（n_eff >= 30 时趋近 1.96）
        t_crit = 1.96 if n_eff >= 30.0 else (2.09 if n_eff >= 15.0 else 2.36)
        ci_lo = k_t - t_crit * se_eff
        ci_hi = k_t + t_crit * se_eff

        # 2) 双变量模型：加入 dT/dt 检验双芯片热梯度滞后
        if float(np.std(dtemp_dt)) > 1e-4 and n >= 10:
            X2 = np.column_stack((np.ones(n), dT, dtemp_dt))
            sol2, _, _, _ = np.linalg.lstsq(X2, y, rcond=None)
            k_t_2, k_dt = float(sol2[1]), float(sol2[2])
            err2 = y - X2 @ sol2
            rmse_2 = float(np.sqrt(np.mean(err2 * err2)))
        else:
            k_t_2, k_dt, rmse_2 = k_t, 0.0, rmse_lin

        # 3) 升/降温回滞检验
        h_fit = _ols_slope(dT[heat_mask], y[heat_mask])
        c_fit = _ols_slope(dT[cool_mask], y[cool_mask])
        k_heat = h_fit[1] if h_fit is not None else None
        k_cool = c_fit[1] if c_fit is not None else None
        hysteresis_ok = True
        if k_heat is not None and k_cool is not None:
            tol = max(5e-5, 0.4 * max(abs(k_heat), abs(k_cool)))
            hysteresis_ok = abs(k_heat - k_cool) <= tol

        significant = math.isfinite(se_eff) and ((ci_lo > 0.0) or (ci_hi < 0.0)) and (temp_span >= 5.0)
        magnitude_ok = abs(k_t) <= 0.001
        recommend = significant and magnitude_ok and hysteresis_ok
        reasons: list[str] = []
        if temp_span < 5.0:
            reasons.append(f"温跨仅 {temp_span:.1f}°C (<5°C)")
        if not significant:
            reasons.append("95%CI含0(不显著)")
        if not magnitude_ok:
            reasons.append("|kT|>0.001异常")
        if not hysteresis_ok:
            reasons.append("升/降温回滞显著")
        note = "建议写入(须冷机运动E4复测)" if recommend else ("保持0.0f: " + "，".join(reasons))

        axes_res.append(
            AxisFitResult(
                axis=name,
                b0_at_ref=b0,
                k_t=k_t,
                k_t_se_eff=se_eff,
                ci95_lo=ci_lo,
                ci95_hi=ci_hi,
                k_t_heat=k_heat,
                k_t_cool=k_cool,
                k_t_with_dt=k_t_2,
                k_dt=k_dt,
                rmse_raw=rmse_raw,
                rmse_linear=rmse_lin,
                rmse_with_dt=rmse_2,
                n_samples=n,
                n_eff=n_eff,
                lag1_rho=rho,
                significant=significant,
                magnitude_ok=magnitude_ok,
                hysteresis_ok=hysteresis_ok,
                recommend_write=recommend,
                recommended_k_t=k_t if recommend else 0.0,
                note=note,
            )
        )

    delta_max = max(abs(float(np.max(temp)) - ref_c), abs(float(np.min(temp)) - ref_c))
    t_sec_all: list[np.ndarray] = []
    heater_all: list[np.ndarray] = []
    cursor_s = 0.0
    for run in runs:
        vm = static_valid_mask(run)
        if np.count_nonzero(vm) < 5:
            continue
        t_local = run.t_center_s[vm] - float(run.t_center_s[vm][0])
        t_sec_all.append(t_local + cursor_s)
        h_max = max(1.0, float(run.header.heater_out_max))
        heater_all.append(100.0 * run.heater_out_mean[vm] / h_max)
        cursor_s += float(t_local[-1]) + 2.0
    t_sec = np.concatenate(t_sec_all) if t_sec_all else np.arange(n, dtype=np.float64)
    heater_pct = np.concatenate(heater_all) if heater_all else np.zeros(n, dtype=np.float64)
    return {
        "ref_temp_c": ref_c,
        "temp_min_c": float(np.min(temp)),
        "temp_max_c": float(np.max(temp)),
        "temp_span_c": temp_span,
        "delta_max_c": round(delta_max, 1),
        "n_valid": n,
        "align_mode": align_mode,
        "axes": axes_res,
        "series": {
            "t_s": t_sec,
            "temp": temp,
            "heater_pct": heater_pct,
            "gyr": gyr,
            "dtemp_dt": dtemp_dt,
            "cool": passive_cool,
        },
    }


def format_thermal_report(res: dict[str, Any]) -> str:
    lines = [
        f"=== IMU 宽温区温漂辨识结果（对齐={res['align_mode']}，T_ref={res['ref_temp_c']:.1f}°C）===",
        f"  有效静止窗口: {res['n_valid']} | 温度覆盖: [{res['temp_min_c']:.2f}, {res['temp_max_c']:.2f}] °C (跨度 {res['temp_span_c']:.2f} °C)",
    ]
    for a in res["axes"]:
        hc = (
            f"heat={a.k_t_heat:+.2e}, cool={a.k_t_cool:+.2e}"
            if (a.k_t_heat is not None and a.k_t_cool is not None)
            else "单向扫温(无回滞对照)"
        )
        lines.append(
            f"  [{a.axis}] b0={a.b0_at_ref:+.6f} rad/s | kT={a.k_t:+.3e} 95%CI=[{a.ci95_lo:+.3e}, {a.ci95_hi:+.3e}] "
            f"(N_eff={a.n_eff:.1f}) | RMSE: raw={a.rmse_raw:.2e} -> lin={a.rmse_linear:.2e} -> +dT/dt={a.rmse_with_dt:.2e} "
            f"(kdT={a.k_dt:+.2e}) | {hc} => {a.note}"
        )
    ax = {a.axis: a for a in res["axes"]}
    lines.extend(
        [
            "  建议参数（E2 离线辨识，须按 local_imu_solution.md §5.4C 冷机运动 E4 复测）：",
            f"    #define GYR_BIAS_REF_TEMP_C         {res['ref_temp_c']:.2f}f",
            f"    #define GYR_BIAS_TEMP_DELTA_MAX_C   {res['delta_max_c']:.1f}f",
            f"    #define GYR_BIAS_TEMP_COEFF_X       {ax['X'].recommended_k_t:.6e}f",
            f"    #define GYR_BIAS_TEMP_COEFF_Y       {ax['Y'].recommended_k_t:.6e}f",
            f"    #define GYR_BIAS_TEMP_COEFF_Z       {ax['Z'].recommended_k_t:.6e}f",
        ]
    )
    return "\n".join(lines)


def summarize_thermal_run_dict(run: ThermalIdRun) -> dict[str, Any]:
    vm = static_valid_mask(run)
    valid_n = int(np.count_nonzero(vm))
    dur_s = float(run.t_center_s[-1] - run.t_center_s[0]) if run.header.count >= 2 else 0.0
    t_valid = run.temp_mean_c[vm] if valid_n > 0 else run.temp_mean_c
    return {
        "name": run.path.name,
        "path": str(run.path),
        "count": int(run.header.count),
        "valid_count": valid_n,
        "window_ms": int(run.header.window_ms),
        "duration_s": round(dur_s, 1),
        "temp_min_c": round(float(np.min(t_valid)), 2) if t_valid.size else None,
        "temp_max_c": round(float(np.max(t_valid)), 2) if t_valid.size else None,
        "edge_total": int(run.header.temp_edge_total),
        "dropped_gyro": int(run.header.dropped_gyro),
        "has_cool": bool(np.any((run.flags[vm] & FLAG_PASSIVE_COOL) != 0)) if valid_n > 0 else False,
    }


def build_thermal_visual_payload(
    runs: Sequence[ThermalIdRun],
    res: dict[str, Any],
    max_points: int = 1200,
) -> dict[str, Any]:
    """生成给 Web Studio / 离线 HTML / SVG 看板共用的 JSON 可序列化结构。"""
    S = res["series"]
    n = int(S["temp"].size)
    stride = max(1, n // max(200, max_points))
    idx = np.arange(0, n, stride)
    ax_map = {a.axis: a for a in res["axes"]}

    def ax_dict(a: AxisFitResult) -> dict[str, Any]:
        return {
            "axis": a.axis,
            "b0_at_ref": a.b0_at_ref,
            "k_t": a.k_t,
            "k_t_se_eff": a.k_t_se_eff if math.isfinite(a.k_t_se_eff) else None,
            "ci95_lo": a.ci95_lo if math.isfinite(a.ci95_lo) else None,
            "ci95_hi": a.ci95_hi if math.isfinite(a.ci95_hi) else None,
            "k_t_heat": a.k_t_heat,
            "k_t_cool": a.k_t_cool,
            "k_t_with_dt": a.k_t_with_dt,
            "k_dt": a.k_dt,
            "rmse_raw": a.rmse_raw,
            "rmse_linear": a.rmse_linear,
            "rmse_with_dt": a.rmse_with_dt,
            "n_samples": a.n_samples,
            "n_eff": round(a.n_eff, 1),
            "lag1_rho": round(a.lag1_rho, 3),
            "significant": a.significant,
            "magnitude_ok": a.magnitude_ok,
            "hysteresis_ok": a.hysteresis_ok,
            "recommend_write": a.recommend_write,
            "recommended_k_t": a.recommended_k_t,
            "note": a.note,
        }

    macros = "\n".join(
        [
            f"#define GYR_BIAS_REF_TEMP_C         {res['ref_temp_c']:.2f}f",
            f"#define GYR_BIAS_TEMP_DELTA_MAX_C   {res['delta_max_c']:.1f}f",
            f"#define GYR_BIAS_TEMP_COEFF_X       {ax_map['X'].recommended_k_t:.6e}f",
            f"#define GYR_BIAS_TEMP_COEFF_Y       {ax_map['Y'].recommended_k_t:.6e}f",
            f"#define GYR_BIAS_TEMP_COEFF_Z       {ax_map['Z'].recommended_k_t:.6e}f",
        ]
    )

    return {
        "ref_temp_c": round(float(res["ref_temp_c"]), 2),
        "temp_min_c": round(float(res["temp_min_c"]), 2),
        "temp_max_c": round(float(res["temp_max_c"]), 2),
        "temp_span_c": round(float(res["temp_span_c"]), 2),
        "delta_max_c": float(res["delta_max_c"]),
        "n_valid": int(res["n_valid"]),
        "align_mode": res["align_mode"],
        "axes": [ax_dict(a) for a in res["axes"]],
        "macros": macros,
        "series": {
            "t_s": [round(float(S["t_s"][i]), 2) for i in idx],
            "temp": [round(float(S["temp"][i]), 3) for i in idx],
            "heater_pct": [round(float(S["heater_pct"][i]), 1) for i in idx],
            "gyr_x": [round(float(S["gyr"][i, 0]), 6) for i in idx],
            "gyr_y": [round(float(S["gyr"][i, 1]), 6) for i in idx],
            "gyr_z": [round(float(S["gyr"][i, 2]), 6) for i in idx],
            "dtemp_dt": [round(float(S["dtemp_dt"][i]), 5) for i in idx],
            "cool": [1 if bool(S["cool"][i]) else 0 for i in idx],
        },
        "runs": [summarize_thermal_run_dict(r) for r in runs],
    }


def _render_thermal_drift_svg(res: dict[str, Any]) -> str:
    """VS Code Dark Modern + EmberProbe 风格双联 SVG：左 Gyro Z 温漂回滞，右三轴 kT 95% CI 门控。"""
    S = res["series"]
    temp = S["temp"]
    gz = S["gyr"][:, 2]
    cool = S["cool"]
    ax_z = res["axes"][2]

    w, h = 880, 236
    parts = svg_frame_open(
        w,
        h,
        "Gyro Z 温漂回滞与三轴 kT 门控 (95% CI)",
        f"T=[{res['temp_min_c']:.1f},{res['temp_max_c']:.1f}]°C · align={res['align_mode']}",
    )

    # 左联：Gyro Z vs T 散点与拟合线
    lx, ly, lpw, lph = 66, 46, 376, 160
    t0, t1 = float(np.min(temp)) - 0.5, float(np.max(temp)) + 0.5
    y0, y1 = float(np.min(gz)), float(np.max(gz))
    ym = max(1e-4, (y1 - y0) * 0.15)
    y0 -= ym
    y1 += ym
    parts.extend(svg_grid(t0, t1, y0, y1, lx, ly, lpw, lph, "°C", "", 4, 5, y_fmt="+.4f"))

    def lsx(v: float) -> float:
        return lx + ((v - t0) / max(1e-9, t1 - t0)) * lpw

    def lsy(v: float) -> float:
        return ly + (1.0 - (v - y0) / max(1e-9, y1 - y0)) * lph

    stride = max(1, temp.size // 420)
    for i in range(0, temp.size, stride):
        col = PALETTE["ch_mech"] if cool[i] else PALETTE["ch_cap"]
        parts.append(f'<circle cx="{lsx(float(temp[i])):.1f}" cy="{lsy(float(gz[i])):.1f}" r="2.1" fill="{col}" fill-opacity="0.72"/>')
    lx0, lx1 = float(np.min(temp)), float(np.max(temp))
    ly0 = ax_z.b0_at_ref + ax_z.k_t * (lx0 - res["ref_temp_c"])
    ly1 = ax_z.b0_at_ref + ax_z.k_t * (lx1 - res["ref_temp_c"])
    parts.append(f'<line x1="{lsx(lx0):.1f}" y1="{lsy(ly0):.1f}" x2="{lsx(lx1):.1f}" y2="{lsy(ly1):.1f}" stroke="{PALETTE["ember"]}" stroke-width="1.8"/>')
    parts.append(f'<text x="{lx + 2}" y="{ly - 4}" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">Gyro Z (rad/s) · kT={ax_z.k_t:+.2e}</text>')
    parts.append(f'<text x="{lx + lpw}" y="{ly - 4}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">青=升温 · 蓝=降温 · 橙=拟合</text>')

    # 右联：三轴 kT 95% CI 森林图（对比 0 线与 ±0.001 物理限）
    rx, ry, rpw, rph = 496, 46, 368, 160
    vals = [0.0]
    for a in res["axes"]:
        if math.isfinite(a.k_t):
            vals.append(a.k_t)
        if math.isfinite(a.ci95_lo) and math.isfinite(a.ci95_hi):
            vals.extend([a.ci95_lo, a.ci95_hi])
    lim = max(3.5e-4, min(1.2e-3, max(abs(v) for v in vals) * 1.25))
    parts.append(f'<rect x="{rx}" y="{ry}" width="{rpw}" height="{rph}" fill="{PALETTE["bg_well"]}" stroke="{PALETTE["border_subtle"]}"/>')

    def rsx(v: float) -> float:
        return rx + ((max(-lim, min(lim, v)) + lim) / (2.0 * lim)) * rpw

    zx = rsx(0.0)
    parts.append(f'<line x1="{zx:.1f}" y1="{ry}" x2="{zx:.1f}" y2="{ry + rph}" stroke="{PALETTE["zero_line"]}" stroke-width="1" stroke-dasharray="3,3"/>')
    for tick in (-lim, -lim / 2, 0.0, lim / 2, lim):
        tx = rsx(tick)
        parts.append(f'<line x1="{tx:.1f}" y1="{ry}" x2="{tx:.1f}" y2="{ry + rph}" stroke="{PALETTE["grid"]}" stroke-width="1"/>')
        parts.append(f'<text x="{tx:.1f}" y="{ry + rph + 13}" text-anchor="middle" fill="{PALETTE["muted"]}" font-size="9.2" font-family="Consolas,monospace">{tick:+.1e}</text>')

    row_y = [ry + 36, ry + 80, ry + 124]
    for a, cy in zip(res["axes"], row_y):
        col = PALETTE["ok"] if a.recommend_write else PALETTE["warn"]
        parts.append(f'<text x="{rx - 8}" y="{cy + 4}" text-anchor="end" fill="{PALETTE["text_bright"]}" font-size="10.5" font-weight="600" font-family="Consolas,monospace">{a.axis}</text>')
        if math.isfinite(a.ci95_lo) and math.isfinite(a.ci95_hi):
            x_lo, x_hi = rsx(a.ci95_lo), rsx(a.ci95_hi)
            parts.append(f'<line x1="{x_lo:.1f}" y1="{cy}" x2="{x_hi:.1f}" y2="{cy}" stroke="{col}" stroke-width="2"/>')
            parts.append(f'<line x1="{x_lo:.1f}" y1="{cy - 5}" x2="{x_lo:.1f}" y2="{cy + 5}" stroke="{col}" stroke-width="1.5"/>')
            parts.append(f'<line x1="{x_hi:.1f}" y1="{cy - 5}" x2="{x_hi:.1f}" y2="{cy + 5}" stroke="{col}" stroke-width="1.5"/>')
        cx = rsx(a.k_t)
        parts.append(f'<circle cx="{cx:.1f}" cy="{cy}" r="3.8" fill="{col}"/>')
        badge = "PASS" if a.recommend_write else "KEEP 0"
        parts.append(f'<text x="{rx + rpw - 6}" y="{cy - 8}" text-anchor="end" fill="{col}" font-size="9.5" font-family="Consolas,monospace">{a.k_t:+.2e} [{badge}]</text>')

    parts.append(f'<text x="{rx + 2}" y="{ry - 4}" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">kT 95% CI (rad/s/°C)</text>')
    parts.append(f'<text x="{rx + rpw}" y="{ry - 4}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">青=可写入 · 黄=保持0</text>')
    parts.append("</svg>")
    return "\n".join(parts)


def _render_thermal_timeseries_svg(res: dict[str, Any]) -> str:
    """VS Code Dark Modern + EmberProbe 风格双联时序 SVG：上温度曲线，下三轴陀螺均值。"""
    S = res["series"]
    t_s = S["t_s"]
    temp = S["temp"]
    gyr = S["gyr"]
    stride = max(1, t_s.size // 450)
    ts = [float(v) for v in t_s[::stride]]
    tp = [float(v) for v in temp[::stride]]
    gx = [float(v) for v in gyr[::stride, 0]]
    gy = [float(v) for v in gyr[::stride, 1]]
    gz = [float(v) for v in gyr[::stride, 2]]
    t0, t1 = (min(ts), max(ts)) if ts else (0.0, 1.0)
    if t1 <= t0:
        t1 = t0 + 1.0

    w, h = 880, 310
    ox, pw = 66, 798
    top_y, top_h = 44, 100
    bot_y, bot_h = 172, 112

    parts = svg_frame_open(w, h, "扫温过程与三轴静止陀螺时序", f"有效窗 {res['n_valid']} · ΔT={res['temp_span_c']:.1f}°C")
    parts.append(f'<line x1="250" y1="14.5" x2="264" y2="14.5" stroke="{PALETTE["ember"]}" stroke-width="1.8"/>')
    parts.append(f'<text x="268" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">T(°C)</text>')
    parts.append(f'<line x1="316" y1="14.5" x2="330" y2="14.5" stroke="{PALETTE["ch_k1"]}" stroke-width="1.5"/>')
    parts.append(f'<text x="334" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">X</text>')
    parts.append(f'<line x1="354" y1="14.5" x2="368" y2="14.5" stroke="{PALETTE["ch_mech"]}" stroke-width="1.5"/>')
    parts.append(f'<text x="372" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">Y</text>')
    parts.append(f'<line x1="392" y1="14.5" x2="406" y2="14.5" stroke="{PALETTE["ch_cap"]}" stroke-width="1.8"/>')
    parts.append(f'<text x="410" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">Z</text>')

    tp0, tp1 = min(tp) - 1.0, max(tp) + 1.0
    parts.extend(svg_grid(t0, t1, tp0, tp1, ox, top_y, pw, top_h, "s", "°C", 3, 6))
    pts_t = svg_polyline(ts, tp, t0, t1, tp0, tp1, ox + pw, top_y + top_h, (ox, 0, top_y, 0))
    parts.append(f'<polyline fill="none" stroke="{PALETTE["ember"]}" stroke-width="1.8" points="{pts_t}"/>')

    all_g = gx + gy + gz
    g0, g1 = min(all_g), max(all_g)
    gm = max(1e-4, (g1 - g0) * 0.12)
    g0 -= gm
    g1 += gm
    parts.append(f'<text x="{ox}" y="{bot_y - 5}" fill="{PALETTE["muted"]}" font-size="9.8" font-family="Consolas,monospace">陀螺均值 (rad/s)</text>')
    parts.extend(svg_grid(t0, t1, g0, g1, ox, bot_y, pw, bot_h, "s", "", 3, 6, y_fmt="+.4f"))
    for arr, col, sw in ((gx, PALETTE["ch_k1"], 1.2), (gy, PALETTE["ch_mech"], 1.2), (gz, PALETTE["ch_cap"], 1.7)):
        pts = svg_polyline(ts, arr, t0, t1, g0, g1, ox + pw, bot_y + bot_h, (ox, 0, bot_y, 0))
        parts.append(f'<polyline fill="none" stroke="{col}" stroke-width="{sw}" points="{pts}"/>')
    parts.append("</svg>")
    return "\n".join(parts)


def write_thermal_dashboard(runs: Sequence[ThermalIdRun], res: dict[str, Any], out_dir: Path) -> Path:
    """生成 VS Code Dark Modern + EmberProbe 风格 DASHBOARD.md 与矢量 SVG。"""
    svg_dir = out_dir / "_charts"
    svg_dir.mkdir(parents=True, exist_ok=True)

    (svg_dir / "thermal_drift_z.svg").write_text(_render_thermal_drift_svg(res), encoding="utf-8")
    (svg_dir / "thermal_timeseries.svg").write_text(_render_thermal_timeseries_svg(res), encoding="utf-8")

    ax_map = {a.axis: a for a in res["axes"]}
    macros = "\n".join(
        [
            f"#define GYR_BIAS_REF_TEMP_C         {res['ref_temp_c']:.2f}f",
            f"#define GYR_BIAS_TEMP_DELTA_MAX_C   {res['delta_max_c']:.1f}f",
            f"#define GYR_BIAS_TEMP_COEFF_X       {ax_map['X'].recommended_k_t:.6e}f",
            f"#define GYR_BIAS_TEMP_COEFF_Y       {ax_map['Y'].recommended_k_t:.6e}f",
            f"#define GYR_BIAS_TEMP_COEFF_Z       {ax_map['Z'].recommended_k_t:.6e}f",
        ]
    )
    rows = [
        f"| {a.axis} | `{a.b0_at_ref:+.6f}` | `{a.k_t:+.3e}` | `[{a.ci95_lo:+.2e}, {a.ci95_hi:+.2e}]` | "
        f"`{a.n_eff:.1f}` | `{a.rmse_raw:.2e} → {a.rmse_linear:.2e}` | `{a.k_dt:+.2e}` | {a.note} |"
        for a in res["axes"]
    ]
    run_rows = []
    for r in runs:
        s = summarize_thermal_run_dict(r)
        run_rows.append(
            f"| `{s['name']}` | {s['valid_count']}/{s['count']} | {s['window_ms']}ms | {s['duration_s']}s | "
            f"{s['temp_min_c']}~{s['temp_max_c']}°C | {s['edge_total']} |"
        )
    md = "\n".join(
        [
            "# EmberProbe · IMU 温漂标定看板",
            "",
            f"> `{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}` · **E2 离线拟合（须冷机运动 E4 复测）** · "
            f"有效窗 `{res['n_valid']}` · 温跨 `[{res['temp_min_c']:.1f}, {res['temp_max_c']:.1f}] °C` · 对齐 `{res['align_mode']}`",
            "",
            "```c",
            macros,
            "```",
            "",
            "![Gyro Z 温漂与三轴 CI 门控](_charts/thermal_drift_z.svg)",
            "",
            "![扫温过程与三轴陀螺时序](_charts/thermal_timeseries.svg)",
            "",
            "## 三轴辨识与门控结论",
            "",
            "| 轴 | b0 @ T_ref | kT (rad/s/°C) | 95% CI | N_eff | RMSE (raw → lin) | kdT | 判定 |",
            "|---|---|---|---|---|---|---|---|",
            *rows,
            "",
            "## 录包清单",
            "",
            "| 文件 | 有效/总窗 | 窗长 | 时长 | 温度范围 | 跳变沿 |",
            "|---|---|---|---|---|---|",
            *run_rows,
            "",
        ]
    )
    md_path = out_dir / "DASHBOARD.md"
    md_path.write_text(md, encoding="utf-8")
    return md_path


def pull_thermal_log_emberprobe(out_path: Path, progress_cb: Any = None) -> ThermalIdRun:
    """经 EmberProbe 无线切片拉取 imu_thermal_id_log 并保存为标准 .bin。"""
    if progress_cb:
        progress_cb(0, 1, "读取 CCMRAM 文件头...")
    hdr_res = ep._run_node(ep.READ_JS, ["--variables", "imu_thermal_id_log.header"])
    h = ep._extract_struct_fields(hdr_res.get("values", {}).get("imu_thermal_id_log.header", {}))
    if not h or int(h.get("magic", 0)) != TMID_MAGIC:
        raise ep.EmberProbeError("未读到有效 imu_thermal_id_log.header（请确认已以 IMU_THERMAL_ID_ENABLE=1 编译烧录）", hdr_res)

    header = ThermalIdHeader(
        magic=int(h["magic"]),
        version=int(h["version"]),
        header_size=int(h["header_size"]),
        sample_size=int(h["sample_size"]),
        capacity=int(h["capacity"]),
        count=int(h["count"]),
        window_ms=int(h["window_ms"]),
        state=int(h["state"]),
        start_tick_ms=int(h["start_tick_ms"]),
        stop_tick_ms=int(h["stop_tick_ms"]),
        dropped_gyro=int(h["dropped_gyro"]),
        temp_edge_total=int(h["temp_edge_total"]),
        ref_temp_target_c=float(h["ref_temp_target_c"]),
        heater_out_max=float(h["heater_out_max"]),
        gyro_rate_hz=float(h["gyro_rate_hz"]),
        run_id=int(h["run_id"]),
    )
    total = header.count
    if total == 0:
        raise ep.EmberProbeError("车端温漂录制计数 count == 0")

    samples: list[tuple[Any, ...]] = []
    chunk = 48
    idx = 0
    while idx < total:
        end = min(total - 1, idx + chunk - 1)
        expr = f"imu_thermal_id_log.samples[{idx}:{end}]"
        if progress_cb:
            progress_cb(idx, total, f"拉取切片 {idx}/{total}...")
        try:
            res = ep._run_node(ep.READ_JS, ["--variables", expr], timeout_s=30.0)
        except ep.EmberProbeError as exc:
            if "BUDGET" in str(exc.diagnostic.get("error", {}).get("code", "")) and chunk > 8:
                chunk = max(8, chunk // 2)
                continue
            raise
        item = res.get("values", {}).get(expr, {})
        elems = ep._extract_array_elements(item)
        if len(elems) != (end - idx + 1):
            if chunk > 8:
                chunk = max(8, chunk // 2)
                continue
            raise ep.EmberProbeError(f"切片 {expr} 元素数不匹配", res)
        for row in elems:
            samples.append(
                (
                    int(row["tick_start_ms"]) & 0xFFFFFFFF,
                    int(row["temp_edge_tick_ms"]) & 0xFFFFFFFF,
                    float(row["gyr_mean_x"]),
                    float(row["gyr_mean_y"]),
                    float(row["gyr_mean_z"]),
                    float(row["gyr_std_x"]),
                    float(row["gyr_std_y"]),
                    float(row["gyr_std_z"]),
                    float(row["temp_mean_c"]),
                    int(row["window_span_ms"]) & 0xFFFF,
                    int(row["gyr_count"]) & 0xFFFF,
                    int(row["heater_out_mean"]) & 0xFFFF,
                    int(row["acc_dev_cmps2"]) & 0xFF,
                    int(row["flags"]) & 0xFF,
                )
            )
        idx = end + 1

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(pack_thermal_bytes(header, samples))
    if progress_cb:
        progress_cb(total, total, f"拉取完成 {out_path.name} ({total}窗)")
    return load_thermal_dump(out_path)


def export_csv(run: ThermalIdRun, out_path: Path) -> None:
    with out_path.open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(
            [
                "idx", "t_center_s", "temp_mean_c", "temp_edge_ms",
                "gyr_x", "gyr_y", "gyr_z", "std_x", "std_y", "std_z",
                "gyr_count", "heater_out", "acc_dev_mps2", "flags",
            ]
        )
        for i in range(run.header.count):
            w.writerow(
                [
                    i, f"{run.t_center_s[i]:.3f}", f"{run.temp_mean_c[i]:.4f}",
                    "" if math.isnan(run.temp_edge_tick_ms[i]) else f"{run.temp_edge_tick_ms[i]:.1f}",
                    f"{run.gyr_mean[i, 0]:.7f}", f"{run.gyr_mean[i, 1]:.7f}", f"{run.gyr_mean[i, 2]:.7f}",
                    f"{run.gyr_std[i, 0]:.7f}", f"{run.gyr_std[i, 1]:.7f}", f"{run.gyr_std[i, 2]:.7f}",
                    int(run.gyr_count[i]), f"{run.heater_out_mean[i]:.1f}", f"{run.acc_dev_mps2[i]:.3f}",
                    f"0x{int(run.flags[i]):02X}",
                ]
            )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="IMU 宽温区温漂 CCMRAM 拉取与离线辨识工具")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_pull = sub.add_parser("pull", help="经 EmberProbe 无线拉取 imu_thermal_id_log 为 .bin")
    p_pull.add_argument("-o", "--output", type=Path, default=Path("thermal_id_logs/thermal.bin"))

    p_set = sub.add_parser("set-target", help="设置扫温目标温度（0=被动降温，<0=恢复默认，15..55=恒温）")
    p_set.add_argument("temp_c", type=float)
    p_set.add_argument("--confirm", default=None)
    p_set.add_argument("--remember", action="store_true")

    p_fit = sub.add_parser("fit", help="离线对齐温度并辨识三轴温漂斜率与 95% 置信区间")
    p_fit.add_argument("files", nargs="+", type=Path)
    p_fit.add_argument("--ref-temp", type=float, default=None)
    p_fit.add_argument("--align", choices=("shift", "edge"), default="shift")
    p_fit.add_argument("--dashboard-dir", type=Path, default=None, help="生成 DASHBOARD.md + SVG 目录")

    p_csv = sub.add_parser("export-csv", help="将 .bin 导出为 CSV")
    p_csv.add_argument("file", type=Path)
    p_csv.add_argument("-o", "--output", required=True, type=Path)

    args = parser.parse_args(argv)
    if args.cmd == "pull":
        run = pull_thermal_log_emberprobe(args.output)
        print(f"拉取完成: {args.output} ({run.header.count} 窗口, 跳变沿 {run.header.temp_edge_total})")
        return 0
    if args.cmd == "set-target":
        res = ep.write_variables(
            {"imu_thermal_id_ctrl.target_temp_c": args.temp_c},
            confirmation_id=args.confirm,
            remember=args.remember,
        )
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0
    if args.cmd == "export-csv":
        run = load_thermal_dump(args.file)
        export_csv(run, args.output)
        print(f"已导出 {run.header.count} 条记录至 {args.output}")
        return 0
    if args.cmd == "fit":
        runs = [load_thermal_dump(p) for p in args.files]
        res = identify_thermal_drift(runs, ref_temp_c=args.ref_temp, align_mode=args.align)
        print(format_thermal_report(res))
        if args.dashboard_dir is not None:
            md = write_thermal_dashboard(runs, res, args.dashboard_dir)
            print(f"已生成看板: {md}")
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
