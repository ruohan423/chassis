#!/usr/bin/env python3
"""底盘功率模型离线解包、0x052 时序体检、延迟/一阶滤波联合对齐与 (k1, k2, P_no_load) 辨识工具。

对应固件 CCMRAM 采集前端：user/calib/power_id/chassis_power_id.h/.c
模型定义（轮侧口径）：
    P_inst(t) = k1 * sum(tau_i^2) + sum(tau_i * omega_i) + k2 * sum(omega_i^2) + P_no_load
    P_cap(t + dt) ≈ LPF(P_inst, tau_lpf)(t)

说明：
- 正延迟 dt > 0 表示超电 0x052 实测功率滞后电机反馈/指令 dt 毫秒；
- 可选一阶低通时间常数 tau_lpf >= 0（ms）用于刻画电容板内部功率滤波；
- 离线拟合提供 E2 辨识证据，回填 chassis_power_config.h 后须经实车限功率闭环验收（E4）。
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import sys
from typing import Any, Sequence

import numpy as np

PWID_MAGIC = 0x44495750
PWID_VERSION = 1
HEADER_FMT = "<12I3fI"
SAMPLE_FMT = "<I6fhHBBBBBBBB"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)
assert HEADER_SIZE == 64
assert SAMPLE_SIZE == 40

FLAG_MOTORS_ONLINE = 1 << 0
FLAG_CAP_ONLINE = 1 << 1
FLAG_CAP_NO_ERROR = 1 << 2
FLAG_CAP_OUTPUT_ON = 1 << 3
FLAG_UNLIMITED = 1 << 4
FLAG_CAP_UPDATED = 1 << 5
FLAG_ZERO_CMD = 1 << 6
FLAG_CMD_SATURATED = 1 << 7

STATE_NAMES = {0: "IDLE", 1: "ARMED", 2: "RECORDING", 3: "DONE"}
MODE_NAMES = {
    0: "STOP",
    1: "FREE",
    2: "AUTO",
    3: "SPIN",
    4: "FREE_UNLIM",
    5: "FOLLOW_UNLIM",
    6: "SPIN_UNLIM",
}
BEHAVIOR_NAMES = {
    0: "STOP",
    1: "DIRECT",
    2: "TRANSLATE",
    3: "SPIN_SLOW",
    4: "SPIN_FAST",
    5: "SPIN_VAR",
    6: "LAUNCH_RAMP",
    7: "GIMBAL_FOLLOW",
    8: "HOLD",
}


@dataclass(frozen=True)
class PowerIdHeader:
    magic: int
    version: int
    header_size: int
    sample_size: int
    capacity: int
    count: int
    dropped_cycles: int
    total_cycles: int
    decimation: int
    state: int
    start_tick_ms: int
    stop_tick_ms: int
    period_s: float
    raw_per_nm: float
    reduction_ratio: float
    run_id: int


@dataclass
class PowerIdRun:
    path: Path
    header: PowerIdHeader
    tick_start_ms: np.ndarray
    tick_end_ms: np.ndarray
    t_center_ms: np.ndarray
    p_cap_w: np.ndarray
    p_ref_w: np.ndarray
    sum_tau_fdb_sq: np.ndarray
    sum_tau_fdb_w: np.ndarray
    sum_tau_cmd_sq: np.ndarray
    sum_tau_cmd_w: np.ndarray
    sum_w_sq: np.ndarray
    cap_rx_seq: np.ndarray
    cap_age_ms: np.ndarray
    motor_age_max_ms: np.ndarray
    flags: np.ndarray
    cap_energy: np.ndarray
    window_span_ms: np.ndarray
    valid_count: np.ndarray
    peak_temp_c: np.ndarray
    mode: np.ndarray
    behavior: np.ndarray


@dataclass(frozen=True)
class EvalMetrics:
    n_samples: int
    n_eff: float
    lag1_rho: float
    bias_w: float
    rmse_w: float
    mae_w: float
    p95_abs_w: float
    p99_abs_w: float
    p95_under_w: float
    p99_under_w: float
    margin_p95: float | None
    margin_p99: float | None
    high_power_n: int


@dataclass(frozen=True)
class FitResult:
    source: str
    delay_ms: float
    lpf_tau_ms: float
    delay_rmse_gain_w: float
    delay_identifiable: bool
    k1: float
    k2: float
    p_no_load_w: float
    fixed_p0: bool
    huber_delta: float | None
    balanced: bool
    cond_number: float
    corr_tau_w: float
    train_metrics: EvalMetrics
    val_metrics: EvalMetrics | None
    regen_metrics: EvalMetrics | None
    delay_curve: tuple[tuple[float, float], ...] = ()
    lpf_curve: tuple[tuple[float, float], ...] = ()


def pack_dump_bytes(header: PowerIdHeader, samples: Sequence[tuple[Any, ...]]) -> bytes:
    """将结构化文件头与样本元组打包为与固件 CCMRAM 字节级一致的 .bin。"""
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
        header.dropped_cycles,
        header.total_cycles,
        header.decimation,
        header.state,
        header.start_tick_ms,
        header.stop_tick_ms,
        header.period_s,
        header.raw_per_nm,
        header.reduction_ratio,
        header.run_id,
    )
    for i, rec in enumerate(samples):
        struct.pack_into(SAMPLE_FMT, buf, HEADER_SIZE + i * SAMPLE_SIZE, *rec)
    return bytes(buf)


def unwrap_u32_ticks(raw_ticks: np.ndarray) -> np.ndarray:
    """将可能回绕的 uint32 毫秒 tick 展开为相对首拍的 float64 毫秒轴。"""
    if raw_ticks.size == 0:
        return np.empty(0, dtype=np.float64)
    diffs = (raw_ticks[1:].astype(np.int64) - raw_ticks[:-1].astype(np.int64)) & 0xFFFFFFFF
    diffs = np.where(diffs >= 0x80000000, diffs - 0x100000000, diffs)
    out = np.empty(raw_ticks.size, dtype=np.float64)
    out[0] = 0.0
    out[1:] = np.cumsum(diffs, dtype=np.float64)
    return out


def load_dump(path: Path) -> PowerIdRun:
    raw = path.read_bytes()
    if len(raw) < HEADER_SIZE:
        raise ValueError(f"{path}: 文件长度 {len(raw)} 小于 64 B 文件头")

    hdr_vals = struct.unpack_from(HEADER_FMT, raw, 0)
    header = PowerIdHeader(*hdr_vals)
    if header.magic != PWID_MAGIC:
        raise ValueError(f"{path}: 魔数不匹配 (got 0x{header.magic:08X}, expect 0x{PWID_MAGIC:08X})")
    if header.version != PWID_VERSION:
        raise ValueError(f"{path}: 不支持的版本 {header.version}")
    if header.header_size != HEADER_SIZE or header.sample_size != SAMPLE_SIZE:
        raise ValueError(
            f"{path}: 结构体尺寸不匹配 (hdr={header.header_size}, sample={header.sample_size})"
        )
    if header.count > header.capacity:
        raise ValueError(f"{path}: count={header.count} 超过 capacity={header.capacity}")
    needed = HEADER_SIZE + header.count * SAMPLE_SIZE
    if len(raw) < needed:
        raise ValueError(f"{path}: 文件截断 (len={len(raw)} < needed={needed})")

    n = header.count
    tick_start_raw = np.empty(n, dtype=np.uint32)
    p_cap_w = np.empty(n, dtype=np.float64)
    p_ref_w = np.empty(n, dtype=np.float64)
    sum_tau_fdb_sq = np.empty(n, dtype=np.float64)
    sum_tau_fdb_w = np.empty(n, dtype=np.float64)
    sum_tau_cmd_sq = np.empty(n, dtype=np.float64)
    sum_tau_cmd_w = np.empty(n, dtype=np.float64)
    sum_w_sq = np.empty(n, dtype=np.float64)
    cap_rx_seq = np.empty(n, dtype=np.uint16)
    cap_age_ms = np.empty(n, dtype=np.uint8)
    motor_age_max_ms = np.empty(n, dtype=np.uint8)
    flags = np.empty(n, dtype=np.uint8)
    cap_energy = np.empty(n, dtype=np.uint8)
    window_span_ms = np.empty(n, dtype=np.uint8)
    valid_count = np.empty(n, dtype=np.uint8)
    peak_temp_c = np.empty(n, dtype=np.uint8)
    mode = np.empty(n, dtype=np.uint8)
    behavior = np.empty(n, dtype=np.uint8)

    for idx in range(n):
        rec = struct.unpack_from(SAMPLE_FMT, raw, HEADER_SIZE + idx * SAMPLE_SIZE)
        tick_start_raw[idx] = rec[0]
        p_cap_w[idx] = rec[1]
        sum_tau_fdb_sq[idx] = rec[2]
        sum_tau_fdb_w[idx] = rec[3]
        sum_tau_cmd_sq[idx] = rec[4]
        sum_tau_cmd_w[idx] = rec[5]
        sum_w_sq[idx] = rec[6]
        p_ref_w[idx] = rec[7] / 32.0
        cap_rx_seq[idx] = rec[8]
        cap_age_ms[idx] = rec[9]
        motor_age_max_ms[idx] = rec[10]
        flags[idx] = rec[11]
        cap_energy[idx] = rec[12]
        window_span_ms[idx] = rec[13]
        valid_count[idx] = rec[14]
        peak_temp_c[idx] = rec[15]
        mode[idx] = rec[16] & 0x0F
        behavior[idx] = (rec[16] >> 4) & 0x0F

    tick_start_ms = unwrap_u32_ticks(tick_start_raw)
    span_f = window_span_ms.astype(np.float64)
    tick_end_ms = tick_start_ms + span_f
    t_center_ms = tick_start_ms + 0.5 * span_f

    return PowerIdRun(
        path=path,
        header=header,
        tick_start_ms=tick_start_ms,
        tick_end_ms=tick_end_ms,
        t_center_ms=t_center_ms,
        p_cap_w=p_cap_w,
        p_ref_w=p_ref_w,
        sum_tau_fdb_sq=sum_tau_fdb_sq,
        sum_tau_fdb_w=sum_tau_fdb_w,
        sum_tau_cmd_sq=sum_tau_cmd_sq,
        sum_tau_cmd_w=sum_tau_cmd_w,
        sum_w_sq=sum_w_sq,
        cap_rx_seq=cap_rx_seq,
        cap_age_ms=cap_age_ms,
        motor_age_max_ms=motor_age_max_ms,
        flags=flags,
        cap_energy=cap_energy,
        window_span_ms=window_span_ms,
        valid_count=valid_count,
        peak_temp_c=peak_temp_c,
        mode=mode,
        behavior=behavior,
    )


def summarize_supercap_timing(run: PowerIdRun) -> dict[str, Any]:
    online_mask = (run.flags & FLAG_CAP_ONLINE) != 0
    if not np.any(online_mask):
        return {
            "unique_frames": 0,
            "single_step_pairs": 0,
            "multi_step_jumps": 0,
            "median_dt_ms": None,
            "min_dt_ms": None,
            "max_dt_ms": None,
            "est_hz": None,
            "cap_age_p95_ms": None,
            "cap_age_max_ms": None,
            "dt_samples_ms": [],
        }

    idx = np.flatnonzero(online_mask)
    seqs = run.cap_rx_seq[idx].astype(np.int64)
    rx_ticks = run.tick_end_ms[idx] - run.cap_age_ms[idx].astype(np.float64)

    d_seq_all = (seqs[1:] - seqs[:-1]) & 0xFFFF
    changed = np.concatenate(([True], d_seq_all != 0))
    uniq_seqs = seqs[changed]
    uniq_rx_ticks = rx_ticks[changed]

    single_dts: list[float] = []
    multi_jumps = 0
    total_seq_span = 0
    for k in range(1, uniq_seqs.size):
        ds = int((uniq_seqs[k] - uniq_seqs[k - 1]) & 0xFFFF)
        dt = float(uniq_rx_ticks[k] - uniq_rx_ticks[k - 1])
        if ds == 0 or ds > 1000 or dt <= 0.0:
            continue
        total_seq_span += ds
        if ds == 1:
            single_dts.append(dt)
        else:
            multi_jumps += 1

    duration_s = (
        float(uniq_rx_ticks[-1] - uniq_rx_ticks[0]) / 1000.0
        if uniq_rx_ticks.size >= 2 and uniq_rx_ticks[-1] > uniq_rx_ticks[0]
        else 0.0
    )
    est_hz = (total_seq_span / duration_s) if duration_s > 0.0 and total_seq_span > 0 else None
    arr = np.asarray(single_dts, dtype=np.float64)
    ages = run.cap_age_ms[idx].astype(np.float64)
    return {
        "unique_frames": int(uniq_seqs.size),
        "single_step_pairs": int(arr.size),
        "multi_step_jumps": int(multi_jumps),
        "median_dt_ms": float(np.median(arr)) if arr.size else None,
        "min_dt_ms": float(np.min(arr)) if arr.size else None,
        "max_dt_ms": float(np.max(arr)) if arr.size else None,
        "est_hz": float(est_hz) if est_hz is not None else None,
        "cap_age_p95_ms": float(np.percentile(ages, 95)),
        "cap_age_max_ms": float(np.max(ages)),
        "dt_samples_ms": single_dts,
    }


def summarize_run_dict(run: PowerIdRun) -> dict[str, Any]:
    h = run.header
    duration_s = float(run.tick_end_ms[-1] - run.tick_start_ms[0]) / 1000.0 if h.count >= 2 else 0.0
    timing = summarize_supercap_timing(run)
    valid_mask = build_valid_mask(run, require_output_on=False)
    static_mask = valid_mask & (run.sum_w_sq < 5.0) & (run.sum_tau_fdb_sq < 0.1)
    regen_mask = valid_mask & (run.sum_tau_fdb_w < -5.0)
    drive_mask = valid_mask & (run.sum_tau_fdb_w >= -5.0)

    out: dict[str, Any] = {
        "name": run.path.name,
        "path": str(run.path),
        "run_id": int(h.run_id),
        "state": STATE_NAMES.get(h.state, str(h.state)),
        "count": int(h.count),
        "capacity": int(h.capacity),
        "decimation": int(h.decimation),
        "sample_hz": round(1.0 / (h.period_s * max(1, h.decimation)), 1) if h.period_s > 0 else 0.0,
        "duration_s": round(duration_s, 3),
        "dropped_cycles": int(h.dropped_cycles),
        "total_cycles": int(h.total_cycles),
        "raw_per_nm": float(h.raw_per_nm),
        "reduction_ratio": float(h.reduction_ratio),
        "valid_count": int(np.sum(valid_mask)),
        "static_count": int(np.sum(static_mask)),
        "drive_count": int(np.sum(drive_mask)),
        "regen_count": int(np.sum(regen_mask)),
        "cap_hz": timing["est_hz"],
        "cap_dt_median_ms": timing["median_dt_ms"],
        "cap_age_max_ms": timing["cap_age_max_ms"],
        "motor_age_max_ms": int(np.max(run.motor_age_max_ms)) if h.count > 0 else None,
        "temp_min_c": int(np.min(run.peak_temp_c)) if h.count > 0 else None,
        "temp_max_c": int(np.max(run.peak_temp_c)) if h.count > 0 else None,
        "cap_energy_min": int(np.min(run.cap_energy)) if h.count > 0 else None,
        "cap_energy_max": int(np.max(run.cap_energy)) if h.count > 0 else None,
        "p_cap_min": float(np.min(run.p_cap_w[valid_mask])) if np.any(valid_mask) else None,
        "p_cap_max": float(np.max(run.p_cap_w[valid_mask])) if np.any(valid_mask) else None,
        "p_cap_mean": float(np.mean(run.p_cap_w[valid_mask])) if np.any(valid_mask) else None,
        "static_p_mean": float(np.mean(run.p_cap_w[static_mask])) if np.any(static_mask) else None,
        "static_p_std": float(np.std(run.p_cap_w[static_mask])) if np.any(static_mask) else None,
        "max_tau_sq": float(np.max(run.sum_tau_fdb_sq[valid_mask])) if np.any(valid_mask) else 0.0,
        "max_w_sq": float(np.max(run.sum_w_sq[valid_mask])) if np.any(valid_mask) else 0.0,
    }
    return out


def inspect_run(run: PowerIdRun) -> str:
    h = run.header
    duration_s = (run.tick_end_ms[-1] - run.tick_start_ms[0]) / 1000.0 if h.count >= 2 else 0.0
    timing = summarize_supercap_timing(run)
    valid_mask = build_valid_mask(run, require_output_on=False)
    static_mask = valid_mask & (run.sum_w_sq < 1.0) & (run.sum_tau_fdb_sq < 0.05)
    regen_mask = valid_mask & (run.sum_tau_fdb_w < -5.0)
    drive_mask = valid_mask & (run.sum_tau_fdb_w >= -5.0)

    lines = [
        f"=== {run.path} ===",
        f"  run_id={h.run_id} state={STATE_NAMES.get(h.state, h.state)} "
        f"count={h.count}/{h.capacity} decimation={h.decimation} "
        f"period={h.period_s*1000:.2f}ms span={duration_s:.3f}s "
        f"dropped_cycles={h.dropped_cycles}/{h.total_cycles}",
        f"  scale: raw_per_nm={h.raw_per_nm:.3f} reduction_ratio={h.reduction_ratio:.5f}",
    ]
    if timing["est_hz"] is not None:
        med = timing["median_dt_ms"]
        mn = timing["min_dt_ms"]
        mx = timing["max_dt_ms"]
        dt_str = f"median={med:.1f}ms [min={mn:.1f}, max={mx:.1f}]" if med is not None else "n/a"
        lines.append(
            f"  0x052 timing: ~{timing['est_hz']:.1f} Hz, unique={timing['unique_frames']}, "
            f"1-step dt {dt_str}, multi-step jumps={timing['multi_step_jumps']}, "
            f"cap_age p95={timing['cap_age_p95_ms']:.1f}ms max={timing['cap_age_max_ms']:.0f}ms"
        )
    else:
        lines.append("  0x052 timing: 未检测到足够在线更新帧")

    if h.count > 0:
        motor_ages = run.motor_age_max_ms.astype(np.float64)
        lines.append(
            f"  motors/env: motor_age_max p95={np.percentile(motor_ages, 95):.1f}ms max={np.max(motor_ages):.0f}ms, "
            f"temp=[{int(np.min(run.peak_temp_c))}, {int(np.max(run.peak_temp_c))}] C, "
            f"cap_energy=[{int(np.min(run.cap_energy))}, {int(np.max(run.cap_energy))}]"
        )
        if np.any(valid_mask):
            pc = run.p_cap_w[valid_mask]
            pr = run.p_ref_w[valid_mask]
            lines.append(
                f"  samples: valid={int(np.sum(valid_mask))}/{h.count} "
                f"(static={int(np.sum(static_mask))}, drive={int(np.sum(drive_mask))}, regen={int(np.sum(regen_mask))})"
            )
            lines.append(
                f"  power(valid): p_cap=[{np.min(pc):.2f}, {np.max(pc):.2f}] W (mean {np.mean(pc):.2f} W), "
                f"p_ref=[{np.min(pr):.2f}, {np.max(pr):.2f}] W (mean {np.mean(pr):.2f} W)"
            )
            if np.any(static_mask):
                ps = run.p_cap_w[static_mask]
                lines.append(
                    f"  static idle(ω²<1, τ²<0.05): n={int(np.sum(static_mask))}, "
                    f"p_cap mean={np.mean(ps):.3f} W, median={np.median(ps):.3f} W, std={np.std(ps):.3f} W"
                )
        else:
            lines.append(f"  samples: valid=0/{h.count}（检查四轮在线与超电 0x052 在线/错误标志）")
    return "\n".join(lines)


def build_valid_mask(run: PowerIdRun, require_output_on: bool = False) -> np.ndarray:
    req = FLAG_MOTORS_ONLINE | FLAG_CAP_ONLINE | FLAG_CAP_NO_ERROR
    if require_output_on:
        req |= FLAG_CAP_OUTPUT_ON
    mask = ((run.flags & req) == req) & (run.valid_count == run.header.decimation)
    mask &= np.isfinite(run.p_cap_w) & np.isfinite(run.sum_tau_fdb_sq) & np.isfinite(run.sum_tau_fdb_w)
    mask &= np.isfinite(run.sum_tau_cmd_sq) & np.isfinite(run.sum_tau_cmd_w) & np.isfinite(run.sum_w_sq)
    if run.flags.size >= 3:
        ab = (run.flags & FLAG_CAP_OUTPUT_ON) != 0
        edge = np.zeros(ab.size, dtype=bool)
        diff = ab[1:] != ab[:-1]
        edge[:-1] |= diff
        edge[1:] |= diff
        mask &= ~edge
    return mask


def contiguous_segments(run: PowerIdRun) -> list[tuple[int, int]]:
    n = run.header.count
    if n == 0:
        return []
    expected_dt = max(1.0, run.header.period_s * 1000.0 * run.header.decimation)
    max_gap = max(20.0, 4.0 * expected_dt)
    segs: list[tuple[int, int]] = []
    start = 0
    for i in range(1, n):
        dt = run.t_center_ms[i] - run.t_center_ms[i - 1]
        if dt <= 0.0 or dt > max_gap:
            segs.append((start, i))
            start = i
    segs.append((start, n))
    return segs


def apply_causal_lpf(t_ms: np.ndarray, x: np.ndarray, tau_ms: float) -> np.ndarray:
    """对连续采样段施加因果一阶低通滤波 y[k] = y[k-1] + (1 - exp(-dt/tau)) * (x[k] - y[k-1])。"""
    if tau_ms <= 0.0 or x.size <= 1:
        return x
    out = np.empty_like(x, dtype=np.float64)
    out[0] = x[0]
    dts = np.maximum(t_ms[1:] - t_ms[:-1], 0.0)
    alphas = 1.0 - np.exp(-dts / tau_ms)
    acc = float(x[0])
    for i in range(1, x.size):
        acc += float(alphas[i - 1]) * (float(x[i]) - acc)
        out[i] = acc
    return out


def align_runs(
    runs: Sequence[PowerIdRun],
    source: str,
    delay_ms: float,
    lpf_tau_ms: float = 0.0,
    require_output_on: bool = False,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """按给定 (delay_ms, lpf_tau_ms) 对每个连续录制段做对齐与线性滤波。

    返回 (sum_tau_sq, sum_tau_w, sum_w_sq, p_cap_aligned, is_saturated, t_ms_concat, run_idx_concat)。
    """
    tau_sq_list: list[np.ndarray] = []
    tau_w_list: list[np.ndarray] = []
    w_sq_list: list[np.ndarray] = []
    p_cap_list: list[np.ndarray] = []
    sat_list: list[np.ndarray] = []
    t_list: list[np.ndarray] = []
    ridx_list: list[np.ndarray] = []

    for r_idx, run in enumerate(runs):
        valid = build_valid_mask(run, require_output_on=require_output_on)
        cap_ok = ((run.flags & (FLAG_CAP_ONLINE | FLAG_CAP_NO_ERROR)) == (FLAG_CAP_ONLINE | FLAG_CAP_NO_ERROR)) & (
            run.valid_count > 0
        )
        src_tau_sq = run.sum_tau_fdb_sq if source == "fdb" else run.sum_tau_cmd_sq
        src_tau_w = run.sum_tau_fdb_w if source == "fdb" else run.sum_tau_cmd_w

        for s, e in contiguous_segments(run):
            t_seg = run.t_center_ms[s:e]
            p_seg = run.p_cap_w[s:e]
            c_seg = cap_ok[s:e]
            v_seg = valid[s:e]
            if np.count_nonzero(c_seg) < 2 or not np.any(v_seg):
                continue

            if run.header.decimation == 1:
                c_idx = np.flatnonzero(c_seg)
                seqs = run.cap_rx_seq[s:e][c_idx].astype(np.int64)
                rx_ticks = run.tick_end_ms[s:e][c_idx] - run.cap_age_ms[s:e][c_idx].astype(np.float64)
                d_seq = (seqs[1:] - seqs[:-1]) & 0xFFFF
                changed = np.concatenate(([True], d_seq != 0))
                t_cand = rx_ticks[changed]
                p_cand = p_seg[c_idx][changed]
                if t_cand.size >= 2:
                    keep = np.concatenate((t_cand[1:] > t_cand[:-1], [True]))
                    t_cap = t_cand[keep]
                    p_cap_valid = p_cand[keep]
                else:
                    t_cap = t_seg[c_seg]
                    p_cap_valid = p_seg[c_seg]
            else:
                t_cap = t_seg[c_seg]
                p_cap_valid = p_seg[c_seg]

            if t_cap.size < 2:
                continue

            seg_tau_sq = apply_causal_lpf(t_seg, src_tau_sq[s:e], lpf_tau_ms)
            seg_tau_w = apply_causal_lpf(t_seg, src_tau_w[s:e], lpf_tau_ms)
            seg_w_sq = apply_causal_lpf(t_seg, run.sum_w_sq[s:e], lpf_tau_ms)

            t_query = t_seg + delay_ms
            in_bounds = v_seg & (t_query >= t_cap[0]) & (t_query <= t_cap[-1])
            if lpf_tau_ms > 0.0:
                # 丢弃段首 2*tau 滤波起振过渡段
                in_bounds &= (t_seg - t_seg[0]) >= min(2.0 * lpf_tau_ms, 0.25 * (t_seg[-1] - t_seg[0]))
            if not np.any(in_bounds):
                continue

            p_interp = np.interp(t_query[in_bounds], t_cap, p_cap_valid)
            tau_sq_list.append(seg_tau_sq[in_bounds])
            tau_w_list.append(seg_tau_w[in_bounds])
            w_sq_list.append(seg_w_sq[in_bounds])
            p_cap_list.append(p_interp)
            sat_list.append((run.flags[s:e][in_bounds] & FLAG_CMD_SATURATED) != 0)
            t_list.append(t_seg[in_bounds])
            ridx_list.append(np.full(int(np.count_nonzero(in_bounds)), r_idx, dtype=np.int32))

    if not p_cap_list:
        empty = np.empty(0, dtype=np.float64)
        return (
            empty,
            empty,
            empty,
            empty,
            np.empty(0, dtype=bool),
            empty,
            np.empty(0, dtype=np.int32),
        )
    return (
        np.concatenate(tau_sq_list),
        np.concatenate(tau_w_list),
        np.concatenate(w_sq_list),
        np.concatenate(p_cap_list),
        np.concatenate(sat_list),
        np.concatenate(t_list),
        np.concatenate(ridx_list),
    )


def compute_regime_weights(tau_sq: np.ndarray, tau_w: np.ndarray, w_sq: np.ndarray) -> np.ndarray:
    """对静止/高速空转/低速大扭矩/高功率动态 4 类工况做适度均衡加权，防单段数量悬殊。"""
    n = tau_sq.size
    if n == 0:
        return np.empty(0, dtype=np.float64)
    bucket = np.zeros(n, dtype=np.int32)
    is_static = (w_sq < 5.0) & (tau_sq < 0.1)
    is_air = (~is_static) & (w_sq >= 150.0) & (tau_sq < 0.8)
    is_hi_torque = (~is_static) & (tau_sq >= 2.0) & (w_sq < 120.0)
    is_hi_power = (~is_static) & (tau_w >= 40.0)
    bucket[is_static] = 1
    bucket[is_air] = 2
    bucket[is_hi_torque] = 3
    bucket[is_hi_power] = 4

    weights = np.ones(n, dtype=np.float64)
    active_buckets = [b for b in range(5) if np.any(bucket == b)]
    target = n / max(1, len(active_buckets))
    for b in active_buckets:
        cnt = int(np.count_nonzero(bucket == b))
        w = target / max(cnt, 1)
        weights[bucket == b] = max(0.35, min(3.0, w))
    return weights


def compute_coverage(runs: Sequence[PowerIdRun]) -> dict[str, Any]:
    """评估当前数据集在 4 个正交激励象限的覆盖度，给出直观状态与下一步建议。"""
    tau_sq_all: list[np.ndarray] = []
    tau_w_all: list[np.ndarray] = []
    w_sq_all: list[np.ndarray] = []
    for run in runs:
        vm = build_valid_mask(run, require_output_on=False)
        if np.any(vm):
            tau_sq_all.append(run.sum_tau_fdb_sq[vm])
            tau_w_all.append(run.sum_tau_fdb_w[vm])
            w_sq_all.append(run.sum_w_sq[vm])
    if not tau_sq_all:
        return {
            "total_valid": 0,
            "quadrants": {
                "static": {"count": 0, "target": 80, "ok": False, "label": "静止空载 (P0)"},
                "air_spin": {"count": 0, "target": 150, "ok": False, "label": "高速轻载空转 (K2)"},
                "high_torque": {"count": 0, "target": 120, "ok": False, "label": "低速大扭矩 (K1)"},
                "dynamic": {"count": 0, "target": 150, "ok": False, "label": "高动态功率 (延迟 Δt)"},
            },
            "score_pct": 0,
            "advice": ["尚未导入有效数据，请先录制静止/空转/大扭矩/动态工况。"],
        }

    t2 = np.concatenate(tau_sq_all)
    tw = np.concatenate(tau_w_all)
    w2 = np.concatenate(w_sq_all)

    n_static = int(np.count_nonzero((w2 < 5.0) & (t2 < 0.1)))
    n_air = int(np.count_nonzero((w2 >= 150.0) & (t2 < 0.8)))
    n_torque = int(np.count_nonzero((t2 >= 2.0) & (w2 < 120.0)))
    n_dyn = int(np.count_nonzero((tw >= 30.0) & (t2 >= 0.5) & (w2 >= 50.0)))
    p_mech_std = float(np.std(tw))

    q = {
        "static": {"count": n_static, "target": 80, "ok": n_static >= 80, "label": "静止空载 (P0)"},
        "air_spin": {"count": n_air, "target": 150, "ok": n_air >= 150, "label": "高速轻载空转 (K2)"},
        "high_torque": {"count": n_torque, "target": 120, "ok": n_torque >= 120, "label": "低速大扭矩 (K1)"},
        "dynamic": {
            "count": n_dyn,
            "target": 150,
            "ok": n_dyn >= 150 and p_mech_std >= 15.0,
            "label": "高动态功率 (延迟 Δt)",
            "p_mech_std_w": round(p_mech_std, 1),
        },
    }
    score = int(round(25.0 * sum(min(1.0, item["count"] / item["target"]) for item in q.values())))
    advice: list[str] = []
    if not q["static"]["ok"]:
        advice.append("缺少【静止空载】样本：在急停态点“录静止 P0”录 1~3 秒，以精准分离 P_no_load。")
    if not q["air_spin"]["ok"]:
        advice.append("缺少【高速轻载空转】样本：架空四轮，在 s2=1 跑低/中/高速空转，以解耦 K2。")
    if not q["high_torque"]["ok"]:
        advice.append("缺少【低速大扭矩】样本：落地轻顶障碍物或原地起步，以解耦 K1。")
    if not q["dynamic"]["ok"]:
        advice.append("缺少【高动态功率】样本：地面急加速/小陀螺，以精准识别 0x052 延迟 Δt 与滤波 τ。")
    if not advice:
        advice.append("四类正交激励均已充分覆盖，可直接采信拟合结果并进行留出验证与实车在线预览！")
    return {"total_valid": int(t2.size), "quadrants": q, "score_pct": score, "advice": advice}


def solve_bounded_wls(
    X: np.ndarray,
    y: np.ndarray,
    weights: np.ndarray,
    lower_bounds: Sequence[float],
) -> np.ndarray:
    """精确求解 2~3 变量带下界约束加权最小二乘（遍历全部 2^p 活跃集，全局最优）。"""
    p = X.shape[1]
    assert p <= 4 and len(lower_bounds) == p
    lb = np.asarray(lower_bounds, dtype=np.float64)
    sw = np.sqrt(np.maximum(weights, 0.0))
    Xw = X * sw[:, None]
    yw = y * sw

    best_theta: np.ndarray | None = None
    best_sse = math.inf

    for mask in range(1 << p):
        free = [j for j in range(p) if (mask & (1 << j)) != 0]
        fixed = [j for j in range(p) if (mask & (1 << j)) == 0]
        theta = lb.copy()
        rhs = yw.copy()
        if fixed:
            rhs = rhs - Xw[:, fixed] @ lb[fixed]
        if free:
            sol, _, _, _ = np.linalg.lstsq(Xw[:, free], rhs, rcond=None)
            if np.any(sol < lb[free] - 1e-12):
                continue
            theta[free] = np.maximum(sol, lb[free])
        resid = yw - Xw @ theta
        sse = float(np.dot(resid, resid))
        if sse < best_sse:
            best_sse = sse
            best_theta = theta

    assert best_theta is not None
    return best_theta


def fit_parameters(
    tau_sq: np.ndarray,
    tau_w: np.ndarray,
    w_sq: np.ndarray,
    p_cap: np.ndarray,
    fixed_p0: float | None = None,
    huber_delta: float | None = 5.0,
    base_weights: np.ndarray | None = None,
) -> tuple[float, float, float]:
    y = p_cap - tau_w
    if fixed_p0 is not None:
        X = np.column_stack((tau_sq, w_sq))
        y_adj = y - fixed_p0
        lb = (1e-4, 0.0)
    else:
        X = np.column_stack((tau_sq, w_sq, np.ones_like(tau_sq)))
        y_adj = y
        lb = (1e-4, 0.0, 0.0)

    w0 = np.ones(y_adj.size, dtype=np.float64) if base_weights is None else base_weights
    theta = solve_bounded_wls(X, y_adj, w0, lb)

    if huber_delta is not None and huber_delta > 0.0:
        for _ in range(15):
            resid = y_adj - X @ theta
            abs_r = np.abs(resid)
            h_w = np.where(abs_r <= huber_delta, 1.0, huber_delta / np.maximum(abs_r, 1e-12))
            new_theta = solve_bounded_wls(X, y_adj, w0 * h_w, lb)
            if np.allclose(new_theta, theta, rtol=1e-7, atol=1e-8):
                theta = new_theta
                break
            theta = new_theta

    if fixed_p0 is not None:
        return float(theta[0]), float(theta[1]), float(fixed_p0)
    return float(theta[0]), float(theta[1]), float(theta[2])


def evaluate_predictions(
    tau_sq: np.ndarray,
    tau_w: np.ndarray,
    w_sq: np.ndarray,
    p_cap: np.ndarray,
    k1: float,
    k2: float,
    p0: float,
) -> EvalMetrics:
    n = int(p_cap.size)
    if n == 0:
        return EvalMetrics(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, None, None, 0)

    p_pred = k1 * tau_sq + tau_w + k2 * w_sq + p0
    err = p_cap - p_pred
    abs_err = np.abs(err)

    if n >= 3 and np.std(err[:-1]) > 1e-9 and np.std(err[1:]) > 1e-9:
        rho = float(np.corrcoef(err[:-1], err[1:])[0, 1])
        rho = max(-0.99, min(0.99, rho))
    else:
        rho = 0.0
    n_eff = max(1.0, min(float(n), float(n) * (1.0 - rho) / (1.0 + rho)))

    hi = (p_pred >= 30.0) & (p_cap > 0.0)
    hi_n = int(np.sum(hi))
    if hi_n >= 10:
        ratio = p_cap[hi] / p_pred[hi]
        margin_p95 = float(np.percentile(ratio, 95))
        margin_p99 = float(np.percentile(ratio, 99))
    else:
        margin_p95 = None
        margin_p99 = None

    return EvalMetrics(
        n_samples=n,
        n_eff=n_eff,
        lag1_rho=rho,
        bias_w=float(np.mean(err)),
        rmse_w=float(np.sqrt(np.mean(err * err))),
        mae_w=float(np.mean(abs_err)),
        p95_abs_w=float(np.percentile(abs_err, 95)),
        p99_abs_w=float(np.percentile(abs_err, 99)),
        p95_under_w=float(np.percentile(err, 95)),
        p99_under_w=float(np.percentile(err, 99)),
        margin_p95=margin_p95,
        margin_p99=margin_p99,
        high_power_n=hi_n,
    )


def design_diagnostics(tau_sq: np.ndarray, w_sq: np.ndarray, fixed_p0: bool) -> tuple[float, float]:
    if tau_sq.size < 3:
        return math.inf, 0.0
    s1 = float(np.std(tau_sq))
    s2 = float(np.std(w_sq))
    corr = float(np.corrcoef(tau_sq, w_sq)[0, 1]) if (s1 > 1e-9 and s2 > 1e-9) else 0.0
    cols = [
        tau_sq / max(float(np.sqrt(np.mean(tau_sq * tau_sq))), 1e-9),
        w_sq / max(float(np.sqrt(np.mean(w_sq * w_sq))), 1e-9),
    ]
    if not fixed_p0:
        cols.append(np.ones_like(tau_sq))
    Xn = np.column_stack(cols)
    cond = float(np.linalg.cond(Xn))
    return cond, corr


def identify_power_model(
    train_runs: Sequence[PowerIdRun],
    val_runs: Sequence[PowerIdRun] = (),
    source: str = "fdb",
    delay_min_ms: int = -40,
    delay_max_ms: int = 40,
    delay_step_ms: int = 1,
    lpf_tau_grid_ms: Sequence[float] = (0.0,),
    fixed_p0: float | None = None,
    include_regen: bool = False,
    regen_thresh_w: float = -5.0,
    huber_delta: float | None = 5.0,
    balanced: bool = False,
    require_output_on: bool = False,
) -> FitResult:
    candidates = list(range(delay_min_ms, delay_max_ms + 1, delay_step_ms))
    if 0 not in candidates:
        candidates.append(0)
        candidates.sort()
    tau_grid = sorted({float(t) for t in lpf_tau_grid_ms if float(t) >= 0.0} | {0.0})

    def score_at(
        delay_ms: float, lpf_tau_ms: float
    ) -> tuple[float, tuple[float, float, float], tuple[np.ndarray, ...]] | None:
        tau_sq, tau_w, w_sq, p_cap, _, _, _ = align_runs(
            train_runs, source, delay_ms, lpf_tau_ms=lpf_tau_ms, require_output_on=require_output_on
        )
        if tau_sq.size < 10:
            return None
        mask = np.ones(tau_sq.size, dtype=bool) if include_regen else (tau_w >= regen_thresh_w)
        if np.count_nonzero(mask) < 10:
            return None
        bw = compute_regime_weights(tau_sq[mask], tau_w[mask], w_sq[mask]) if balanced else None
        k1, k2, p0 = fit_parameters(
            tau_sq[mask],
            tau_w[mask],
            w_sq[mask],
            p_cap[mask],
            fixed_p0=fixed_p0,
            huber_delta=huber_delta,
            base_weights=bw,
        )
        m = evaluate_predictions(tau_sq[mask], tau_w[mask], w_sq[mask], p_cap[mask], k1, k2, p0)
        return m.rmse_w, (k1, k2, p0), (tau_sq, tau_w, w_sq, p_cap, mask)

    zero_res = score_at(0.0, 0.0)
    if zero_res is None:
        raise ValueError(f"口径 {source}: 有效训练样本不足（需 >= 10 条四轮+超电同时在线样本）")

    # 阶段 1：tau_lpf = 0 扫描全延迟曲线
    delay_curve_0: list[tuple[float, float]] = []
    best_delay = 0.0
    best_tau = 0.0
    best_rmse = zero_res[0]
    best_params = zero_res[1]
    best_arrays = zero_res[2]

    for d in candidates:
        res = score_at(float(d), 0.0)
        if res is None:
            continue
        delay_curve_0.append((float(d), float(res[0])))
        if res[0] < best_rmse - 1e-9:
            best_rmse = res[0]
            best_delay = float(d)
            best_params = res[1]
            best_arrays = res[2]

    # 阶段 2：若开启一阶低通搜索，在最优延迟附近联合优化 (delay_ms, lpf_tau_ms)
    lpf_curve: list[tuple[float, float]] = [(0.0, best_rmse)]
    if len(tau_grid) > 1:
        local_delays = sorted(
            {
                d
                for d in candidates
                if abs(d - best_delay) <= max(16.0, max(tau_grid))
            }
            | {0}
        )
        for tau_ms in tau_grid:
            if tau_ms == 0.0:
                continue
            tau_best_rmse = math.inf
            for d in local_delays:
                res = score_at(float(d), tau_ms)
                if res is None:
                    continue
                if res[0] < tau_best_rmse:
                    tau_best_rmse = res[0]
                if res[0] < best_rmse - 0.05:  # 需有明确降误差收益才采用非零 tau，避免过拟合
                    best_rmse = res[0]
                    best_delay = float(d)
                    best_tau = tau_ms
                    best_params = res[1]
                    best_arrays = res[2]
            if math.isfinite(tau_best_rmse):
                lpf_curve.append((tau_ms, float(tau_best_rmse)))

    # 固定最优 tau 重算完整 delay_curve 供可视化展示
    if best_tau > 0.0:
        final_delay_curve: list[tuple[float, float]] = []
        for d in candidates:
            res = score_at(float(d), best_tau)
            if res is not None:
                final_delay_curve.append((float(d), float(res[0])))
    else:
        final_delay_curve = delay_curve_0

    tau_sq, tau_w, w_sq, p_cap, fit_mask = best_arrays
    k1, k2, p0 = best_params
    rmse_gain = zero_res[0] - best_rmse
    p_mech_std = float(np.std(tau_w[fit_mask]))
    delay_identifiable = (p_mech_std >= 15.0) and (rmse_gain >= 0.3 or (abs(best_delay) <= 1.0 and best_tau == 0.0))
    if p_mech_std < 15.0 and (abs(best_delay) > 0.0 or best_tau > 0.0) and rmse_gain < 0.3:
        best_delay = 0.0
        best_tau = 0.0
        best_rmse = zero_res[0]
        k1, k2, p0 = zero_res[1]
        tau_sq, tau_w, w_sq, p_cap, fit_mask = zero_res[2]
        rmse_gain = 0.0

    cond, corr = design_diagnostics(tau_sq[fit_mask], w_sq[fit_mask], fixed_p0 is not None)
    train_metrics = evaluate_predictions(tau_sq[fit_mask], tau_w[fit_mask], w_sq[fit_mask], p_cap[fit_mask], k1, k2, p0)

    regen_mask = tau_w < regen_thresh_w
    regen_metrics = (
        evaluate_predictions(tau_sq[regen_mask], tau_w[regen_mask], w_sq[regen_mask], p_cap[regen_mask], k1, k2, p0)
        if np.any(regen_mask)
        else None
    )

    val_metrics = None
    if val_runs:
        vt, vtw, vw, vp, _, _, _ = align_runs(
            val_runs, source, best_delay, lpf_tau_ms=best_tau, require_output_on=require_output_on
        )
        vmask = np.ones(vt.size, dtype=bool) if include_regen else (vtw >= regen_thresh_w)
        if np.any(vmask):
            val_metrics = evaluate_predictions(vt[vmask], vtw[vmask], vw[vmask], vp[vmask], k1, k2, p0)

    return FitResult(
        source=source,
        delay_ms=best_delay,
        lpf_tau_ms=best_tau,
        delay_rmse_gain_w=rmse_gain,
        delay_identifiable=delay_identifiable,
        k1=k1,
        k2=k2,
        p_no_load_w=p0,
        fixed_p0=fixed_p0 is not None,
        huber_delta=huber_delta,
        balanced=balanced,
        cond_number=cond,
        corr_tau_w=corr,
        train_metrics=train_metrics,
        val_metrics=val_metrics,
        regen_metrics=regen_metrics,
        delay_curve=tuple(final_delay_curve),
        lpf_curve=tuple(lpf_curve),
    )


def build_visual_payload(
    train_runs: Sequence[PowerIdRun],
    val_runs: Sequence[PowerIdRun],
    res: FitResult,
    max_series_points: int = 1800,
    max_scatter_points: int = 1200,
) -> dict[str, Any]:
    """生成给 Web Studio / 独立 HTML 报告使用的完整可视化数据结构（JSON 可序列化）。"""
    all_runs = list(train_runs) + list(val_runs)
    t2, tw, w2, pcap, _, t_ms, ridx = align_runs(
        all_runs, res.source, res.delay_ms, lpf_tau_ms=res.lpf_tau_ms
    )
    # 拼出连续展示时间轴，不同 run 间插入 NaN 断点便于前端折线断开
    series_t: list[float | None] = []
    series_pcap: list[float | None] = []
    series_ppred: list[float | None] = []
    series_pmech: list[float | None] = []
    series_pk1: list[float | None] = []
    series_pk2: list[float | None] = []
    series_perr: list[float | None] = []
    series_regen: list[int] = []
    series_run_marks: list[dict[str, Any]] = []

    cursor_s = 0.0
    total_n = t2.size
    stride = max(1, total_n // max(200, max_series_points))

    for ri, run in enumerate(all_runs):
        sel = np.flatnonzero(ridx == ri)
        if sel.size == 0:
            continue
        sel = sel[::stride]
        t_local = (t_ms[sel] - t_ms[sel[0]]) / 1000.0
        pk1 = res.k1 * t2[sel]
        pk2 = res.k2 * w2[sel]
        pmech = tw[sel]
        ppred = pk1 + pmech + pk2 + res.p_no_load_w
        pc = pcap[sel]
        perr = pc - ppred

        series_run_marks.append(
            {
                "name": run.path.name,
                "role": "train" if ri < len(train_runs) else "val",
                "t_start": round(cursor_s, 3),
                "t_end": round(cursor_s + float(t_local[-1]), 3),
            }
        )
        for j in range(sel.size):
            series_t.append(round(cursor_s + float(t_local[j]), 4))
            series_pcap.append(round(float(pc[j]), 3))
            series_ppred.append(round(float(ppred[j]), 3))
            series_pmech.append(round(float(pmech[j]), 3))
            series_pk1.append(round(float(pk1[j]), 3))
            series_pk2.append(round(float(pk2[j]), 3))
            series_perr.append(round(float(perr[j]), 3))
            series_regen.append(1 if float(pmech[j]) < -5.0 else 0)
        cursor_s += float(t_local[-1]) + 0.35
        series_t.append(None)
        series_pcap.append(None)
        series_ppred.append(None)
        series_pmech.append(None)
        series_pk1.append(None)
        series_pk2.append(None)
        series_perr.append(None)
        series_regen.append(0)

    # 散点抽样（激励象限 + P_pred vs P_cap）
    sc_stride = max(1, total_n // max(200, max_scatter_points))
    sc_idx = np.arange(0, total_n, sc_stride)
    ppred_all = res.k1 * t2 + tw + res.k2 * w2 + res.p_no_load_w
    exc_scatter = [
        {
            "w2": round(float(w2[i]), 2),
            "t2": round(float(t2[i]), 3),
            "run": all_runs[int(ridx[i])].path.name,
            "role": "train" if int(ridx[i]) < len(train_runs) else "val",
        }
        for i in sc_idx
    ]
    pred_scatter = [
        {
            "pred": round(float(ppred_all[i]), 2),
            "cap": round(float(pcap[i]), 2),
            "regen": bool(tw[i] < -5.0),
            "role": "train" if int(ridx[i]) < len(train_runs) else "val",
        }
        for i in sc_idx
    ]

    # 0x052 帧间隔直方图
    all_dts: list[float] = []
    for run in all_runs:
        all_dts.extend(summarize_supercap_timing(run)["dt_samples_ms"])
    dt_hist: list[dict[str, Any]] = []
    if all_dts:
        arr = np.asarray(all_dts, dtype=np.float64)
        vals, counts = np.unique(np.round(arr, 1), return_counts=True)
        dt_hist = [{"dt_ms": float(v), "count": int(c)} for v, c in zip(vals, counts)][:40]

    def metrics_to_dict(m: EvalMetrics | None) -> dict[str, Any] | None:
        if m is None:
            return None
        return {
            "n_samples": m.n_samples,
            "n_eff": round(m.n_eff, 1),
            "lag1_rho": round(m.lag1_rho, 3),
            "bias_w": round(m.bias_w, 3),
            "rmse_w": round(m.rmse_w, 3),
            "mae_w": round(m.mae_w, 3),
            "p95_abs_w": round(m.p95_abs_w, 3),
            "p99_abs_w": round(m.p99_abs_w, 3),
            "p95_under_w": round(m.p95_under_w, 3),
            "p99_under_w": round(m.p99_under_w, 3),
            "margin_p95": round(m.margin_p95, 4) if m.margin_p95 is not None else None,
            "margin_p99": round(m.margin_p99, 4) if m.margin_p99 is not None else None,
            "high_power_n": m.high_power_n,
        }

    return {
        "source": res.source,
        "delay_ms": res.delay_ms,
        "lpf_tau_ms": res.lpf_tau_ms,
        "delay_rmse_gain_w": round(res.delay_rmse_gain_w, 3),
        "delay_identifiable": res.delay_identifiable,
        "k1": res.k1,
        "k2": res.k2,
        "p_no_load_w": res.p_no_load_w,
        "fixed_p0": res.fixed_p0,
        "balanced": res.balanced,
        "cond_number": round(res.cond_number, 2) if math.isfinite(res.cond_number) else None,
        "corr_tau_w": round(res.corr_tau_w, 3),
        "train_metrics": metrics_to_dict(res.train_metrics),
        "val_metrics": metrics_to_dict(res.val_metrics),
        "regen_metrics": metrics_to_dict(res.regen_metrics),
        "delay_curve": [[round(d, 1), round(r, 3)] for d, r in res.delay_curve],
        "lpf_curve": [[round(t, 1), round(r, 3)] for t, r in res.lpf_curve],
        "dt_hist": dt_hist,
        "coverage": compute_coverage(train_runs),
        "series": {
            "t": series_t,
            "p_cap": series_pcap,
            "p_pred": series_ppred,
            "p_mech": series_pmech,
            "p_k1": series_pk1,
            "p_k2": series_pk2,
            "p_err": series_perr,
            "regen": series_regen,
            "marks": series_run_marks,
        },
        "exc_scatter": exc_scatter,
        "pred_scatter": pred_scatter,
        "macros": (
            f"#define CHASSIS_POWER_K1                  {res.k1:.6e}f\n"
            f"#define CHASSIS_POWER_K2                  {res.k2:.6e}f\n"
            f"#define CHASSIS_POWER_NO_LOAD_W           {res.p_no_load_w:.3f}f"
        ),
    }


def format_metrics(label: str, m: EvalMetrics) -> str:
    margin_str = (
        f"ratio(P>=30W,n={m.high_power_n}) P95={m.margin_p95:.3f} P99={m.margin_p99:.3f}"
        if m.margin_p95 is not None and m.margin_p99 is not None
        else f"ratio(P>=30W,n={m.high_power_n}) n/a"
    )
    return (
        f"  [{label}] n={m.n_samples} (N_eff={m.n_eff:.1f}, lag1_rho={m.lag1_rho:.2f}): "
        f"bias={m.bias_w:+.2f}W RMSE={m.rmse_w:.2f}W MAE={m.mae_w:.2f}W "
        f"|err| P95={m.p95_abs_w:.2f}W P99={m.p99_abs_w:.2f}W "
        f"under(Pcap-Ppred) P95={m.p95_under_w:+.2f}W P99={m.p99_under_w:+.2f}W | {margin_str}"
    )


def format_fit_result(res: FitResult) -> str:
    lines = [
        f"--- 辨识结果（力矩口径: {res.source}{'，均衡加权' if res.balanced else ''}）---",
        f"  对齐延迟与滤波: dt = {res.delay_ms:+.0f} ms, tau_lpf = {res.lpf_tau_ms:.1f} ms"
        f"（相对 (0,0) 降 RMSE {res.delay_rmse_gain_w:.2f} W，"
        f"{'动态激励充分' if res.delay_identifiable else '动态激励偏弱，延迟可辨识度有限'}）",
        f"  拟合参数: k1 = {res.k1:.6e} W/Nm², k2 = {res.k2:.6e} W/(rad/s)², "
        f"P_no_load = {res.p_no_load_w:.3f} W{' (固定)' if res.fixed_p0 else ''}",
        f"  激励诊断: cond(X) = {res.cond_number:.2f}, corr(Στ², Σω²) = {res.corr_tau_w:+.3f}",
        format_metrics("Train", res.train_metrics),
    ]
    if res.cond_number > 30.0 or abs(res.corr_tau_w) > 0.90:
        lines.append("  [警告] 设计矩阵条件数偏高或 Στ² 与 Σω² 强共线，建议补充：静止空载 + 悬空多档空转 + 低速大扭矩工况！")
    if res.val_metrics is not None:
        lines.append(format_metrics("Val(留出集)", res.val_metrics))
    if res.regen_metrics is not None:
        lines.append(format_metrics("Regen(制动区)", res.regen_metrics))
    lines.extend(
        [
            "  建议回填宏（E2 离线拟合，须 E4 实车限功率闭环验收）：",
            f"    #define CHASSIS_POWER_K1                  {res.k1:.6e}f",
            f"    #define CHASSIS_POWER_K2                  {res.k2:.6e}f",
            f"    #define CHASSIS_POWER_NO_LOAD_W           {res.p_no_load_w:.3f}f",
        ]
    )
    return "\n".join(lines)


def export_csv(run: PowerIdRun, out_path: Path) -> None:
    cols = [
        "idx",
        "tick_start_ms",
        "tick_end_ms",
        "t_center_ms",
        "p_cap_w",
        "p_ref_w",
        "sum_tau_fdb_sq",
        "sum_tau_fdb_w",
        "sum_tau_cmd_sq",
        "sum_tau_cmd_w",
        "sum_w_sq",
        "cap_rx_seq",
        "cap_age_ms",
        "motor_age_max_ms",
        "flags",
        "cap_energy",
        "window_span_ms",
        "valid_count",
        "peak_temp_c",
        "mode",
        "behavior",
    ]
    with out_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.writer(fp)
        writer.writerow(cols)
        for i in range(run.header.count):
            writer.writerow(
                [
                    i,
                    f"{run.tick_start_ms[i]:.3f}",
                    f"{run.tick_end_ms[i]:.3f}",
                    f"{run.t_center_ms[i]:.3f}",
                    f"{run.p_cap_w[i]:.6f}",
                    f"{run.p_ref_w[i]:.5f}",
                    f"{run.sum_tau_fdb_sq[i]:.6f}",
                    f"{run.sum_tau_fdb_w[i]:.6f}",
                    f"{run.sum_tau_cmd_sq[i]:.6f}",
                    f"{run.sum_tau_cmd_w[i]:.6f}",
                    f"{run.sum_w_sq[i]:.6f}",
                    int(run.cap_rx_seq[i]),
                    int(run.cap_age_ms[i]),
                    int(run.motor_age_max_ms[i]),
                    f"0x{int(run.flags[i]):02X}",
                    int(run.cap_energy[i]),
                    int(run.window_span_ms[i]),
                    int(run.valid_count[i]),
                    int(run.peak_temp_c[i]),
                    MODE_NAMES.get(int(run.mode[i]), str(int(run.mode[i]))),
                    BEHAVIOR_NAMES.get(int(run.behavior[i]), str(int(run.behavior[i]))),
                ]
            )


def parse_delay_range(spec: str) -> tuple[int, int]:
    parts = spec.split(":")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("延迟扫描区间格式须为 MIN:MAX，例如 -40:40")
    lo, hi = int(parts[0]), int(parts[1])
    if lo > hi:
        raise argparse.ArgumentTypeError("延迟下限不得大于上限")
    return lo, hi


def parse_float_list(spec: str) -> tuple[float, ...]:
    vals = [float(p.strip()) for p in spec.split(",") if p.strip()]
    return tuple(vals) if vals else (0.0,)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="底盘功率模型 CCMRAM 录制解包与离线辨识工具")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_insp = sub.add_parser("inspect", help="检查一个或多个 .bin 录制文件及 0x052 帧率/时序")
    p_insp.add_argument("files", nargs="+", type=Path)

    p_csv = sub.add_parser("export-csv", help="将单个 .bin 导出为 CSV 便于画图检查")
    p_csv.add_argument("file", type=Path)
    p_csv.add_argument("-o", "--output", required=True, type=Path)

    p_fit = sub.add_parser("fit", help="对齐延迟/一阶滤波并辨识 (k1, k2, P_no_load)")
    p_fit.add_argument("train", nargs="+", type=Path, help="训练集 .bin 文件")
    p_fit.add_argument("--val", nargs="*", type=Path, default=[], help="独立验证集 .bin 文件")
    p_fit.add_argument("--torque", choices=("fdb", "cmd", "both"), default="both", help="力矩口径（默认同时输出 fdb 与 cmd）")
    p_fit.add_argument("--delay-range", type=parse_delay_range, default=(-40, 40), help="延迟扫描区间 ms，默认 -40:40")
    p_fit.add_argument("--delay-step", type=int, default=1, help="延迟扫描步长 ms，默认 1")
    p_fit.add_argument("--lpf-grid", type=parse_float_list, default=(0.0, 4.0, 8.0, 12.0, 16.0, 24.0), help="一阶低通时间常数网格 ms，设 0 关闭")
    p_fit.add_argument("--fixed-p0", type=float, default=None, help="固定空载功率 P_no_load (W)")
    p_fit.add_argument("--include-regen", action="store_true", help="将制动回馈区（Στω < -5 W）也纳入主拟合")
    p_fit.add_argument("--huber-delta", type=float, default=5.0, help="Huber 鲁棒回归阈值 (W)，<=0 关闭退化为纯 NNLS")
    p_fit.add_argument("--balanced", action="store_true", help="按静止/空转/大扭矩/高功率 4 类工况均衡加权")
    p_fit.add_argument("--require-output-on", action="store_true", help="仅使用超电 AB 输出已开启（bit3）的样本")

    args = parser.parse_args(argv)

    if args.cmd == "inspect":
        for path in args.files:
            print(inspect_run(load_dump(path)))
        return 0

    if args.cmd == "export-csv":
        run = load_dump(args.file)
        export_csv(run, args.output)
        print(f"已导出 {run.header.count} 条记录至 {args.output}")
        return 0

    if args.cmd == "fit":
        train_runs = [load_dump(p) for p in args.train]
        val_runs = [load_dump(p) for p in args.val]
        for run in train_runs + val_runs:
            print(inspect_run(run))
        cov = compute_coverage(train_runs)
        print(f"\n=== 训练集四象限激励覆盖评分: {cov['score_pct']}% ===")
        for line in cov["advice"]:
            print("  -", line)
        sources = ("fdb", "cmd") if args.torque == "both" else (args.torque,)
        huber = args.huber_delta if args.huber_delta > 0.0 else None
        for src in sources:
            res = identify_power_model(
                train_runs=train_runs,
                val_runs=val_runs,
                source=src,
                delay_min_ms=args.delay_range[0],
                delay_max_ms=args.delay_range[1],
                delay_step_ms=args.delay_step,
                lpf_tau_grid_ms=args.lpf_grid,
                fixed_p0=args.fixed_p0,
                include_regen=args.include_regen,
                huber_delta=huber,
                balanced=args.balanced,
                require_output_on=args.require_output_on,
            )
            print()
            print(format_fit_result(res))
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
