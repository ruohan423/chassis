#!/usr/bin/env python3
"""EmberProbe 无线 DAPLink 桥接模块（零探头冲突，复用 VS Code EmberProbe 会话）。

所有读/写均严格通过 .agents/skills/mcu-variables/scripts/{read,write,sampling}.js 调用 EmberProbe Agent Bridge：
- 绝不启动竞争 OpenOCD 进程，不暂停正在运行的目标；
- 写 RAM 严格保留 EmberProbe 两步确认流（未开启侧边栏免确认时返回 confirmationRequired 计划由用户确认）；
- 无线拉取 CCMRAM 录包采用自适应切片（64 -> 32 -> 16 -> 8 帧/片）并实时回调进度，自动打包为标准 .bin。
"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
from typing import Any, Callable

import chassis_power_id as pid_tool

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = ROOT / ".agents/skills/mcu-variables/scripts"
READ_JS = SCRIPTS_DIR / "read.js"
WRITE_JS = SCRIPTS_DIR / "write.js"
SAMPLING_JS = SCRIPTS_DIR / "sampling.js"

LIVE_WATCH_VARS = [
    "chassis_power_id_live.p_cap_w",
    "chassis_power_id_live.p_model_w",
    "chassis_power_id_live.p_err_w",
    "chassis_power_id_live.cap_hz_est",
    "chassis_power_id_live.progress_pct",
]


class EmberProbeError(RuntimeError):
    def __init__(self, message: str, diagnostic: dict[str, Any] | None = None):
        super().__init__(message)
        self.diagnostic = diagnostic or {}


def _run_node(script: Path, args: list[str], timeout_s: float = 25.0) -> dict[str, Any]:
    cmd = ["node", str(script), "--workspace", str(ROOT), *args]
    proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout_s)
    stdout = proc.stdout.strip()
    stderr = proc.stderr.strip()
    if proc.returncode != 0:
        diag: dict[str, Any] = {}
        for raw in (stderr, stdout):
            if not raw:
                continue
            try:
                diag = json.loads(raw.splitlines()[-1])
                break
            except Exception:
                pass
        err_obj = diag.get("error", {}) if isinstance(diag, dict) else {}
        msg = err_obj.get("message") or stderr or stdout or f"{script.name} exited with {proc.returncode}"
        raise EmberProbeError(msg, diag)
    if not stdout:
        return {}
    return json.loads(stdout.splitlines()[-1])


def _extract_struct_fields(item: dict[str, Any]) -> dict[str, Any]:
    """把 EmberProbe 返回的 DWARF 结构体树拍平为 {field_name: value}。"""
    out: dict[str, Any] = {}
    tree = item.get("tree") if isinstance(item, dict) else None
    if not isinstance(tree, dict):
        return out
    for field in tree.get("fields", []):
        name = field.get("name")
        if not name:
            continue
        val = field.get("value")
        if val is None and "valueText" in field:
            try:
                val = float(field["valueText"])
            except Exception:
                val = field["valueText"]
        out[name] = val
    return out


def _extract_array_elements(item: dict[str, Any]) -> list[dict[str, Any]]:
    """把 EmberProbe 返回的 struct 数组切片树解成字典列表。"""
    tree = item.get("tree") if isinstance(item, dict) else None
    if not isinstance(tree, dict) or tree.get("kind") != "array":
        return []
    rows: list[dict[str, Any]] = []
    for elem in tree.get("elements", []):
        row = {"_index": elem.get("index")}
        for field in elem.get("fields", []):
            name = field.get("name")
            if not name:
                continue
            val = field.get("value")
            if val is None and "valueText" in field:
                try:
                    val = float(field["valueText"])
                except Exception:
                    val = field["valueText"]
            row[name] = val
        rows.append(row)
    return rows


def read_live_status() -> dict[str, Any]:
    """一次无侵入读取 chassis_power_id_live 与 chassis_power_id_ctrl。"""
    res = _run_node(READ_JS, ["--variables", "chassis_power_id_live,chassis_power_id_ctrl"])
    values = res.get("values", {})
    live = _extract_struct_fields(values.get("chassis_power_id_live", {}))
    ctrl = _extract_struct_fields(values.get("chassis_power_id_ctrl", {}))
    return {
        "firmwareConsistency": res.get("firmwareConsistency", "unknown"),
        "warnings": res.get("warnings", []),
        "partial": bool(res.get("partial", False)),
        "variableErrors": res.get("variableErrors", []),
        "live": live,
        "ctrl": ctrl,
    }


def write_variables(
    assignments: dict[str, Any],
    confirmation_id: str | None = None,
    remember: bool = False,
) -> dict[str, Any]:
    """经 EmberProbe 写变量；若需确认则原样返回 confirmationRequired 计划给前端/用户确认。"""
    spec = ",".join(f"{k}={v}" for k, v in assignments.items())
    args = ["--set", spec]
    if confirmation_id:
        args += ["--confirm", confirmation_id]
        if remember:
            args.append("--remember")
    return _run_node(WRITE_JS, args)


def add_live_watches_to_emberprobe(start_sampling: bool = True, interval_ms: int = 100) -> dict[str, Any]:
    """把实时功率对比变量一键加入 EmberProbe 侧边栏与曲线图。"""
    add_res = _run_node(READ_JS, ["--add-to", "both", "--variables", ",".join(LIVE_WATCH_VARS)])
    samp_res = None
    if start_sampling:
        samp_res = _run_node(SAMPLING_JS, ["--start", "--interval", str(interval_ms)])
    return {"added": add_res, "sampling": samp_res}


def pull_ccmr_log(
    out_path: Path,
    progress_cb: Callable[[int, int, str], None] | None = None,
) -> tuple[Path, pid_tool.PowerIdRun]:
    """通过 EmberProbe 无线切片拉取 chassis_power_id_log 并保存为标准 .bin 文件。"""
    if progress_cb:
        progress_cb(0, 1, "正在读取 CCMRAM 录制头 (chassis_power_id_log.header)...")
    hdr_res = _run_node(READ_JS, ["--variables", "chassis_power_id_log.header"])
    hdr_map = _extract_struct_fields(hdr_res.get("values", {}).get("chassis_power_id_log.header", {}))
    if not hdr_map or int(hdr_map.get("magic", 0)) != pid_tool.PWID_MAGIC:
        raise EmberProbeError(
            "未读到有效的 chassis_power_id_log.header（请确认已用 CHASSIS_POWER_ID_ENABLE=1 编译烧录）",
            hdr_res,
        )

    header = pid_tool.PowerIdHeader(
        magic=int(hdr_map["magic"]),
        version=int(hdr_map["version"]),
        header_size=int(hdr_map["header_size"]),
        sample_size=int(hdr_map["sample_size"]),
        capacity=int(hdr_map["capacity"]),
        count=int(hdr_map["count"]),
        dropped_cycles=int(hdr_map["dropped_cycles"]),
        total_cycles=int(hdr_map["total_cycles"]),
        decimation=int(hdr_map["decimation"]),
        state=int(hdr_map["state"]),
        start_tick_ms=int(hdr_map["start_tick_ms"]),
        stop_tick_ms=int(hdr_map["stop_tick_ms"]),
        period_s=float(hdr_map["period_s"]),
        raw_per_nm=float(hdr_map["raw_per_nm"]),
        reduction_ratio=float(hdr_map["reduction_ratio"]),
        run_id=int(hdr_map["run_id"]),
    )

    total = header.count
    if total == 0:
        raise EmberProbeError("车端录制计数 count == 0，请先触发录制并等待录完后再拉取。")

    samples: list[tuple[Any, ...]] = []
    chunk = 64
    idx = 0
    while idx < total:
        end = min(total - 1, idx + chunk - 1)
        expr = f"chassis_power_id_log.samples[{idx}:{end}]"
        if progress_cb:
            progress_cb(idx, total, f"无线拉取切片 {expr} ({idx}/{total})...")
        try:
            res = _run_node(READ_JS, ["--variables", expr], timeout_s=30.0)
        except EmberProbeError as exc:
            code = exc.diagnostic.get("error", {}).get("code", "")
            if "BUDGET" in str(code) and chunk > 8:
                chunk = max(8, chunk // 2)
                continue
            raise

        item = res.get("values", {}).get(expr, {})
        # 若单次读取仍命中节点预算返回 partial/variableErrors，自动缩小切片重试
        if res.get("partial") and not item.get("tree") and chunk > 8:
            chunk = max(8, chunk // 2)
            continue

        elems = _extract_array_elements(item)
        if len(elems) != (end - idx + 1):
            if chunk > 8:
                chunk = max(8, chunk // 2)
                continue
            raise EmberProbeError(f"切片 {expr} 返回元素数 {len(elems)} 与预期 {end - idx + 1} 不一致", res)

        for row in elems:
            samples.append(
                (
                    int(row["tick_start_ms"]) & 0xFFFFFFFF,
                    float(row["p_cap_w"]),
                    float(row["sum_tau_fdb_sq"]),
                    float(row["sum_tau_fdb_w"]),
                    float(row["sum_tau_cmd_sq"]),
                    float(row["sum_tau_cmd_w"]),
                    float(row["sum_w_sq"]),
                    int(row["p_ref_q5"]),
                    int(row["cap_rx_seq"]) & 0xFFFF,
                    int(row["cap_age_ms"]) & 0xFF,
                    int(row["motor_age_max_ms"]) & 0xFF,
                    int(row["flags"]) & 0xFF,
                    int(row["cap_energy"]) & 0xFF,
                    int(row["window_span_ms"]) & 0xFF,
                    int(row["valid_count"]) & 0xFF,
                    int(row["peak_temp_c"]) & 0xFF,
                    int(row["mode_behavior"]) & 0xFF,
                )
            )
        idx = end + 1

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(pid_tool.pack_dump_bytes(header, samples))
    if progress_cb:
        progress_cb(total, total, f"拉取完成：{out_path.name} ({total} 帧)")
    return out_path, pid_tool.load_dump(out_path)
