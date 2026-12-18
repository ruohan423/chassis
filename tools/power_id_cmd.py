#!/usr/bin/env python3
"""AI / 终端与 VS Code 可视化工作台双向同步的统一命令入口。

所有命令优先通过正在运行的 Studio（http://127.0.0.1:8765）执行，使 VS Code 内置面板在 1 秒内同步刷新曲线、
状态灯与「人机协同指令流」；若 Studio 未启动则自动回退本地/EmberProbe 直接执行。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any
from urllib.error import URLError
from urllib.request import ProxyHandler, Request, build_opener

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import chassis_power_id_studio as studio  # noqa: E402
import emberprobe_bridge as ep  # noqa: E402

_NO_PROXY_OPENER = build_opener(ProxyHandler({}))


def _http(base: str, method: str, path: str, body: dict[str, Any] | None = None, timeout: float = 30.0) -> dict[str, Any]:
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = Request(
        base.rstrip("/") + path,
        data=data,
        method=method,
        headers={"Content-Type": "application/json"},
    )
    with _NO_PROXY_OPENER.open(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _studio_alive(base: str) -> bool:
    try:
        _http(base, "GET", "/api/state", timeout=0.6)
        return True
    except Exception:
        return False


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="功率标定人机协同统一命令工具（与 VS Code 面板实时同步）")
    parser.add_argument("--studio", default="http://127.0.0.1:8765", help="Studio 服务地址")
    parser.add_argument("--dir", type=Path, default=Path("power_id_logs"), help="录包目录（离线回退时使用）")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="输出当前面板会话状态 + 车端实时遥测 JSON")
    p_arm = sub.add_parser("arm", help="设置采样分频并让车端进入 ARMED（准备下一组）")
    p_arm.add_argument("--decimation", type=int, choices=(1, 2, 5), default=None)
    p_arm.add_argument("--confirm", default=None)
    p_arm.add_argument("--remember", action="store_true")

    p_start = sub.add_parser("start-idle", help="立即触发录制（含 STOP 静止测 P0）")
    p_start.add_argument("--confirm", default=None)
    p_start.add_argument("--remember", action="store_true")

    p_stop = sub.add_parser("stop", help="提前冻结当前录制到 DONE")
    p_stop.add_argument("--confirm", default=None)
    p_stop.add_argument("--remember", action="store_true")

    p_pull = sub.add_parser("pull", help="经 EmberProbe 无线拉取当前录包并自动重拟合刷新 VS Code 面板")
    p_pull.add_argument("--tag", default="dyn_train", help="文件前缀：idle / air / torque / dyn_train / dyn_val")

    p_fit = sub.add_parser("fit", help="按当前面板勾选（或指定文件）重拟合并刷新面板与 DASHBOARD.md")
    p_fit.add_argument("--source", choices=("fdb", "cmd"), default=None)
    p_fit.add_argument("--fixed-p0", type=float, default=None)
    p_fit.add_argument("--train", nargs="*", default=[])
    p_fit.add_argument("--val", nargs="*", default=[])

    p_prev = sub.add_parser("preview", help="将最新拟合参数写入车端 preview_*（免重烧在线验证）")
    p_prev.add_argument("--confirm", default=None)
    p_prev.add_argument("--remember", action="store_true")

    sub.add_parser("watches", help="一键把实时功率对比变量加入 EmberProbe 侧边栏与图表")

    args = parser.parse_args(argv)
    alive = _studio_alive(args.studio)

    if args.cmd == "status":
        out: dict[str, Any] = {"studio_connected": alive}
        if alive:
            out["session"] = _http(args.studio, "GET", "/api/state")
            try:
                out["live"] = _http(args.studio, "GET", "/api/live")
            except Exception as exc:
                out["live_error"] = str(exc)
        else:
            ctx = studio.StudioContext(args.dir)
            out["session"] = {"runs": ctx.list_runs(), "roles": ctx.last_roles, "options": ctx.last_options}
            try:
                out["live"] = ep.read_live_status()
            except Exception as exc:
                out["live_error"] = str(exc)
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0

    if args.cmd in ("arm", "start-idle", "stop"):
        assign: dict[str, Any] = {}
        if args.cmd == "arm":
            if args.decimation is not None:
                assign["chassis_power_id_ctrl.decimation"] = args.decimation
            assign["chassis_power_id_ctrl.cmd"] = 2
            label = f"ARM (decimation={args.decimation or '保持'})"
        elif args.cmd == "start-idle":
            assign["chassis_power_id_ctrl.cmd"] = 1
            label = "录静止 P0 (START)"
        else:
            assign["chassis_power_id_ctrl.cmd"] = 3
            label = "提前冻结 (STOP)"
        if alive:
            res = _http(
                args.studio,
                "POST",
                "/api/write",
                {"assignments": assign, "actor": "AI", "label": label, "confirmationId": args.confirm, "remember": args.remember},
            )
        else:
            res = ep.write_variables(assign, confirmation_id=args.confirm, remember=args.remember)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "watches":
        res = _http(args.studio, "POST", "/api/watches", {"actor": "AI"}) if alive else ep.add_live_watches_to_emberprobe()
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "pull":
        if alive:
            start = _http(args.studio, "POST", "/api/pull", {"tag": args.tag, "actor": "AI", "auto_fit": True})
            job_id = start["jobId"]
            while True:
                time.sleep(0.35)
                st = _http(args.studio, "GET", f"/api/pull/{job_id}")
                if st.get("finished"):
                    print(json.dumps(st, ensure_ascii=False, indent=2))
                    return 1 if st.get("error") else 0
        else:
            ctx = studio.StudioContext(args.dir)
            job_id = ctx.start_pull(args.tag, actor="AI", auto_fit=True)
            while True:
                time.sleep(0.35)
                st = ctx.jobs[job_id]
                if st.get("finished"):
                    print(json.dumps(st, ensure_ascii=False, indent=2))
                    return 1 if st.get("error") else 0

    if args.cmd == "fit":
        body: dict[str, Any] = {"actor": "AI"}
        if args.train:
            body["train"] = args.train
        if args.val:
            body["val"] = args.val
        if args.source is not None:
            body["source"] = args.source
        if args.fixed_p0 is not None:
            body["fixed_p0"] = args.fixed_p0
        res = _http(args.studio, "POST", "/api/fit", body) if alive else studio.StudioContext(args.dir).fit(body)
        summary = {k: res[k] for k in ("source", "k1", "k2", "p_no_load_w", "delay_ms", "lpf_tau_ms", "cond_number", "coverage", "train_metrics", "val_metrics", "macros")}
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "preview":
        st = _http(args.studio, "GET", "/api/state") if alive else json.loads((args.dir / "session.json").read_text(encoding="utf-8"))
        fit = st.get("fit") or st.get("summary")
        if not fit:
            print(json.dumps({"error": "尚无拟合结果，请先执行 fit"}, ensure_ascii=False))
            return 1
        assign = {
            "chassis_power_id_ctrl.preview_k1": round(float(fit["k1"]), 6),
            "chassis_power_id_ctrl.preview_k2": float(f"{fit['k2']:.6e}"),
            "chassis_power_id_ctrl.preview_p0": round(float(fit["p_no_load_w"]), 4),
        }
        label = f"写入预览 K1={fit['k1']:.3f}"
        if alive:
            res = _http(
                args.studio,
                "POST",
                "/api/write",
                {"assignments": assign, "actor": "AI", "label": label, "confirmationId": args.confirm, "remember": args.remember},
            )
        else:
            res = ep.write_variables(assign, confirmation_id=args.confirm, remember=args.remember)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0

    return 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except URLError as exc:
        print(json.dumps({"error": str(exc)}, ensure_ascii=False))
        raise SystemExit(1)
