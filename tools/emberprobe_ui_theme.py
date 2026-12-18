#!/usr/bin/env python3
"""VS Code Dark Modern + EmberProbe 统一仪器面板视觉令牌、基础 CSS 与矢量 SVG 渲染原语。

供所有离线标定工作台与看板共享（chassis_power_id_studio / imu_thermal_id_studio / imu_thermal_id）：
- 中性炭黑表面层级严格对齐 VS Code Dark Modern（#1e1e1e / #181818 / #252526 / #2d2d30 / #303033），无蓝灰偏色；
- 主强调色对齐 EmberProbe 余烬橙（#e07a2f / #ee883b）；
- 波形与语义通道色对齐 VS Code Dark+ 校准色板（#4ec9b0 / #569cd6 / #d7ba7d / #c586c0 / #f48771）。
"""

from __future__ import annotations

import hashlib
import html as html_lib
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import socket
import time
from typing import Any
from urllib.request import ProxyHandler, Request, build_opener


PALETTE = {
    # VS Code Dark Modern 中性炭黑表面
    "bg": "#1e1e1e",
    "bg_deep": "#181818",
    "bg_well": "#141415",
    "bg_panel": "#1f1f1f",
    "bg_surface": "#252526",
    "bg_surface_2": "#2a2a2c",
    "input_bg": "#2d2d30",
    "hover": "#2f2f32",
    "border": "#303033",
    "border_subtle": "#262628",
    "border_strong": "#3e3e42",
    "grid": "#222224",
    "grid_major": "#2d2d30",
    "zero_line": "#424246",
    # 文本层级
    "text": "#d4d4d4",
    "text_bright": "#ececec",
    "muted": "#8e8e93",
    "dim": "#68686d",
    # EmberProbe 主色 + VS Code Dark+ 通道/语义色
    "ember": "#e07a2f",
    "ember_hi": "#ee883b",
    "ch_cap": "#4ec9b0",
    "ch_pred": "#e07a2f",
    "ch_mech": "#569cd6",
    "ch_k1": "#d7ba7d",
    "ch_k2": "#c586c0",
    "err": "#f48771",
    "ok": "#4ec9b0",
    "warn": "#d7ba7d",
    "info": "#569cd6",
}


EMBERPROBE_BASE_CSS = r"""
:root {
  /* VS Code Dark Modern + EmberProbe 中性暗色令牌 */
  --bg: #1e1e1e;
  --bg-deep: #181818;
  --bg-well: #141415;
  --panel: #1f1f1f;
  --surface: #252526;
  --surface-2: #2a2a2c;
  --input-bg: #2d2d30;
  --hover: #323235;
  --border: #303033;
  --border-subtle: #262628;
  --border-strong: #424246;

  --text: #d4d4d4;
  --text-bright: #ececec;
  --muted: #8e8e93;
  --dim: #68686d;

  --ember: #e07a2f;
  --ember-hi: #ee883b;
  --ember-soft: rgba(224, 122, 47, 0.15);

  --ok: #4ec9b0;
  --ok-soft: rgba(78, 201, 176, 0.12);
  --warn: #d7ba7d;
  --warn-soft: rgba(215, 186, 125, 0.13);
  --err: #f48771;
  --err-soft: rgba(244, 135, 113, 0.14);
  --info: #569cd6;
  --info-soft: rgba(86, 156, 214, 0.13);

  /* 示波器校准通道色（与 VS Code Dark+ / EmberProbe 统一） */
  --ch-cap: #4ec9b0;
  --ch-pred: #e07a2f;
  --ch-mech: #569cd6;
  --ch-k1: #d7ba7d;
  --ch-k2: #c586c0;
  --ch-err: #f48771;

  --inspector-w: 316px;
  --font-ui: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
  --font-mono: "Cascadia Code", "JetBrains Mono", "Fira Code", Consolas, monospace;
}

* { box-sizing: border-box; }
html, body {
  margin: 0; height: 100%;
  background: var(--bg); color: var(--text);
  font: 12px/1.38 var(--font-ui);
  -webkit-font-smoothing: antialiased;
  overflow: hidden;
}
body { display: flex; flex-direction: column; height: 100vh; }

::-webkit-scrollbar { width: 6px; height: 6px; }
::-webkit-scrollbar-track { background: var(--bg-deep); }
::-webkit-scrollbar-thumb { background: #363639; border-radius: 3px; }
::-webkit-scrollbar-thumb:hover { background: #4a4a4f; }

.mono { font-family: var(--font-mono); font-variant-numeric: tabular-nums; }
.hidden { display: none !important; }
.row { display: flex; gap: 4px; align-items: center; flex-wrap: wrap; }

/* 1. 顶部紧凑工具栏 */
header.toolbar {
  display: flex; align-items: center; justify-content: space-between; gap: 8px;
  min-height: 34px; padding: 3px 10px; flex: 0 0 auto;
  background: var(--surface); border-bottom: 1px solid var(--border);
  overflow-x: auto;
}
.brand {
  display: inline-flex; align-items: center; gap: 7px; flex: 0 0 auto;
  font-size: 12px; font-weight: 600; color: var(--text-bright);
  white-space: nowrap;
}
.brand-emblem {
  width: 18px; height: 18px; border-radius: 3px;
  background: #1b1816; border: 1px solid rgba(224, 122, 47, 0.55);
  display: inline-flex; align-items: center; justify-content: center;
}
.toolbar-actions { display: inline-flex; align-items: center; gap: 5px; flex: 0 0 auto; }
.sep { width: 1px; height: 15px; background: var(--border); margin: 0 2px; flex: 0 0 auto; }

/* 状态胶囊与微 LED */
.tag {
  display: inline-flex; align-items: center; gap: 4px; padding: 1px 6px;
  border-radius: 3px; font: 10.5px/1.4 var(--font-mono);
  background: var(--bg-deep); color: var(--muted);
  border: 1px solid var(--border); white-space: nowrap;
}
.b-ok { color: var(--ok); border-color: rgba(78, 201, 176, 0.35); background: var(--ok-soft); }
.b-warn { color: var(--warn); border-color: rgba(215, 186, 125, 0.35); background: var(--warn-soft); }
.b-err { color: var(--err); border-color: rgba(244, 135, 113, 0.38); background: var(--err-soft); }
.b-ember { color: var(--ember-hi); border-color: rgba(224, 122, 47, 0.45); background: var(--ember-soft); }
.b-info { color: var(--info); border-color: rgba(86, 156, 214, 0.38); background: var(--info-soft); }

.led { width: 6px; height: 6px; border-radius: 50%; flex: 0 0 auto; background: #5a5a5e; }
.led-ok { background: var(--ok); box-shadow: 0 0 5px rgba(78, 201, 176, 0.5); }
.led-warn { background: var(--warn); box-shadow: 0 0 5px rgba(215, 186, 125, 0.45); }
.led-err { background: var(--err); box-shadow: 0 0 5px rgba(244, 135, 113, 0.55); }
.led-ember { background: var(--ember-hi); box-shadow: 0 0 6px rgba(224, 122, 47, 0.6); }
.led-idle { background: #5a5a5e; }
@keyframes pulseLed { 0%, 100% { opacity: 1; } 50% { opacity: 0.32; } }
.led-pulse { animation: pulseLed 1.05s ease-in-out infinite; }

/* 2. 单行全链路状态条 */
.pipeline {
  display: flex; align-items: stretch; flex: 0 0 auto;
  height: 25px; background: var(--bg-deep); border-bottom: 1px solid var(--border);
  overflow-x: auto;
}
.stage {
  display: inline-flex; align-items: center; gap: 5px;
  padding: 0 9px; border-right: 1px solid var(--border-subtle);
  flex: 1 0 auto; min-width: 112px; font-size: 10.5px;
  white-space: nowrap; user-select: none;
}
.stage:last-child { border-right: none; }
.stage.clickable { cursor: pointer; }
.stage.clickable:hover { background: rgba(255, 255, 255, 0.03); }
.stage-k { color: var(--muted); }
.stage-v {
  margin-left: auto; font: 10.5px/1 var(--font-mono); color: var(--text-bright);
  font-variant-numeric: tabular-nums;
}

/* 3. 主工作台与拖拽分割条 */
.workbench {
  flex: 1; display: flex; min-height: 0; min-width: 0; overflow: hidden;
}
.chart-stage {
  flex: 1; display: flex; flex-direction: column; min-width: 0; min-height: 0;
  background: var(--bg);
}
.v-sash {
  width: 5px; flex: 0 0 5px; cursor: col-resize; position: relative;
  background: var(--bg-deep); border-left: 1px solid var(--border);
}
.v-sash::after {
  content: ""; position: absolute; inset: 0 1px;
  background: transparent; transition: background 0.12s;
}
.v-sash:hover::after, .v-sash.dragging::after { background: var(--ember); }

/* 4. 模式预设与自由窗口选择栏 */
.scope-bar {
  display: flex; align-items: center; justify-content: space-between; gap: 6px;
  min-height: 30px; padding: 2px 8px; flex: 0 0 auto;
  background: var(--surface); border-bottom: 1px solid var(--border);
  overflow-x: auto;
}
.seg-group {
  display: inline-flex; align-items: center;
  background: var(--bg-deep); border: 1px solid var(--border); border-radius: 3px;
  padding: 1px; gap: 1px; flex: 0 0 auto;
}
.seg-btn {
  height: 20px; padding: 0 7px; border: none; border-radius: 2px;
  background: transparent; color: var(--muted);
  font: 11px/1 var(--font-ui); cursor: pointer; white-space: nowrap;
}
.seg-btn:hover { color: var(--text-bright); background: rgba(255, 255, 255, 0.04); }
.seg-btn.active { background: var(--surface-2); color: var(--text-bright); font-weight: 600; }
.seg-btn.active-ember { background: var(--ember-soft); color: var(--ember-hi); font-weight: 600; }

.win-chip {
  height: 20px; padding: 0 6px; border-radius: 2px; border: 1px solid transparent;
  background: transparent; color: var(--dim); font: 10.5px/1 var(--font-ui);
  cursor: pointer; display: inline-flex; align-items: center; gap: 4px; white-space: nowrap;
}
.win-chip:hover { color: var(--text); background: rgba(255, 255, 255, 0.03); }
.win-chip.on {
  color: var(--text-bright); background: var(--surface-2);
  border-color: var(--border-strong);
}
.win-chip .wdot { width: 5px; height: 5px; border-radius: 50%; background: var(--dim); }
.win-chip.on .wdot { background: var(--ember); }

.scope-right { display: inline-flex; align-items: center; gap: 4px; flex: 0 0 auto; }

.chart-body {
  flex: 1; min-height: 0; overflow-y: auto; padding: 7px 8px 10px;
  display: flex; flex-direction: column; gap: 7px;
}
.charts-grid {
  display: grid; gap: 7px;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  align-items: start;
}
.charts-grid.cols-1 { grid-template-columns: minmax(0, 1fr); }
.charts-grid.cols-2 { grid-template-columns: repeat(2, minmax(0, 1fr)); }
@media (max-width: 780px) { .charts-grid.cols-auto { grid-template-columns: minmax(0, 1fr); } }
.span-2 { grid-column: 1 / -1; }

/* 可调/可拖序/可独显窗口 */
.plot-panel {
  background: var(--panel); border: 1px solid var(--border); border-radius: 3px;
  display: flex; flex-direction: column; min-width: 0; overflow: hidden;
  transition: border-color 0.12s;
}
.plot-panel.drag-over { border-color: var(--ember); box-shadow: 0 0 0 1px var(--ember); }
.plot-panel.dragging-src { opacity: 0.5; }

.plot-hd {
  display: flex; align-items: center; justify-content: space-between; gap: 6px;
  height: 26px; padding: 0 7px;
  background: var(--surface); border-bottom: 1px solid var(--border);
  user-select: none; cursor: grab;
}
.plot-hd:active { cursor: grabbing; }
.plot-title {
  display: inline-flex; align-items: center; gap: 5px; min-width: 0;
  font-size: 11px; font-weight: 600; color: var(--text-bright);
  white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
}
.plot-grip { color: var(--dim); font-size: 11px; letter-spacing: -1px; margin-right: 1px; }
.plot-actions { display: inline-flex; align-items: center; gap: 3px; flex: 0 0 auto; }

.icon-btn {
  height: 19px; min-width: 20px; padding: 0 4px;
  border: 1px solid transparent; border-radius: 2px;
  background: transparent; color: var(--muted);
  font: 11px/1 var(--font-mono); cursor: pointer;
  display: inline-flex; align-items: center; justify-content: center;
}
.icon-btn:hover { color: var(--text-bright); background: var(--hover); border-color: var(--border); }
.icon-btn.active { color: var(--ember-hi); background: var(--ember-soft); border-color: rgba(224, 122, 47, 0.45); }

.plot-bd { padding: 6px 7px; display: flex; flex-direction: column; gap: 5px; min-width: 0; }

.h-resize {
  height: 6px; cursor: ns-resize; position: relative;
  background: var(--panel); border-top: 1px solid var(--border-subtle);
  display: flex; align-items: center; justify-content: center;
}
.h-resize::after {
  content: ""; width: 28px; height: 2px; border-radius: 1px;
  background: var(--border-strong); transition: background 0.12s, width 0.12s;
}
.h-resize:hover::after, .h-resize.dragging::after { background: var(--ember); width: 46px; }

.inner-sash {
  height: 5px; cursor: ns-resize; position: relative;
  display: flex; align-items: center; justify-content: center;
}
.inner-sash::after {
  content: ""; width: 100%; height: 1px; background: var(--border-subtle);
  transition: background 0.12s, height 0.12s;
}
.inner-sash:hover::after, .inner-sash.dragging::after { background: var(--ember); height: 2px; }

/* 通道胶囊与画布容器 */
.channel-strip {
  display: flex; align-items: center; gap: 4px; flex-wrap: wrap;
  padding: 3px 5px; border-radius: 2px;
  background: var(--bg-deep); border: 1px solid var(--border-subtle);
}
.ch-pill {
  display: inline-flex; align-items: center; gap: 4px;
  padding: 1px 6px; height: 20px; border-radius: 2px; cursor: pointer;
  background: var(--surface); border: 1px solid var(--border);
  font-size: 10.5px; user-select: none;
  transition: opacity 0.1s, border-color 0.1s;
}
.ch-pill:hover { border-color: var(--border-strong); background: var(--hover); }
.ch-pill.off { opacity: 0.36; background: var(--bg-deep); }
.ch-pill.off .ch-name { text-decoration: line-through; }
.ch-bar { width: 9px; height: 2px; flex: 0 0 auto; }
.ch-bar.dashed { background: repeating-linear-gradient(90deg, currentColor 0 4px, transparent 4px 6px) !important; }
.ch-name { color: var(--muted); font-family: var(--font-mono); font-size: 10.5px; }
.ch-val { font: 10.5px/1 var(--font-mono); color: var(--text-bright); min-width: 44px; text-align: right; }
.ch-right {
  margin-left: auto; display: inline-flex; align-items: center; gap: 7px;
  font: 10.5px/1 var(--font-mono); color: var(--muted);
}

.canvas-well {
  position: relative; background: var(--bg-well);
  border: 1px solid var(--border-subtle); border-radius: 2px; overflow: hidden;
}
canvas { width: 100%; display: block; background: transparent; }
canvas.scope-interactive { cursor: crosshair; }
canvas.scope-dragging { cursor: grabbing; }

.scope-hud {
  position: absolute; top: 24px; left: 60px; pointer-events: none; z-index: 5;
  background: rgba(24, 24, 24, 0.94); border: 1px solid var(--border-strong);
  border-radius: 3px; padding: 4px 7px; min-width: 132px;
  font: 10.5px/1.45 var(--font-mono); color: var(--text);
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.5);
  display: none;
}
.scope-hud.frozen { border-color: rgba(224, 122, 47, 0.75); }
.hud-hd {
  display: flex; justify-content: space-between; gap: 8px;
  padding-bottom: 2px; margin-bottom: 2px;
  border-bottom: 1px solid var(--border-subtle); color: var(--text-bright); font-weight: 600;
}
.hud-row { display: flex; align-items: center; justify-content: space-between; gap: 10px; }
.hud-k { display: inline-flex; align-items: center; gap: 4px; color: var(--muted); }
.hud-sw { width: 3px; height: 9px; border-radius: 1px; }
.hud-v { color: var(--text-bright); font-variant-numeric: tabular-nums; }

.sub-bar {
  display: flex; align-items: center; justify-content: space-between; gap: 8px;
  font: 10.5px/1.2 var(--font-mono); color: var(--muted);
}

/* 右侧 Watch & Control 抽屉 */
.inspector {
  width: var(--inspector-w); flex: 0 0 var(--inspector-w);
  background: var(--bg-deep); display: flex; flex-direction: column;
  min-width: 230px; max-width: 560px; overflow-y: auto;
}
.inspector.collapsed, .v-sash.collapsed { display: none; }

.sec { border-bottom: 1px solid var(--border); }
.sec-hd {
  display: flex; align-items: center; justify-content: space-between; gap: 6px;
  height: 26px; padding: 0 8px;
  background: var(--surface); border-bottom: 1px solid var(--border-subtle);
  font-size: 10.5px; font-weight: 600; color: var(--text-bright);
  letter-spacing: 0.35px; cursor: pointer; user-select: none;
}
.sec-hd:hover { background: #2b2b2d; }
.sec-title { display: inline-flex; align-items: center; gap: 5px; }
.chev { font-size: 10px; color: var(--muted); width: 10px; text-align: center; transition: transform 0.12s; }
.sec.folded .chev { transform: rotate(-90deg); }
.sec.folded .sec-bd { display: none; }
.sec.folded .sec-hd { border-bottom: none; }
.sec-bd { padding: 7px 8px; }

table.watch { width: 100%; border-collapse: collapse; font: 11px/1.5 var(--font-mono); }
table.watch td { padding: 2.5px 4px; border-bottom: 1px solid var(--border-subtle); }
table.watch tr:last-child td { border-bottom: none; }
table.watch tr:hover td { background: rgba(255, 255, 255, 0.025); }
table.watch .wk { color: var(--text); display: flex; align-items: center; gap: 5px; }
table.watch .wbar { width: 2.5px; height: 11px; border-radius: 1px; background: var(--border-strong); flex: 0 0 auto; }
table.watch .wv { text-align: right; color: var(--text-bright); font-variant-numeric: tabular-nums; white-space: nowrap; }
table.watch .wunit { color: var(--muted); font-size: 10px; margin-left: 2px; }

.gauge-box { margin-top: 6px; }
.gauge-hd { display: flex; justify-content: space-between; font: 10.5px/1.25 var(--font-mono); color: var(--muted); margin-bottom: 3px; }
.progress-wrap { height: 4px; background: #232325; border: 1px solid var(--border-subtle); border-radius: 2px; overflow: hidden; }
.progress-bar { height: 100%; width: 0%; background: var(--ember); transition: width 0.16s; }
.progress-bar.ok { background: var(--ok); }

.param-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 4px; margin-bottom: 6px; }
.param-cell {
  background: var(--panel); border: 1px solid var(--border-subtle); border-radius: 2px;
  padding: 4px 6px; display: flex; flex-direction: column;
}
.param-cell .pl { font: 9.8px/1.2 var(--font-mono); color: var(--muted); }
.param-cell .pv { font: 11.8px/1.35 var(--font-mono); font-weight: 600; color: var(--text-bright); }
.param-cell .pu { font: 9.2px/1.1 var(--font-mono); color: var(--dim); }

/* 控件体系（VS Code Dark Modern 风格） */
button, select, input {
  background: var(--input-bg); color: var(--text-bright);
  border: 1px solid var(--border); border-radius: 3px;
  padding: 1px 7px; font: 11px/1.25 var(--font-ui); height: 23px;
  outline: none; transition: background 0.1s, border-color 0.1s, color 0.1s;
}
select:focus, input:focus { border-color: var(--ember); }
input[type="checkbox"] { height: auto; padding: 0; accent-color: var(--ember); cursor: pointer; }
button { cursor: pointer; background: var(--surface-2); white-space: nowrap; }
button:hover:not(:disabled) { background: #36363a; border-color: #4a4a4f; }
button:disabled { opacity: 0.38; cursor: not-allowed; }

.btn-ember { background: var(--ember); border-color: var(--ember); color: #fff; font-weight: 600; }
.btn-ember:hover:not(:disabled) { background: var(--ember-hi); border-color: var(--ember-hi); }
.btn-ok { background: #264f47; border-color: #356e63; color: #e6fff9; }
.btn-ok:hover:not(:disabled) { background: #2e6056; border-color: #418577; }
.btn-danger { background: rgba(244, 135, 113, 0.14); border-color: rgba(244, 135, 113, 0.4); color: var(--err); }
.btn-danger:hover:not(:disabled) { background: rgba(244, 135, 113, 0.24); border-color: var(--err); }
.btn-ghost { background: transparent; border-color: transparent; color: var(--muted); height: 21px; padding: 0 5px; }
.btn-ghost:hover:not(:disabled) { background: var(--hover); color: var(--text-bright); border-color: var(--border); }
.btn-mini { height: 20px; padding: 0 6px; font-size: 10.5px; }
.btn-toggle.active { background: var(--ember-soft); border-color: rgba(224, 122, 47, 0.5); color: var(--ember-hi); }
.btn-pulse { box-shadow: 0 0 0 1px rgba(78, 201, 176, 0.55); }
.btn-dirty { box-shadow: 0 0 0 1px rgba(224, 122, 47, 0.72); }

.pill-check {
  display: inline-flex; align-items: center; gap: 4px;
  padding: 1px 6px; height: 21px; border-radius: 2px; cursor: pointer;
  background: var(--panel); border: 1px solid var(--border-subtle);
  font-size: 10.5px; color: var(--muted); user-select: none;
}
.pill-check:hover { border-color: var(--border); color: var(--text); }
.pill-check input:checked + span { color: var(--text-bright); }

.runs-list { max-height: 175px; overflow-y: auto; display: flex; flex-direction: column; gap: 3px; }
.run-item {
  padding: 4px 6px; border-radius: 2px;
  background: var(--panel); border: 1px solid var(--border-subtle);
  display: flex; flex-direction: column; gap: 2px;
}
.run-item:hover { border-color: var(--border); }
.run-item.is-off { opacity: 0.52; }
.run-head { display: flex; align-items: center; justify-content: space-between; gap: 5px; }
.run-name {
  display: inline-flex; align-items: center; gap: 5px;
  font: 11px/1.25 var(--font-mono); font-weight: 600; color: var(--text-bright);
  min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap;
}
.run-meta { font: 10.2px/1.3 var(--font-mono); color: var(--muted); }
.run-actions { display: flex; align-items: center; justify-content: space-between; gap: 5px; }

.cov-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 4px; }
.cov-item {
  background: var(--bg-deep); border: 1px solid var(--border-subtle); border-radius: 2px;
  padding: 4px 6px; display: flex; flex-direction: column; gap: 3px;
}
.cov-item-top { display: flex; justify-content: space-between; align-items: center; gap: 5px; font-size: 10.5px; }
.cov-bar { height: 2.5px; background: #262628; overflow: hidden; }
.cov-bar > i { display: block; height: 100%; background: var(--warn); }
.cov-bar.ok > i { background: var(--ok); }
.advice { margin: 2px 0 0 0; padding-left: 14px; font-size: 10.5px; color: var(--muted); }
.advice li { margin-bottom: 1px; }

pre.code {
  background: var(--bg-well); border: 1px solid var(--border-subtle); border-radius: 2px;
  padding: 6px 8px; margin: 5px 0 0 0; overflow-x: auto;
  font: 10.5px/1.45 var(--font-mono); color: var(--text);
}
.tok-pp { color: #c586c0; }
.tok-id { color: #9cdcfe; }
.tok-num { color: #b5cea8; }
.tok-cmt { color: #6a9955; }

table.metrics { width: 100%; border-collapse: collapse; font: 10.8px/1.45 var(--font-mono); }
table.metrics th, table.metrics td {
  border-bottom: 1px solid var(--border-subtle); padding: 4px 6px;
  text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap;
}
table.metrics th {
  color: var(--muted); font-family: var(--font-ui); font-weight: 500; font-size: 10.5px;
  background: var(--surface); border-bottom-color: var(--border);
}
table.metrics th:first-child, table.metrics td:first-child { text-align: left; font-family: var(--font-ui); }
table.metrics tbody tr:hover td { background: rgba(255, 255, 255, 0.025); }

.toast {
  font: 10.5px/1.35 var(--font-mono); margin-top: 5px; padding: 3px 6px;
  border-radius: 2px; border: 1px solid transparent; word-break: break-word;
}
.toast:empty { display: none; }
.toast.ok { color: var(--ok); background: var(--ok-soft); border-color: rgba(78, 201, 176, 0.25); }
.toast.warn { color: var(--warn); background: var(--warn-soft); border-color: rgba(215, 186, 125, 0.28); }
.toast.err { color: var(--err); background: var(--err-soft); border-color: rgba(244, 135, 113, 0.3); }
.toast.info { color: var(--ember-hi); background: var(--ember-soft); border-color: rgba(224, 122, 47, 0.3); }

.event-item {
  padding: 3px 4px; border-bottom: 1px solid var(--border-subtle);
  font: 10.2px/1.35 var(--font-mono); color: var(--text);
}
.event-item:last-child { border-bottom: none; }

footer.statusbar {
  height: 22px; padding: 0 9px; flex: 0 0 auto;
  background: var(--surface); border-top: 1px solid var(--border);
  color: var(--muted); display: flex; align-items: center; justify-content: space-between; gap: 10px;
  font: 10.5px/1 var(--font-mono);
}
.sb-left, .sb-right { display: inline-flex; align-items: center; gap: 7px; min-width: 0; }
.accent-pill {
  color: #fff; background: var(--ember); padding: 1px 5px; border-radius: 2px;
  font-weight: 700; font-size: 9.5px; letter-spacing: 0.4px;
}
.sb-text { white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.sb-chip {
  color: var(--ember-hi); background: var(--ember-soft); border: 1px solid rgba(224, 122, 47, 0.42);
  border-radius: 2px; padding: 1px 5px; cursor: pointer; font-size: 10px; white-space: nowrap;
}
.sb-chip:hover { background: rgba(224, 122, 47, 0.24); }

.modal-bg {
  position: fixed; inset: 0; background: rgba(0, 0, 0, 0.65);
  display: none; align-items: center; justify-content: center; z-index: 99;
}
.modal {
  background: var(--surface); border: 1px solid var(--border-strong); border-radius: 4px;
  width: min(520px, 94vw); overflow: hidden; box-shadow: 0 10px 32px rgba(0, 0, 0, 0.55);
}
.modal-hd {
  display: flex; align-items: center; justify-content: space-between;
  padding: 8px 12px; background: #2c2c2f; border-bottom: 1px solid var(--border);
}
.modal-bd { padding: 10px 12px; }
.modal-ft {
  display: flex; justify-content: flex-end; gap: 6px;
  padding: 8px 12px; background: var(--panel); border-top: 1px solid var(--border);
}
table.plan-tbl { width: 100%; border-collapse: collapse; font: 10.8px/1.4 var(--font-mono); margin-bottom: 6px; }
table.plan-tbl th, table.plan-tbl td { padding: 4px 6px; border-bottom: 1px solid var(--border-subtle); text-align: left; }
table.plan-tbl th { color: var(--muted); font-family: var(--font-ui); font-weight: 500; background: var(--panel); }
"""


def svg_esc(text: Any) -> str:
    return html_lib.escape(str(text), quote=True)


def svg_frame_open(w: int, h: int, title: str, right_meta: str = "") -> list[str]:
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect x="0.5" y="0.5" width="{w - 1}" height="{h - 1}" rx="3" fill="{PALETTE["bg_deep"]}" stroke="{PALETTE["border"]}"/>',
        f'<rect x="1" y="1" width="{w - 2}" height="27" rx="2" fill="{PALETTE["bg_surface"]}"/>',
        f'<line x1="1" y1="28" x2="{w - 1}" y2="28" stroke="{PALETTE["border"]}"/>',
        f'<rect x="11" y="8" width="3.5" height="12" rx="1" fill="{PALETTE["ember"]}"/>',
        f'<text x="20" y="18" fill="{PALETTE["text_bright"]}" font-size="11" font-weight="600" '
        f'font-family="Segoe UI,PingFang SC,sans-serif">{svg_esc(title)}</text>',
    ]
    if right_meta:
        parts.append(
            f'<text x="{w - 12}" y="18" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" '
            f'font-family="Consolas,monospace">{svg_esc(right_meta)}</text>'
        )
    return parts


def svg_polyline(
    xs: list[float],
    ys: list[float],
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    w: int,
    h: int,
    pad: tuple[int, int, int, int],
) -> str:
    pl, pr, pt, pb = pad
    pw, ph = w - pl - pr, h - pt - pb
    pts = []
    for x, y in zip(xs, ys):
        px = pl + ((x - x0) / max(1e-9, x1 - x0)) * pw
        py = pt + (1.0 - (y - y0) / max(1e-9, y1 - y0)) * ph
        pts.append(f"{px:.1f},{py:.1f}")
    return " ".join(pts)


def svg_grid(
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    ox: int,
    oy: int,
    pw: int,
    ph: int,
    x_unit: str,
    y_unit: str,
    y_ticks: int = 4,
    x_ticks: int = 5,
    y_fmt: str | None = None,
) -> list[str]:
    elems: list[str] = [
        f'<rect x="{ox}" y="{oy}" width="{pw}" height="{ph}" fill="{PALETTE["bg_well"]}" stroke="{PALETTE["border_subtle"]}"/>'
    ]
    y_span = abs(y1 - y0)
    for i in range(y_ticks + 1):
        gy = oy + ph * (i / y_ticks)
        val = y1 - (y1 - y0) * (i / y_ticks)
        col = PALETTE["grid_major"] if i in (0, y_ticks) else PALETTE["grid"]
        elems.append(f'<line x1="{ox}" y1="{gy:.1f}" x2="{ox + pw}" y2="{gy:.1f}" stroke="{col}" stroke-width="1"/>')
        if y_fmt is not None:
            txt = format(val, y_fmt) + y_unit
        else:
            fmt = f"{val:.4f}" if y_span < 0.05 else (f"{val:.2f}" if y_span < 3 else (f"{val:.1f}" if y_span < 25 else f"{val:.0f}"))
            txt = fmt + y_unit
        elems.append(
            f'<text x="{ox - 6}" y="{gy + 3.5:.1f}" text-anchor="end" fill="{PALETTE["muted"]}" '
            f'font-size="10" font-family="Consolas,monospace">{svg_esc(txt)}</text>'
        )
    x_span = abs(x1 - x0)
    for i in range(x_ticks + 1):
        gx = ox + pw * (i / x_ticks)
        val = x0 + (x1 - x0) * (i / x_ticks)
        col = PALETTE["grid_major"] if i in (0, x_ticks) else PALETTE["grid"]
        elems.append(f'<line x1="{gx:.1f}" y1="{oy}" x2="{gx:.1f}" y2="{oy + ph}" stroke="{col}" stroke-width="1"/>')
        fmt = f"{val:.1f}" if x_span < 30 else f"{val:.0f}"
        elems.append(
            f'<text x="{gx:.1f}" y="{oy + ph + 13}" text-anchor="middle" fill="{PALETTE["muted"]}" '
            f'font-size="10" font-family="Consolas,monospace">{svg_esc(fmt + x_unit)}</text>'
        )
    if y0 < 0.0 < y1:
        z_y = oy + (1.0 - (0.0 - y0) / max(1e-9, y1 - y0)) * ph
        elems.append(
            f'<line x1="{ox}" y1="{z_y:.1f}" x2="{ox + pw}" y2="{z_y:.1f}" '
            f'stroke="{PALETTE["zero_line"]}" stroke-width="1" stroke-dasharray="3,3"/>'
        )
    return elems


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


def compute_ui_version(*paths: Path) -> str:
    """计算脚本与共享主题文件的内容指纹，用于自动检测旧版后台服务。"""
    h = hashlib.sha256()
    for p in paths:
        try:
            h.update(p.read_bytes())
        except OSError:
            pass
    return h.hexdigest()[:12]


def _port_open(host: str, port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.25)
        return s.connect_ex((host, port)) == 0


def check_or_replace_running_server(host: str, port: int, version: str) -> str:
    """检测端口占用情况：返回 'free' / 'same' / 'stale_legacy'。

    若已有同版本服务在跑则返回 'same'；若为支持热退出的旧版则自动请求退出并等待端口释放后返回 'free'；
    若为不含 /api/version 的历史遗留进程则返回 'stale_legacy' 提示用户关闭旧终端。
    """
    if not _port_open(host, port):
        return "free"
    opener = build_opener(ProxyHandler({}))
    base = f"http://{host}:{port}"
    try:
        with opener.open(Request(base + "/api/version", method="GET"), timeout=0.8) as resp:
            info = json.loads(resp.read().decode("utf-8"))
        if info.get("version") == version:
            return "same"
    except Exception:
        return "stale_legacy"

    try:
        opener.open(Request(base + "/api/shutdown", data=b"{}", method="POST"), timeout=1.0)
    except Exception:
        pass
    for _ in range(20):
        time.sleep(0.1)
        if not _port_open(host, port):
            return "free"
    return "stale_legacy"
