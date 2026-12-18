#!/usr/bin/env python3
"""IMU 宽温区温漂标定工作台（VS Code Dark Modern + EmberProbe 统一仪器面板风格）。

与 tools/chassis_power_id_studio.py 共用 emberprobe_ui_theme.py 视觉令牌、布局引擎与示波器交互规范：
1. 6 节链路遥测条（IMU 陀螺 -> 温度/加热 -> CCMRAM -> DAPLink -> 对齐/温跨 -> 门控结论）；
2. 经 EmberProbe 无线下发扫温目标（52°C 升温 / 0°C 自然降温 / -1 恢复默认）、触发录制（START/STOP/EXIT）、
   切片拉取 CCMRAM 录包并挂载实时曲线；
3. 可自由开关/跨列/独显/拖拽排序/拖拽调高的 4 个仪器窗口：
   - 扫温与三轴陀螺时序示波（滚轮缩放 X/Y、拖拽平移、点击冻结悬浮读数卡、Fit Y、双击独显通道）
   - 温漂散点与升/降温回滞图（X/Y/Z 切换）
   - 三轴 kT 95% CI 门控森林图与评估指标表
   - 热梯度 dT/dt 与线性残差相关性诊断图
4. 同步更新 DASHBOARD.md + 矢量 SVG，并支持 `--export-html` 输出单文件离线交互报告。
"""

from __future__ import annotations

import argparse
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import sys
import threading
import traceback
from typing import Any
from urllib.parse import urlparse
import webbrowser

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import emberprobe_bridge as ep  # noqa: E402
from emberprobe_ui_theme import (  # noqa: E402
    EMBERPROBE_BASE_CSS,
    ReusableThreadingHTTPServer,
    check_or_replace_running_server,
    compute_ui_version,
)
import imu_thermal_id as tid  # noqa: E402

UI_VERSION = compute_ui_version(Path(__file__).resolve(), TOOLS_DIR / "emberprobe_ui_theme.py")

THERMAL_WATCH_VARS = [
    "imu_thermal_id_live.temp_c",
    "imu_thermal_id_live.gyr_mean_z",
    "imu_thermal_id_live.gyr_std_max",
    "imu_thermal_id_live.heater_out",
    "imu_thermal_id_live.progress_pct",
]


def read_thermal_live_status() -> dict[str, Any]:
    res = ep._run_node(ep.READ_JS, ["--variables", "imu_thermal_id_live,imu_thermal_id_ctrl"])
    values = res.get("values", {})
    return {
        "firmwareConsistency": res.get("firmwareConsistency", "unknown"),
        "warnings": res.get("warnings", []),
        "live": ep._extract_struct_fields(values.get("imu_thermal_id_live", {})),
        "ctrl": ep._extract_struct_fields(values.get("imu_thermal_id_ctrl", {})),
    }


def add_thermal_watches_to_emberprobe(start_sampling: bool = True, interval_ms: int = 250) -> dict[str, Any]:
    add_res = ep._run_node(ep.READ_JS, ["--add-to", "both", "--variables", ",".join(THERMAL_WATCH_VARS)])
    samp_res = ep._run_node(ep.SAMPLING_JS, ["--start", "--interval", str(interval_ms)]) if start_sampling else None
    return {"added": add_res, "sampling": samp_res}


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>EmberProbe · IMU Thermal ID</title>
<style>
__EMBERPROBE_BASE_CSS__
</style>
</head>
<body>
<!-- 1. 顶部紧凑工具栏 -->
<header class="toolbar">
  <div class="brand">
    <span class="brand-emblem" aria-hidden="true">
      <svg width="12" height="12" viewBox="0 0 16 16" fill="none">
        <path d="M1.5 9.5H4.2L5.8 4.2L8.2 12L10.3 6.8L11.8 9.5H14.5" stroke="#e07a2f" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/>
      </svg>
    </span>
    <span>EmberProbe · Thermal ID</span>
    <span id="modeBadge" class="tag b-ember"><span class="led led-ember"></span>LIVE</span>
    <span id="elfBadge" class="tag" style="cursor:pointer" title="点击刷新板端状态" onclick="pollLive()"><span class="led led-idle"></span>未连接</span>
  </div>

  <div class="toolbar-actions" id="topActions">
    <input id="inpTargetC" type="number" step="1" min="-1" max="55" value="52" style="width:54px" title="目标温度 °C（0=自然降温，<0=恢复默认，15..55=恒温）">
    <button class="btn-ember" onclick="setTargetTemp(Number(document.getElementById('inpTargetC').value))" title="下发扫温目标温度">设温</button>
    <button onclick="setTargetTemp(0)" title="关加热 PWM 进入自然降温">自然降温</button>
    <button onclick="setTargetTemp(-1)" title="恢复默认恒温目标 TEMP_TARGET_C">恢复默认</button>
    <span class="sep"></span>
    <button id="btnCmdStart" onclick="sendCmd(1)" title="清空旧缓冲并重新开始扫温录制">重录</button>
    <button id="btnCmdStop" onclick="sendCmd(2)" title="提前冻结当前录制到 DONE">冻结</button>
    <button onclick="sendCmd(3)" title="冻结录制、恢复默认恒温并退出标定任务">退出</button>
    <span class="sep"></span>
    <input id="inpTag" value="sweep" style="width:68px" title="拉取录包文件名前缀">
    <button class="btn-ok" id="btnPull" onclick="pullLog()" title="无线切片拉取 imu_thermal_id_log">拉取</button>
    <span class="sep"></span>
    <button class="btn-ghost" onclick="addEmberWatches()" title="挂载温漂实时变量到 EmberProbe 曲线">挂载曲线</button>
    <button class="btn-ghost" onclick="exportHtmlReport()" title="保存离线报告并刷新 DASHBOARD.md">保存报告</button>
  </div>
</header>

<!-- 2. 单行 6 节链路遥测条 -->
<div class="pipeline" id="pipelineBar">
  <div class="stage" id="st1" title="陀螺静止判据（gyr_std_max ≤ 0.0175 rad/s）与加速度冲击"><span class="led led-idle"></span><span class="stage-k">静止判据</span><span class="stage-v">--</span></div>
  <div class="stage" id="st2" title="片上温度、目标温度与加热器输出"><span class="led led-idle"></span><span class="stage-k">温度/加热</span><span class="stage-v">--</span></div>
  <div class="stage" id="st3" title="CCMRAM 录包状态与容量进度（上限 1400 窗）"><span class="led led-idle"></span><span class="stage-k">CCMRAM</span><span class="stage-v">--</span></div>
  <div class="stage" id="st4" title="EmberProbe DAPLink 会话与 ELF 一致性"><span class="led led-idle"></span><span class="stage-k">DAPLink</span><span class="stage-v">EmberProbe</span></div>
  <div class="stage clickable" id="st5" onclick="soloOrFocus('scatter')" title="点击聚焦温漂散点与回滞窗口"><span class="led led-idle"></span><span class="stage-k">温跨/对齐</span><span class="stage-v">--</span></div>
  <div class="stage clickable" id="st6" onclick="soloOrFocus('ci')" title="点击聚焦三轴 95% CI 门控窗口"><span class="led led-idle"></span><span class="stage-k">门控结论</span><span class="stage-v">--</span></div>
</div>

<!-- 3. 主工作台 -->
<div class="workbench">
  <main class="chart-stage">
    <div class="scope-bar">
      <div class="row" style="gap:5px;flex-wrap:nowrap">
        <div class="seg-group" title="快捷布局预设（快捷键 1-4）">
          <button class="seg-btn active" data-preset="all" onclick="applyPreset('all')">总览</button>
          <button class="seg-btn" data-preset="wave" onclick="applyPreset('wave')">时序</button>
          <button class="seg-btn" data-preset="scatter" onclick="applyPreset('scatter')">回滞</button>
          <button class="seg-btn" data-preset="ci" onclick="applyPreset('ci')">门控</button>
        </div>

        <div class="seg-group" title="自由勾选窗口组合（支持拖拽标题栏排序、拖拽底边调高）">
          <button class="win-chip on" data-win="wave" onclick="toggleWindow('wave')"><span class="wdot"></span>时序</button>
          <button class="win-chip on" data-win="temp" onclick="toggleTempSub()"><span class="wdot"></span>温度</button>
          <button class="win-chip on" data-win="scatter" onclick="toggleWindow('scatter')"><span class="wdot"></span>回滞</button>
          <button class="win-chip on" data-win="ci" onclick="toggleWindow('ci')"><span class="wdot"></span>三轴CI</button>
          <button class="win-chip on" data-win="grad" onclick="toggleWindow('grad')"><span class="wdot"></span>热梯度</button>
        </div>

        <div class="seg-group" title="网格列数：自动 / 单列 / 双列">
          <button class="seg-btn active" data-cols="auto" onclick="setGridCols('auto')">自动</button>
          <button class="seg-btn" data-cols="1" onclick="setGridCols('1')">1列</button>
          <button class="seg-btn" data-cols="2" onclick="setGridCols('2')">2列</button>
        </div>
      </div>

      <div class="scope-right">
        <span id="zoomBadge" class="tag">全时域</span>
        <button id="btnFitY" class="btn-mini btn-toggle active" onclick="toggleFitY()" title="自动纵轴量程 (F)">Fit Y</button>
        <button id="btnFreeze" class="btn-mini btn-toggle" onclick="toggleFreeze()" title="点击波形或按 Space 冻结游标">冻结</button>
        <button class="btn-mini" onclick="resetZoom()" title="重置缩放与游标 (R / 双击画布)">重置</button>
        <span class="sep"></span>
        <button class="btn-ghost btn-mini" onclick="resetLayout()" title="恢复默认窗口排列与高度">复位布局</button>
        <button id="btnToggleInspector" class="btn-mini btn-toggle active" onclick="toggleInspector()" title="展开/收起右侧监视面板 (B)">侧栏</button>
      </div>
    </div>

    <div class="chart-body">
      <div class="progress-wrap hidden" id="pullProgWrap" style="margin:0"><div class="progress-bar" id="pullProgBar"></div></div>

      <div class="charts-grid cols-auto" id="chartsGrid">
        <!-- 窗口 1：扫温与三轴陀螺时序示波 -->
        <section class="plot-panel span-2" id="panelWave" data-win="wave">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>扫温与陀螺时序</span>
            <div class="plot-actions">
              <span id="cursorTimeBadge" class="tag">t=--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('wave')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('wave')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('wave')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="channel-strip" title="单击开关通道，双击独显单通道">
              <div class="ch-pill" data-ch="gx" onclick="toggleChannel('gx')" ondblclick="soloChannel('gx')">
                <span class="ch-bar" style="background:var(--ch-k1)"></span><span class="ch-name">gyr_x</span><span class="ch-val" id="cvValX">--</span>
              </div>
              <div class="ch-pill" data-ch="gy" onclick="toggleChannel('gy')" ondblclick="soloChannel('gy')">
                <span class="ch-bar" style="background:var(--ch-mech)"></span><span class="ch-name">gyr_y</span><span class="ch-val" id="cvValY">--</span>
              </div>
              <div class="ch-pill" data-ch="gz" onclick="toggleChannel('gz')" ondblclick="soloChannel('gz')">
                <span class="ch-bar" style="background:var(--ch-cap)"></span><span class="ch-name">gyr_z</span><span class="ch-val" id="cvValZ">--</span>
              </div>
              <div class="ch-right">
                <span>T <b id="cvValT" style="color:var(--ember-hi)">--</b></span>
                <span>PWM <b id="cvValPwm" style="color:var(--text-bright)">--</b></span>
                <span style="color:var(--info)">■ 降温段</span>
              </div>
            </div>

            <div class="canvas-well" id="wellGyr">
              <canvas id="cvGyr" class="scope-interactive"></canvas>
              <div class="scope-hud" id="scopeHud"></div>
            </div>

            <div id="tempBlock">
              <div class="inner-sash" id="tempSash" title="上下拖拽调整陀螺与温度高度比例"></div>
              <div class="sub-bar" style="margin:2px 0 3px">
                <span>温度 <span style="color:var(--ember-hi)">T(°C)</span> 与加热 <span style="color:var(--ch-k2)">PWM(%)</span></span>
                <span id="tempSummary">温跨 --</span>
              </div>
              <div class="canvas-well">
                <canvas id="cvTemp" class="scope-interactive"></canvas>
              </div>
            </div>
          </div>
          <div class="h-resize" data-resize="wave" title="上下拖拽调整时序高度"></div>
        </section>

        <!-- 窗口 2：温漂散点与升/降温回滞 -->
        <section class="plot-panel" id="panelScatter" data-win="scatter">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>温漂散点 · 回滞</span>
            <div class="plot-actions">
              <div class="seg-group">
                <button class="seg-btn" data-ax="X" onclick="setScatterAxis('X')">X</button>
                <button class="seg-btn" data-ax="Y" onclick="setScatterAxis('Y')">Y</button>
                <button class="seg-btn active-ember" data-ax="Z" onclick="setScatterAxis('Z')">Z</button>
              </div>
              <span id="scatterBadge" class="tag">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('scatter')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('scatter')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('scatter')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="canvas-well"><canvas id="cvScatter"></canvas></div>
            <div class="sub-bar">
              <span><span style="color:var(--ok)">●</span> 升温 &nbsp;<span style="color:var(--info)">●</span> 降温 &nbsp;<span style="color:var(--ember-hi)">━</span> 线性拟合</span>
              <span id="hystDetail">--</span>
            </div>
          </div>
          <div class="h-resize" data-resize="scatter" title="上下拖拽调整散点窗口高度"></div>
        </section>

        <!-- 窗口 3：热梯度 dT/dt 残差诊断 -->
        <section class="plot-panel" id="panelGrad" data-win="grad">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>热梯度 · dT/dt 残差</span>
            <div class="plot-actions">
              <span id="gradBadge" class="tag">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('grad')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('grad')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('grad')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="canvas-well"><canvas id="cvGrad"></canvas></div>
            <div class="sub-bar">
              <span>检验双芯片热滞后（残差 vs dT/dt）</span>
              <span id="gradDetail">--</span>
            </div>
          </div>
          <div class="h-resize" data-resize="grad" title="上下拖拽调整热梯度窗口高度"></div>
        </section>

        <!-- 窗口 4：三轴 kT 95% CI 门控与评估表 -->
        <section class="plot-panel span-2" id="panelCi" data-win="ci">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>三轴 kT · 95% CI 门控</span>
            <div class="plot-actions">
              <span id="ciSummaryBadge" class="tag">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('ci')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('ci')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('ci')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd" style="display:grid;grid-template-columns:minmax(220px,290px) minmax(0,1fr);gap:8px;align-items:start">
            <div class="canvas-well"><canvas id="cvCi"></canvas></div>
            <div style="overflow-x:auto">
              <table class="metrics" id="metricsTable">
                <thead>
                  <tr>
                    <th>轴</th>
                    <th>b0 @ T_ref</th>
                    <th>kT (rad/s/°C)</th>
                    <th title="经 N_eff 自相关修正后的斜率 95% 置信区间，须不含 0">95% CI</th>
                    <th>N_eff</th>
                    <th>RMSE raw→lin</th>
                    <th title="加入 dT/dt 后的热梯度系数">kdT</th>
                    <th>判定</th>
                  </tr>
                </thead>
                <tbody>
                  <tr><td colspan="8" style="text-align:center;color:var(--dim);padding:12px">待拟合</td></tr>
                </tbody>
              </table>
            </div>
          </div>
          <div class="h-resize" data-resize="ci" title="上下拖拽调整门控窗口高度"></div>
        </section>
      </div>
    </div>
  </main>

  <div class="v-sash" id="inspectorSash" title="左右拖拽调整侧栏宽度（双击恢复默认）"></div>

  <!-- 右侧 Watch & Control 抽屉 -->
  <aside class="inspector" id="inspectorPane">
    <section class="sec" id="liveCard" data-sec="live">
      <div class="sec-hd" onclick="toggleSec('live')">
        <span class="sec-title"><span class="chev">▾</span><span class="led led-idle" id="pollLed"></span>LIVE WATCH</span>
        <span class="row" onclick="event.stopPropagation()">
          <label class="row" style="gap:3px;font-size:10.5px;font-weight:400;color:var(--muted);cursor:pointer">
            <input type="checkbox" id="chkPoll" onchange="togglePoll()">轮询
          </label>
          <select id="selPollMs" style="height:19px;padding:0 3px;font-size:10px" onchange="if(document.getElementById('chkPoll').checked) togglePoll()">
            <option value="500">0.5s</option>
            <option value="1200" selected>1.2s</option>
            <option value="2500">2.5s</option>
          </select>
          <button class="btn-ghost btn-mini" onclick="pollLive()">刷新</button>
        </span>
      </div>
      <div class="sec-bd">
        <table class="watch">
          <tbody>
            <tr><td class="wk"><span class="wbar" style="background:var(--ember)"></span>temp_c</td><td class="wv" id="kpiTemp">--<span class="wunit">°C</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--ch-cap)"></span>gyr_mean_z</td><td class="wv" id="kpiGz">--<span class="wunit">rad/s</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--warn)"></span>gyr_std_max</td><td class="wv" id="kpiStd">--<span class="wunit">rad/s</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--ch-k2)"></span>heater_out</td><td class="wv" id="kpiHeater">--</td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--info)"></span>target_temp_c</td><td class="wv" id="kpiTarget">--<span class="wunit">°C</span></td></tr>
            <tr><td class="wk"><span class="wbar"></span>state</td><td class="wv" id="kpiState">--</td></tr>
          </tbody>
        </table>
        <div class="gauge-box">
          <div class="gauge-hd"><span id="gaugeLabel">CCMRAM</span><span id="gaugePct">0% (0/1400)</span></div>
          <div class="progress-wrap"><div class="progress-bar" id="recProgress"></div></div>
        </div>
        <div class="run-meta" id="liveSub" style="margin-top:5px">等待板端遥测</div>
        <div class="toast" id="liveToast"></div>
      </div>
    </section>

    <section class="sec" data-sec="runs">
      <div class="sec-hd" onclick="toggleSec('runs')">
        <span class="sec-title"><span class="chev">▾</span>CAPTURES <span id="runsCountBadge" class="tag" style="padding:0 4px">0</span></span>
        <button class="btn-ghost btn-mini" id="btnScanRuns" onclick="event.stopPropagation(); refreshRuns()">扫描</button>
      </div>
      <div class="sec-bd" style="padding:5px 7px">
        <div class="runs-list" id="runsList"></div>
      </div>
    </section>

    <section class="sec" data-sec="fit">
      <div class="sec-hd" onclick="toggleSec('fit')">
        <span class="sec-title"><span class="chev">▾</span>MODEL FIT</span>
        <button id="btnRunFit" class="btn-ember btn-mini" onclick="event.stopPropagation(); runFit()">拟合</button>
      </div>
      <div class="sec-bd">
        <div class="param-grid">
          <div class="param-cell"><span class="pl">kT_X</span><span class="pv" id="outKx">--</span><span class="pu">rad/s/°C</span></div>
          <div class="param-cell"><span class="pl">kT_Y</span><span class="pv" id="outKy">--</span><span class="pu">rad/s/°C</span></div>
          <div class="param-cell"><span class="pl">kT_Z</span><span class="pv" id="outKz">--</span><span class="pu">rad/s/°C</span></div>
        </div>

        <div id="fitControls">
          <div class="row" style="margin-bottom:5px">
            <select id="optAlign" style="flex:1" onchange="markOptionsDirty()" title="0.78 Hz 温度与 1 kHz 陀螺对齐方式">
              <option value="shift" selected>对齐: shift (-0.76s ZOH)</option>
              <option value="edge">对齐: edge (1.28s 跳变沿)</option>
            </select>
            <input id="optRefTemp" type="number" step="0.5" placeholder="T_ref °C" style="width:78px" oninput="markOptionsDirty()" title="参考温度（留空取文件头 TEMP_TARGET_C）">
          </div>
        </div>

        <div class="row">
          <button style="flex:1" onclick="copyMacros()">复制 C 宏</button>
        </div>
        <pre class="code" id="macroBox"><span class="tok-cmt">// E2 离线拟合宏（须冷机运动 E4 复测）</span></pre>
        <div class="toast" id="fitToast"></div>
      </div>
    </section>

    <section class="sec" id="activityCard" data-sec="log" style="border-bottom:none">
      <div class="sec-hd" onclick="toggleSec('log')">
        <span class="sec-title"><span class="chev">▾</span>SYNC LOG</span>
        <span id="revBadge" class="tag" style="padding:0 4px">rev 0</span>
      </div>
      <div class="sec-bd" style="padding:4px 7px">
        <div id="activityLog" class="runs-list" style="max-height:140px"></div>
      </div>
    </section>
  </aside>
</div>

<footer class="statusbar">
  <span class="sb-left">
    <span class="accent-pill">EMBERPROBE</span>
    <span id="sbLeft" class="sb-text">就绪</span>
  </span>
  <span class="sb-right">
    <span style="color:var(--dim)">1-4 预设 · B 侧栏 · 滚轮缩放 · 点击冻结</span>
    <span id="sbRight" class="sb-text">rev 0 · 0 包</span>
  </span>
</footer>

<div class="modal-bg" id="confirmModal" onclick="if(event.target===this) closeConfirm()">
  <div class="modal" role="dialog" aria-modal="true">
    <div class="modal-hd">
      <span style="font-size:12px;font-weight:600;color:var(--text-bright)">RAM 写入确认</span>
      <button class="btn-ghost btn-mini" onclick="closeConfirm()">✕</button>
    </div>
    <div class="modal-bd">
      <div id="confirmTableWrap"></div>
      <details>
        <summary style="cursor:pointer;font-size:10.5px;color:var(--muted)">原始计划 JSON</summary>
        <pre class="code" id="confirmBody" style="max-height:170px;overflow:auto"></pre>
      </details>
    </div>
    <div class="modal-ft">
      <button onclick="closeConfirm()">取消</button>
      <button class="btn-ember" onclick="submitConfirm(false)">仅本次允许</button>
      <button class="btn-ok" onclick="submitConfirm(true)">允许并记住 24h</button>
    </div>
  </div>
</div>

<script>
const EMBEDDED_REPORT = __EMBEDDED_JSON__;
const IS_STATIC = EMBEDDED_REPORT !== null;
const LAYOUT_KEY = "emberprobe_thermal_id_layout_v1";

const CH_COLORS = {
  gx: "#d7ba7d",
  gy: "#569cd6",
  gz: "#4ec9b0",
  temp: "#e07a2f",
  pwm: "#c586c0",
  cool: "#569cd6",
  heat: "#4ec9b0",
  err: "#f48771"
};
const RUN_COLORS = ["#4ec9b0", "#e07a2f", "#569cd6", "#d7ba7d", "#c586c0", "#9cdcfe", "#f48771"];

const DEFAULT_LAYOUT = () => ({
  preset: "all",
  gridCols: "auto",
  visible: { wave: true, scatter: true, grad: true, ci: true },
  showTemp: true,
  spans: { wave: true, scatter: false, grad: false, ci: true },
  order: ["wave", "scatter", "grad", "ci"],
  heights: { wave: 210, temp: 96, scatter: 195, grad: 195, ci: 185 },
  solo: null,
  inspectorOpen: true,
  inspectorWidth: 316,
  folded: { live: false, runs: false, fit: false, log: false }
});

function loadLayout() {
  const base = DEFAULT_LAYOUT();
  try {
    const raw = localStorage.getItem(LAYOUT_KEY);
    if (!raw) return base;
    const saved = JSON.parse(raw);
    return {
      ...base, ...saved,
      visible: { ...base.visible, ...(saved.visible || {}) },
      spans: { ...base.spans, ...(saved.spans || {}) },
      heights: { ...base.heights, ...(saved.heights || {}) },
      folded: { ...base.folded, ...(saved.folded || {}) },
      order: Array.isArray(saved.order) && saved.order.length === 4 ? saved.order : base.order
    };
  } catch (_) { return base; }
}

const state = {
  live: null,
  runs: [],
  enabled: {},
  fit: null,
  events: [],
  rev: -1,
  pollTimer: null,
  syncTimer: null,
  pendingWrite: null,
  scatterAxis: "Z",
  channels: { gx: true, gy: true, gz: true },
  optionsDirty: false,
  layout: loadLayout(),
  scope: {
    tMin: 0, tMax: 1,
    yFullMin: -0.01, yFullMax: 0.01,
    viewMin: null, viewMax: null,
    yViewMin: null, yViewMax: null,
    fitY: true, frozen: false, hoverIdx: -1,
    dragging: false, dragMode: "xy", dragMoved: false, dragEl: null,
    dragStartX: 0, dragStartY: 0,
    dragStartMin: 0, dragStartMax: 0,
    dragStartYMin: 0, dragStartYMax: 0,
    pad: { l: 64, r: 12, t: 16, b: 20 },
    width: 600, height: 210
  }
};

function saveLayout() {
  try { localStorage.setItem(LAYOUT_KEY, JSON.stringify(state.layout)); } catch (_) {}
}
function escapeHtml(s) {
  return String(s ?? "").replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;").replace(/'/g, "&#39;");
}
function setToast(id, msg, level = "ok") {
  const el = document.getElementById(id);
  if (!el) return;
  el.textContent = msg || "";
  el.className = "toast" + (msg ? " " + level : "");
}
function setStatusBar(msg) {
  const el = document.getElementById("sbLeft");
  if (el && msg) el.textContent = msg;
}

function applyLayoutToDOM(redraw = true) {
  const L = state.layout;
  const grid = document.getElementById("chartsGrid");
  grid.classList.remove("cols-auto", "cols-1", "cols-2");
  grid.classList.add("cols-" + (L.solo ? "1" : L.gridCols));
  document.querySelectorAll("[data-cols]").forEach(b => b.classList.toggle("active", b.dataset.cols === L.gridCols));
  document.querySelectorAll("[data-preset]").forEach(b => b.classList.toggle("active", !L.solo && b.dataset.preset === L.preset));

  const ids = { wave: "panelWave", scatter: "panelScatter", grad: "panelGrad", ci: "panelCi" };
  let visCnt = 0;
  L.order.forEach(k => {
    const el = document.getElementById(ids[k]);
    if (!el) return;
    grid.appendChild(el);
    const on = L.solo ? L.solo === k : !!L.visible[k];
    el.classList.toggle("hidden", !on);
    if (on) visCnt++;
    const full = Boolean(L.solo === k || L.spans[k]);
    el.classList.toggle("span-2", full);
    el.querySelector('[data-act="span"]')?.classList.toggle("active", full);
    el.querySelector('[data-act="solo"]')?.classList.toggle("active", L.solo === k);
  });
  if (visCnt === 1 && !L.solo) {
    L.order.forEach(k => { if (L.visible[k]) document.getElementById(ids[k])?.classList.add("span-2"); });
  }
  document.querySelectorAll(".win-chip[data-win]").forEach(ch => {
    const w = ch.dataset.win;
    if (w === "temp") ch.classList.toggle("on", !!L.showTemp);
    else ch.classList.toggle("on", L.solo ? L.solo === w : !!L.visible[w]);
  });
  document.getElementById("tempBlock").classList.toggle("hidden", !L.showTemp);
  document.documentElement.style.setProperty("--inspector-w", Math.round(L.inspectorWidth) + "px");
  document.getElementById("inspectorPane").classList.toggle("collapsed", !L.inspectorOpen);
  document.getElementById("inspectorSash").classList.toggle("collapsed", !L.inspectorOpen);
  document.getElementById("btnToggleInspector").classList.toggle("active", !!L.inspectorOpen);
  document.querySelectorAll(".sec[data-sec]").forEach(sec => sec.classList.toggle("folded", !!L.folded[sec.dataset.sec]));
  saveLayout();
  if (redraw) requestAnimationFrame(drawAll);
}

function applyPreset(preset) {
  const L = state.layout;
  L.solo = null; L.preset = preset;
  if (preset === "all") { L.visible = { wave: true, scatter: true, grad: true, ci: true }; L.spans = { wave: true, scatter: false, grad: false, ci: true }; }
  else if (preset === "wave") { L.visible = { wave: true, scatter: false, grad: false, ci: false }; L.spans.wave = true; }
  else if (preset === "scatter") { L.visible = { wave: false, scatter: true, grad: true, ci: false }; L.spans.scatter = false; L.spans.grad = false; }
  else if (preset === "ci") { L.visible = { wave: false, scatter: false, grad: false, ci: true }; L.spans.ci = true; }
  applyLayoutToDOM();
}
function toggleWindow(win) {
  const L = state.layout;
  if (L.solo) { L.solo = L.solo === win ? null : null; L.visible[win] = true; }
  else {
    const next = !L.visible[win];
    if (!next && Object.values(L.visible).filter(Boolean).length <= 1) return;
    L.visible[win] = next;
  }
  L.preset = "custom";
  applyLayoutToDOM();
}
function toggleTempSub() { state.layout.showTemp = !state.layout.showTemp; applyLayoutToDOM(); }
function togglePanelSpan(win) { state.layout.solo = null; state.layout.spans[win] = !state.layout.spans[win]; state.layout.preset = "custom"; applyLayoutToDOM(); }
function togglePanelSolo(win) { state.layout.solo = state.layout.solo === win ? null : win; applyLayoutToDOM(); }
function soloOrFocus(win) {
  if (!state.layout.visible[win] && !state.layout.solo) { state.layout.visible[win] = true; state.layout.preset = "custom"; applyLayoutToDOM(); }
  else if (state.layout.solo && state.layout.solo !== win) { state.layout.solo = win; applyLayoutToDOM(); }
  const map = { wave: "panelWave", scatter: "panelScatter", grad: "panelGrad", ci: "panelCi" };
  document.getElementById(map[win])?.scrollIntoView({ behavior: "smooth", block: "nearest" });
}
function setGridCols(cols) { state.layout.solo = null; state.layout.gridCols = cols; applyLayoutToDOM(); }
function toggleInspector() { state.layout.inspectorOpen = !state.layout.inspectorOpen; applyLayoutToDOM(); }
function toggleSec(secName) { state.layout.folded[secName] = !state.layout.folded[secName]; applyLayoutToDOM(false); }
function resetLayout() { state.layout = DEFAULT_LAYOUT(); applyLayoutToDOM(); setStatusBar("已复位默认布局"); }

function initLayoutInteractions() {
  const sash = document.getElementById("inspectorSash");
  let vDrag = false, vStartX = 0, vStartW = 316;
  sash.addEventListener("mousedown", (ev) => { vDrag = true; vStartX = ev.clientX; vStartW = state.layout.inspectorWidth; sash.classList.add("dragging"); document.body.style.userSelect = "none"; });
  sash.addEventListener("dblclick", () => { state.layout.inspectorWidth = 316; applyLayoutToDOM(); });

  let hTarget = null, hStartY = 0, hStartH = 0, hStartR = 0, hHandle = null;
  document.querySelectorAll(".h-resize[data-resize]").forEach(el => {
    el.addEventListener("mousedown", (ev) => {
      ev.preventDefault(); hTarget = el.dataset.resize; hStartY = ev.clientY; hStartH = state.layout.heights[hTarget] || 195; hHandle = el;
      el.classList.add("dragging"); document.body.style.userSelect = "none";
    });
  });
  const tempSash = document.getElementById("tempSash");
  tempSash.addEventListener("mousedown", (ev) => {
    ev.preventDefault(); hTarget = "inner_temp"; hStartY = ev.clientY; hStartH = state.layout.heights.wave; hStartR = state.layout.heights.temp; hHandle = tempSash;
    tempSash.classList.add("dragging"); document.body.style.userSelect = "none";
  });

  window.addEventListener("mousemove", (ev) => {
    if (vDrag) {
      state.layout.inspectorWidth = Math.max(236, Math.min(540, vStartW + (vStartX - ev.clientX)));
      document.documentElement.style.setProperty("--inspector-w", Math.round(state.layout.inspectorWidth) + "px");
      drawAll();
    } else if (hTarget) {
      const dy = ev.clientY - hStartY;
      if (hTarget === "inner_temp") {
        state.layout.heights.wave = Math.max(120, Math.min(520, hStartH + dy));
        state.layout.heights.temp = Math.max(60, Math.min(260, hStartR - dy));
        drawSeries();
      } else {
        state.layout.heights[hTarget] = Math.max(120, Math.min(520, hStartH + dy));
        drawAll();
      }
    }
  });
  window.addEventListener("mouseup", () => {
    if (vDrag) { vDrag = false; sash.classList.remove("dragging"); document.body.style.userSelect = ""; saveLayout(); }
    if (hTarget) { hTarget = null; hHandle?.classList.remove("dragging"); hHandle = null; document.body.style.userSelect = ""; saveLayout(); }
  });

  let dragWin = null;
  document.querySelectorAll(".plot-panel[data-win]").forEach(panel => {
    const hd = panel.querySelector(".plot-hd");
    const win = panel.dataset.win;
    hd.addEventListener("dragstart", (ev) => {
      if (ev.target.closest("button")) { ev.preventDefault(); return; }
      dragWin = win; panel.classList.add("dragging-src"); ev.dataTransfer.effectAllowed = "move";
    });
    hd.addEventListener("dragend", () => {
      dragWin = null; document.querySelectorAll(".plot-panel").forEach(p => p.classList.remove("drag-over", "dragging-src"));
    });
    panel.addEventListener("dragover", (ev) => { if (!dragWin || dragWin === win) return; ev.preventDefault(); panel.classList.add("drag-over"); });
    panel.addEventListener("dragleave", () => panel.classList.remove("drag-over"));
    panel.addEventListener("drop", (ev) => {
      ev.preventDefault(); panel.classList.remove("drag-over");
      if (!dragWin || dragWin === win) return;
      const ord = state.layout.order.slice();
      const from = ord.indexOf(dragWin), to = ord.indexOf(win);
      if (from >= 0 && to >= 0) { ord.splice(from, 1); ord.splice(to, 0, dragWin); state.layout.order = ord; applyLayoutToDOM(); }
    });
  });
}

function setScatterAxis(ax) {
  state.scatterAxis = ax;
  document.querySelectorAll("[data-ax]").forEach(b => b.classList.toggle("active-ember", b.dataset.ax === ax));
  drawScatter();
  drawGrad();
}
function syncChannelPills() {
  Object.keys(state.channels).forEach(k => document.querySelector(`.ch-pill[data-ch="${k}"]`)?.classList.toggle("off", !state.channels[k]));
}
function toggleChannel(ch) { state.channels[ch] = !state.channels[ch]; syncChannelPills(); drawSeries(); }
function soloChannel(ch) {
  const act = Object.keys(state.channels).filter(k => state.channels[k]);
  const same = act.length === 1 && act[0] === ch;
  Object.keys(state.channels).forEach(k => state.channels[k] = same ? true : (k === ch));
  syncChannelPills(); drawSeries();
}
function toggleFitY(v) {
  state.scope.fitY = typeof v === "boolean" ? v : !state.scope.fitY;
  if (state.scope.fitY) { state.scope.yViewMin = null; state.scope.yViewMax = null; }
  document.getElementById("btnFitY").classList.toggle("active", state.scope.fitY);
  drawSeries();
}
function toggleFreeze(v) {
  state.scope.frozen = typeof v === "boolean" ? v : !state.scope.frozen;
  const btn = document.getElementById("btnFreeze");
  btn.classList.toggle("active", state.scope.frozen);
  btn.textContent = state.scope.frozen ? "已冻结" : "冻结";
  drawSeries();
}
function resetZoom() {
  state.scope.viewMin = null; state.scope.viewMax = null;
  state.scope.yViewMin = null; state.scope.yViewMax = null;
  state.scope.hoverIdx = -1;
  toggleFitY(true); toggleFreeze(false); updateZoomBadge(); drawSeries();
}
function updateZoomBadge() {
  const sc = state.scope, el = document.getElementById("zoomBadge");
  const xZ = sc.viewMin !== null && sc.viewMax !== null;
  el.textContent = xZ ? `${sc.viewMin.toFixed(0)}~${sc.viewMax.toFixed(0)}s` : "全时域";
  el.className = "tag" + (xZ ? " b-ember" : "");
}

async function api(path, opts = {}) {
  const r = await fetch(path, { headers: { "Content-Type": "application/json" }, ...opts });
  const data = await r.json();
  if (!r.ok && !data.confirmationRequired) throw new Error(data.error || r.statusText);
  return data;
}
function setStage(id, level, text) {
  const el = document.getElementById(id);
  if (!el) return;
  el.querySelector(".led").className = "led led-" + level;
  el.querySelector(".stage-v").textContent = text;
}
function updatePipeline() {
  const L = state.live?.live, C = state.live?.ctrl;
  if (L) {
    const f = Number(L.flags || 0);
    const stdOk = Number(L.gyr_std_max || 0) <= 0.0175 && (f & 16) === 0;
    const tempOk = (f & 1) !== 0 && (f & 4) === 0;
    setStage("st1", stdOk ? "ok" : "warn", `σ=${Number(L.gyr_std_max || 0).toFixed(4)}`);
    setStage("st2", tempOk ? "ok" : "err", `${Number(L.temp_c || 0).toFixed(1)}→${Number(L.target_temp_c || 0).toFixed(0)}°C`);
    const stNames = ["IDLE", "REC", "DONE"];
    const st = Number(L.state ?? C?.state ?? 0);
    setStage("st3", st === 1 ? "ember led-pulse" : (st === 2 ? "ok" : "idle"), `${stNames[st] || st} ${L.progress_pct || 0}%`);
    const cons = state.live.firmwareConsistency || "unknown";
    setStage("st4", cons === "mismatch" ? "err" : "ok", cons === "mismatch" ? "ELF 失配!" : cons);
  } else if (IS_STATIC) {
    setStage("st1", "ok", "离线"); setStage("st2", "ok", "已归档"); setStage("st3", "ok", "已归档"); setStage("st4", "ok", "HTML");
  }
  const F = state.fit;
  if (F) {
    setStage("st5", F.temp_span_c >= 5 ? "ok" : "warn", `ΔT=${F.temp_span_c.toFixed(1)}°C · ${F.align_mode}`);
    const passN = (F.axes || []).filter(a => a.recommend_write).length;
    setStage("st6", passN > 0 ? "ok" : "warn", passN > 0 ? `${passN}/3 轴可写` : "全轴保持 0");
  }
}

function renderLive() {
  const L = state.live?.live, C = state.live?.ctrl;
  if (!L) return;
  const cons = state.live.firmwareConsistency || "unknown";
  const badge = document.getElementById("elfBadge");
  badge.className = "tag " + (cons === "mismatch" ? "b-err" : "b-ok");
  badge.innerHTML = `<span class="led ${cons === "mismatch" ? "led-err" : "led-ok"}"></span>${cons === "mismatch" ? "ELF 失配" : escapeHtml(cons)}`;
  document.getElementById("kpiTemp").innerHTML = `${Number(L.temp_c || 0).toFixed(2)}<span class="wunit">°C</span>`;
  document.getElementById("kpiGz").innerHTML = `${Number(L.gyr_mean_z || 0).toFixed(5)}<span class="wunit">rad/s</span>`;
  const std = Number(L.gyr_std_max || 0);
  const stdEl = document.getElementById("kpiStd");
  stdEl.innerHTML = `${std.toFixed(4)}<span class="wunit">rad/s</span>`;
  stdEl.style.color = std <= 0.0175 ? "var(--ok)" : "var(--warn)";
  document.getElementById("kpiHeater").textContent = Number(L.heater_out || 0).toFixed(0);
  document.getElementById("kpiTarget").innerHTML = `${Number(L.target_temp_c || 0).toFixed(1)}<span class="wunit">°C</span>`;
  const stNames = ["IDLE", "RECORDING", "DONE"];
  const st = Number(L.state ?? C?.state ?? 0), cnt = Number(C?.count ?? 0), pct = Number(L.progress_pct || 0);
  document.getElementById("kpiState").innerHTML = `<span style="color:${st === 1 ? "var(--ember-hi)" : (st === 2 ? "var(--ok)" : "var(--muted)")};font-weight:600">${stNames[st] || st}</span>`;
  const bar = document.getElementById("recProgress");
  bar.style.width = `${pct}%`; bar.classList.toggle("ok", st === 2 && cnt > 0);
  document.getElementById("gaugeLabel").textContent = `CCMRAM · #${C?.run_id ?? 0}`;
  document.getElementById("gaugePct").textContent = `${pct}% (${cnt}/1400)`;
  document.getElementById("btnPull")?.classList.toggle("btn-pulse", st === 2 && cnt > 0);
  document.getElementById("btnCmdStop")?.classList.toggle("btn-danger", st === 1);
  document.getElementById("liveSub").textContent = `跳变沿 ${L.temp_edge_count || 0} · acc偏差 ${(Number(L.acc_dev_cmps2 || 0) / 100).toFixed(2)} m/s²`;
  document.getElementById("pollLed").className = "led led-ok" + (state.pollTimer ? " led-pulse" : "");
  updatePipeline();
}

async function pollLive() {
  if (IS_STATIC) return;
  try {
    state.live = await api("/api/live");
    renderLive();
    setToast("liveToast", `已刷新 ${new Date().toLocaleTimeString()}`, "ok");
  } catch (e) {
    const badge = document.getElementById("elfBadge");
    badge.className = "tag b-warn"; badge.innerHTML = `<span class="led led-warn"></span>未连接`;
    setToast("liveToast", "读取失败: " + e.message, "err");
  }
}
function togglePoll() {
  if (state.pollTimer) { clearInterval(state.pollTimer); state.pollTimer = null; }
  if (document.getElementById("chkPoll").checked) {
    pollLive();
    state.pollTimer = setInterval(pollLive, Number(document.getElementById("selPollMs").value || 1200));
  }
}

function renderConfirmPlanTable(plan, assignments) {
  const wrap = document.getElementById("confirmTableWrap");
  const items = Array.isArray(plan?.writes) ? plan.writes : (Array.isArray(plan?.changes) ? plan.changes : null);
  const rows = items && items.length
    ? items.map(it => `<tr><td>${escapeHtml(it.variable || it.name || "--")}</td><td style="color:var(--muted)">${escapeHtml(it.address || "--")}</td><td>${escapeHtml(it.currentValue ?? "--")}</td><td style="color:var(--ember-hi);font-weight:600">${escapeHtml(it.targetValue ?? it.value ?? "--")}</td></tr>`).join("")
    : Object.entries(assignments || {}).map(([k, v]) => `<tr><td>${escapeHtml(k)}</td><td style="color:var(--muted)">DWARF</td><td>--</td><td style="color:var(--ember-hi);font-weight:600">${escapeHtml(v)}</td></tr>`).join("");
  wrap.innerHTML = `<table class="plan-tbl"><thead><tr><th>变量</th><th>地址</th><th>当前值</th><th>写入值</th></tr></thead><tbody>${rows}</tbody></table>`;
}
async function writeVarsWithConfirm(assignments, label = "") {
  const res = await api("/api/write", { method: "POST", body: JSON.stringify({ assignments, actor: "UI", label }) });
  if (res.confirmationRequired) {
    state.pendingWrite = { assignments, label, confirmationId: res.confirmationId };
    renderConfirmPlanTable(res.plan || res, assignments);
    document.getElementById("confirmBody").textContent = JSON.stringify(res.plan || res, null, 2);
    document.getElementById("confirmModal").style.display = "flex";
    return null;
  }
  return res;
}
function closeConfirm() { document.getElementById("confirmModal").style.display = "none"; state.pendingWrite = null; }
async function submitConfirm(remember) {
  if (!state.pendingWrite) return;
  const { assignments, label, confirmationId } = state.pendingWrite;
  closeConfirm();
  try {
    await api("/api/write", { method: "POST", body: JSON.stringify({ assignments, label, actor: "UI", confirmationId, remember }) });
    setToast("liveToast", `已写入: ${label}`, "ok");
    setTimeout(pollLive, 250);
  } catch (e) { setToast("liveToast", "写入失败: " + e.message, "err"); }
}
async function setTargetTemp(t) {
  try {
    const label = t === 0 ? "自然降温 (0°C)" : (t < 0 ? "恢复默认恒温" : `目标温度=${t}°C`);
    const r = await writeVarsWithConfirm({ "imu_thermal_id_ctrl.target_temp_c": t }, label);
    if (r) { setToast("liveToast", `已下发 ${label}`, "ok"); setTimeout(pollLive, 250); }
  } catch (e) { setToast("liveToast", e.message, "err"); }
}
async function sendCmd(cmd) {
  const names = { 1: "重录 (START)", 2: "冻结 (STOP)", 3: "退出 (EXIT)" };
  try {
    const r = await writeVarsWithConfirm({ "imu_thermal_id_ctrl.cmd": cmd }, names[cmd] || `cmd=${cmd}`);
    if (r) { setToast("liveToast", `已下发 ${names[cmd] || cmd}`, "ok"); setTimeout(pollLive, 250); }
  } catch (e) { setToast("liveToast", e.message, "err"); }
}
async function addEmberWatches() {
  if (IS_STATIC) return;
  try {
    await api("/api/watches", { method: "POST", body: "{}" });
    setToast("liveToast", "已挂载 5 路温漂变量至 EmberProbe", "ok");
  } catch (e) { setToast("liveToast", "挂载失败: " + e.message, "err"); }
}
async function pullLog() {
  const tag = (document.getElementById("inpTag").value || "sweep").trim();
  const btn = document.getElementById("btnPull");
  const wrap = document.getElementById("pullProgWrap"), bar = document.getElementById("pullProgBar");
  btn.disabled = true; wrap.classList.remove("hidden"); bar.style.width = "6%";
  try {
    const start = await api("/api/pull", { method: "POST", body: JSON.stringify({ tag, auto_fit: true }) });
    while (true) {
      await new Promise(r => setTimeout(r, 380));
      const st = await api(`/api/pull/${start.jobId}`);
      const pct = st.total > 0 ? Math.round((st.done / st.total) * 100) : 12;
      bar.style.width = Math.max(8, pct) + "%";
      setToast("liveToast", st.message || `拉取 ${pct}%`, "info");
      if (st.finished) {
        if (st.error) throw new Error(st.error);
        bar.style.width = "100%";
        await syncFromServer(true);
        if (!st.fitted && state.runs.length) await runFit();
        setToast("liveToast", `已入库: ${st.file || tag}`, "ok");
        break;
      }
    }
  } catch (e) { setToast("liveToast", "拉取失败: " + e.message, "err"); }
  finally { btn.disabled = false; setTimeout(() => wrap.classList.add("hidden"), 900); }
}

function markOptionsDirty() {
  state.optionsDirty = true;
  const b = document.getElementById("btnRunFit");
  if (b) { b.classList.add("btn-dirty"); b.textContent = "拟合*"; }
}
function clearOptionsDirty() {
  state.optionsDirty = false;
  const b = document.getElementById("btnRunFit");
  if (b) { b.classList.remove("btn-dirty"); b.textContent = "拟合"; }
}
function renderRuns() {
  const box = document.getElementById("runsList");
  const activeN = state.runs.filter(r => !r.error && state.enabled[r.name] !== false).length;
  document.getElementById("runsCountBadge").textContent = `${activeN}/${state.runs.length}`;
  if (!state.runs.length) {
    box.innerHTML = `<div class="run-meta" style="padding:4px">thermal_id_logs/ 暂无录包</div>`;
    return;
  }
  box.innerHTML = state.runs.map((r, i) => {
    const safe = escapeHtml(r.name);
    if (r.error) return `<div class="run-item"><div class="run-head"><span class="run-name" style="color:var(--err)">✕ ${safe}</span><span class="tag b-err">损坏</span></div></div>`;
    const on = state.enabled[r.name] !== false;
    const col = RUN_COLORS[i % RUN_COLORS.length];
    return `<div class="run-item ${on ? "" : "is-off"}">
      <div class="run-head">
        <label class="run-name" style="cursor:pointer"><input type="checkbox" ${on ? "checked" : ""} ${IS_STATIC ? "disabled" : ""} data-run="${safe}" onchange="onToggleRun(this.dataset.run, this.checked)"><span style="color:${col}">●</span>${safe}</label>
        <span class="tag ${r.has_cool ? "b-ok" : "b-warn"}" style="padding:0 4px">${r.has_cool ? "含降温" : "单向"}</span>
      </div>
      <div class="run-meta">${r.valid_count}/${r.count}窗 · ${r.duration_s}s · ${r.temp_min_c ?? "-"}~${r.temp_max_c ?? "-"}°C · 沿${r.edge_total}</div>
    </div>`;
  }).join("");
}
async function onToggleRun(name, on) { state.enabled[name] = on; renderRuns(); await runFit(); }
async function refreshRuns() {
  if (IS_STATIC) return;
  const data = await api("/api/runs");
  state.runs = data.runs || [];
  renderRuns();
}
async function runFit() {
  if (IS_STATIC) return;
  const files = state.runs.filter(r => !r.error && state.enabled[r.name] !== false).map(r => r.name);
  if (!files.length) { setToast("fitToast", "至少勾选 1 个有效录包", "warn"); return; }
  const refV = document.getElementById("optRefTemp").value.trim();
  const payload = { files, align: document.getElementById("optAlign").value, ref_temp: refV === "" ? null : Number(refV), actor: "UI" };
  try {
    setToast("fitToast", "辨识中...", "info");
    state.fit = await api("/api/fit", { method: "POST", body: JSON.stringify(payload) });
    clearOptionsDirty(); resetZoom(); renderFit();
    setToast("fitToast", `完成 · 温跨 ${state.fit.temp_span_c.toFixed(1)}°C`, "ok");
  } catch (e) { setToast("fitToast", "拟合失败: " + e.message, "err"); }
}
function renderActivity() {
  const box = document.getElementById("activityLog");
  document.getElementById("revBadge").textContent = `rev ${Math.max(0, state.rev)}`;
  document.getElementById("sbRight").textContent = `rev ${Math.max(0, state.rev)} · ${state.runs.length} 包`;
  if (!state.events.length) { box.innerHTML = `<div class="run-meta" style="padding:3px">暂无记录</div>`; return; }
  const latest = state.events[state.events.length - 1];
  if (latest) setStatusBar(`[${latest.actor}] ${latest.msg}`);
  box.innerHTML = state.events.slice().reverse().map(ev =>
    `<div class="event-item"><span style="color:var(--dim)">${escapeHtml(ev.time)}</span> <span class="tag b-ok" style="padding:0 4px;font-size:9.5px">${escapeHtml(ev.actor)}</span> ${escapeHtml(ev.msg)}</div>`
  ).join("");
}
async function syncFromServer(force = false) {
  if (IS_STATIC) return;
  try {
    const st = await api("/api/state");
    if (force || st.rev !== state.rev) {
      state.rev = st.rev;
      state.runs = st.runs || [];
      state.events = st.events || [];
      renderRuns(); renderActivity();
      if (st.fit) { state.fit = st.fit; renderFit(); } else drawAll();
    }
  } catch (_) {}
}
function highlightMacros(raw) {
  return escapeHtml(raw).split("\n").map(line =>
    line.replace(/^(\s*#define)(\s+)([A-Z0-9_]+)(\s+)(.+)$/, '<span class="tok-pp">$1</span>$2<span class="tok-id">$3</span>$4<span class="tok-num">$5</span>')
  ).join("\n");
}
function copyMacros() {
  if (!state.fit) { setToast("fitToast", "暂无宏可复制", "warn"); return; }
  if (navigator.clipboard?.writeText) navigator.clipboard.writeText(state.fit.macros).then(() => setToast("fitToast", "已复制 C 宏", "ok"));
}
async function exportHtmlReport() {
  if (IS_STATIC) return;
  try {
    const res = await api("/api/save-report", { method: "POST", body: "{}" });
    setToast("fitToast", `已保存 ${res.html.split("/").pop()}`, "ok");
  } catch (e) { setToast("fitToast", "保存失败: " + e.message, "err"); }
}

function renderFit() {
  const F = state.fit;
  if (!F) return;
  const ax = Object.fromEntries((F.axes || []).map(a => [a.axis, a]));
  const setK = (id, a) => {
    const el = document.getElementById(id);
    if (!el || !a) return;
    el.textContent = a.k_t.toExponential(2);
    el.style.color = a.recommend_write ? "var(--ok)" : "var(--muted)";
  };
  setK("outKx", ax.X); setK("outKy", ax.Y); setK("outKz", ax.Z);
  document.getElementById("macroBox").innerHTML = highlightMacros(F.macros);
  document.getElementById("tempSummary").textContent = `${F.temp_min_c.toFixed(1)}~${F.temp_max_c.toFixed(1)}°C (ΔT ${F.temp_span_c.toFixed(1)}°C)`;

  const passN = F.axes.filter(a => a.recommend_write).length;
  const ciBadge = document.getElementById("ciSummaryBadge");
  ciBadge.textContent = passN > 0 ? `${passN}/3 轴通过门控` : "全轴保持 0.0f";
  ciBadge.className = "tag " + (passN > 0 ? "b-ok" : "b-warn");

  document.querySelector("#metricsTable tbody").innerHTML = F.axes.map(a => {
    const col = a.recommend_write ? "var(--ok)" : "var(--warn)";
    const ciTxt = (a.ci95_lo !== null && a.ci95_hi !== null) ? `[${a.ci95_lo.toExponential(1)}, ${a.ci95_hi.toExponential(1)}]` : "n/a";
    return `<tr>
      <td style="font-weight:600;color:${col}">${a.axis}</td>
      <td>${a.b0_at_ref >= 0 ? "+" : ""}${a.b0_at_ref.toFixed(5)}</td>
      <td style="color:${col};font-weight:600">${a.k_t >= 0 ? "+" : ""}${a.k_t.toExponential(2)}</td>
      <td>${ciTxt}</td>
      <td>${a.n_eff}</td>
      <td>${a.rmse_raw.toExponential(1)}→${a.rmse_linear.toExponential(1)}</td>
      <td>${a.k_dt >= 0 ? "+" : ""}${a.k_dt.toExponential(1)}</td>
      <td style="color:${col}">${escapeHtml(a.note)}</td>
    </tr>`;
  }).join("");

  updatePipeline();
  drawAll();
}

/* ===== Canvas 渲染（VS Code Dark Modern + EmberProbe 中性炭黑网格） ===== */
function prepCanvas(id, logicalH) {
  const cv = document.getElementById(id);
  const dpr = Math.min(2.5, window.devicePixelRatio || 1);
  const w = Math.max(200, Math.floor(cv.parentElement?.clientWidth || cv.clientWidth || 560));
  const h = Math.max(56, Math.round(logicalH));
  cv.style.width = w + "px"; cv.style.height = h + "px";
  const bw = Math.round(w * dpr), bh = Math.round(h * dpr);
  if (cv.width !== bw) cv.width = bw;
  if (cv.height !== bh) cv.height = bh;
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { cv, ctx, w, h };
}
function drawEmptyState(ctx, w, h, title, sub) {
  ctx.strokeStyle = "#222224"; ctx.lineWidth = 1;
  for (let x = 32; x < w; x += 32) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke(); }
  for (let y = 26; y < h; y += 26) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke(); }
  ctx.textAlign = "center"; ctx.fillStyle = "#8e8e93"; ctx.font = "600 11.5px -apple-system,sans-serif";
  ctx.fillText(title, w / 2, h / 2 - 4);
  if (sub) { ctx.fillStyle = "#68686d"; ctx.font = "10.5px Consolas,monospace"; ctx.fillText(sub, w / 2, h / 2 + 13); }
  ctx.textAlign = "left";
}
function drawGrid(ctx, pad, w, h, xMin, xMax, yMin, yMax, xUnit, yUnit, yTicks = 4, xTicks = 5, yFixed = null) {
  const pw = Math.max(10, w - pad.l - pad.r), ph = Math.max(10, h - pad.t - pad.b);
  const sx = v => pad.l + ((v - xMin) / Math.max(1e-9, xMax - xMin)) * pw;
  const sy = v => pad.t + (1 - (v - yMin) / Math.max(1e-9, yMax - yMin)) * ph;
  ctx.font = "10px Consolas, monospace"; ctx.lineWidth = 1;
  for (let i = 0; i <= yTicks; i++) {
    const y = Math.round(pad.t + ph * (i / yTicks)) + 0.5;
    ctx.strokeStyle = (i === 0 || i === yTicks) ? "#2d2d30" : "#222224";
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
    const v = yMax - (yMax - yMin) * (i / yTicks);
    const span = Math.abs(yMax - yMin);
    const txt = (yFixed !== null ? v.toFixed(yFixed) : v.toFixed(span < 0.05 ? 4 : (span < 3 ? 2 : 1))) + yUnit;
    ctx.fillStyle = "#8e8e93"; ctx.textAlign = "right"; ctx.fillText(txt, pad.l - 5, y + 3);
  }
  ctx.textAlign = "center";
  for (let i = 0; i <= xTicks; i++) {
    const x = Math.round(pad.l + pw * (i / xTicks)) + 0.5;
    ctx.strokeStyle = (i === 0 || i === xTicks) ? "#2d2d30" : "#222224";
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
    const v = xMin + (xMax - xMin) * (i / xTicks);
    ctx.fillStyle = "#8e8e93"; ctx.fillText((Math.abs(xMax - xMin) < 15 ? v.toFixed(1) : v.toFixed(0)) + xUnit, x, h - 5);
  }
  ctx.textAlign = "left";
  if (yMin < 0 && yMax > 0) {
    const y0 = Math.round(sy(0)) + 0.5;
    ctx.strokeStyle = "#424246"; ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(pad.l, y0); ctx.lineTo(w - pad.r, y0); ctx.stroke(); ctx.setLineDash([]);
  }
  return { sx, sy, pw, ph };
}

function updateHud(idx, cursorPx, canvasW) {
  const F = state.fit, hud = document.getElementById("scopeHud");
  if (!F || idx < 0 || !F.series || idx >= F.series.t_s.length) {
    document.getElementById("cursorTimeBadge").textContent = "t=--";
    ["cvValX", "cvValY", "cvValZ", "cvValT", "cvValPwm"].forEach(id => document.getElementById(id).textContent = "--");
    if (hud) hud.style.display = "none";
    return;
  }
  const S = F.series;
  const tb = document.getElementById("cursorTimeBadge");
  tb.textContent = `${state.scope.frozen ? "❄ " : ""}t=${S.t_s[idx].toFixed(1)}s`;
  tb.className = "tag " + (state.scope.frozen ? "b-ember" : "b-ok");
  document.getElementById("cvValX").textContent = S.gyr_x[idx].toFixed(4);
  document.getElementById("cvValY").textContent = S.gyr_y[idx].toFixed(4);
  document.getElementById("cvValZ").textContent = S.gyr_z[idx].toFixed(4);
  document.getElementById("cvValT").textContent = S.temp[idx].toFixed(2) + "°C";
  document.getElementById("cvValPwm").textContent = S.heater_pct[idx].toFixed(0) + "%";
  if (hud && cursorPx !== null) {
    hud.innerHTML = `<div class="hud-hd"><span>t = ${S.t_s[idx].toFixed(1)}s</span><span style="color:${S.cool[idx] ? "var(--info)" : "var(--ok)"}">${S.cool[idx] ? "COOL" : "HEAT"}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.temp}"></span>T</span><span class="hud-v">${S.temp[idx].toFixed(2)} °C</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gx}"></span>X</span><span class="hud-v">${S.gyr_x[idx].toFixed(5)}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gy}"></span>Y</span><span class="hud-v">${S.gyr_y[idx].toFixed(5)}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gz}"></span>Z</span><span class="hud-v">${S.gyr_z[idx].toFixed(5)}</span></div>`;
    hud.classList.toggle("frozen", state.scope.frozen);
    hud.style.display = "block";
    const hw = hud.offsetWidth || 138;
    hud.style.left = Math.max(8, (cursorPx + 14 + hw > canvasW - 10) ? (cursorPx - hw - 12) : (cursorPx + 12)) + "px";
  }
}

function drawSeries() {
  if (document.getElementById("panelWave").classList.contains("hidden")) return;
  const gH = state.layout.solo === "wave" ? Math.max(state.layout.heights.wave, window.innerHeight - (state.layout.showTemp ? 300 : 185)) : state.layout.heights.wave;
  const G = prepCanvas("cvGyr", gH);
  const T = state.layout.showTemp ? prepCanvas("cvTemp", state.layout.heights.temp) : null;
  const F = state.fit;
  if (!F || !F.series || !F.series.t_s.length) {
    drawEmptyState(G.ctx, G.w, G.h, "NO SIGNAL", "拉取或放入温漂 .bin 至 thermal_id_logs/");
    if (T) drawEmptyState(T.ctx, T.w, T.h, "NO TEMPERATURE", "");
    updateHud(-1, null, G.w);
    return;
  }
  const S = F.series;
  const fullMin = S.t_s[0], fullMax = Math.max(S.t_s[S.t_s.length - 1], fullMin + 1);
  state.scope.tMin = fullMin; state.scope.tMax = fullMax; state.scope.width = G.w; state.scope.height = G.h;
  const tMin = state.scope.viewMin ?? fullMin, tMax = state.scope.viewMax ?? fullMax;

  const yPool = [];
  for (let i = 0; i < S.t_s.length; i++) {
    if (state.scope.fitY && (S.t_s[i] < tMin || S.t_s[i] > tMax)) continue;
    if (state.channels.gx) yPool.push(S.gyr_x[i]);
    if (state.channels.gy) yPool.push(S.gyr_y[i]);
    if (state.channels.gz) yPool.push(S.gyr_z[i]);
  }
  const pool = yPool.length ? yPool : S.gyr_z;
  const rLo = Math.min(...pool), rHi = Math.max(...pool), padY = Math.max(1e-4, (rHi - rLo) * 0.14);
  state.scope.yFullMin = rLo - padY; state.scope.yFullMax = rHi + padY;
  const yMin = (!state.scope.fitY && state.scope.yViewMin !== null) ? state.scope.yViewMin : state.scope.yFullMin;
  const yMax = (!state.scope.fitY && state.scope.yViewMax !== null) ? state.scope.yViewMax : state.scope.yFullMax;
  updateZoomBadge();

  const pad = state.scope.pad;
  const g = drawGrid(G.ctx, pad, G.w, G.h, tMin, tMax, yMin, yMax, "s", "", 4, 6, 4);
  G.ctx.save(); G.ctx.beginPath(); G.ctx.rect(pad.l, pad.t, g.pw, g.ph); G.ctx.clip();

  // 降温段淡蓝阴影
  G.ctx.fillStyle = "rgba(86, 156, 214, 0.09)";
  for (let i = 0; i < S.t_s.length - 1; i++) {
    if (S.cool[i] && S.t_s[i + 1] >= tMin && S.t_s[i] <= tMax) {
      G.ctx.fillRect(g.sx(S.t_s[i]), pad.t, Math.max(1.5, g.sx(S.t_s[i + 1]) - g.sx(S.t_s[i])), g.ph);
    }
  }
  const plot = (arr, col, lw) => {
    G.ctx.strokeStyle = col; G.ctx.lineWidth = lw; G.ctx.beginPath();
    let pen = false;
    for (let i = 0; i < S.t_s.length; i++) {
      if (S.t_s[i] < tMin - 5 || S.t_s[i] > tMax + 5) { pen = false; continue; }
      const x = g.sx(S.t_s[i]), y = g.sy(arr[i]);
      if (!pen) { G.ctx.moveTo(x, y); pen = true; } else G.ctx.lineTo(x, y);
    }
    G.ctx.stroke();
  };
  if (state.channels.gx) plot(S.gyr_x, CH_COLORS.gx, 1.2);
  if (state.channels.gy) plot(S.gyr_y, CH_COLORS.gy, 1.2);
  if (state.channels.gz) plot(S.gyr_z, CH_COLORS.gz, 1.75);

  const hi = state.scope.hoverIdx;
  let cursorPx = null;
  if (hi >= 0 && hi < S.t_s.length && S.t_s[hi] >= tMin && S.t_s[hi] <= tMax) {
    cursorPx = g.sx(S.t_s[hi]);
    G.ctx.strokeStyle = state.scope.frozen ? "rgba(224,122,47,0.85)" : "rgba(236,236,236,0.42)";
    G.ctx.beginPath(); G.ctx.moveTo(cursorPx, pad.t); G.ctx.lineTo(cursorPx, pad.t + g.ph); G.ctx.stroke();
  }
  G.ctx.restore();

  if (T) {
    const tPad = { l: 64, r: 12, t: 8, b: 18 };
    const tLo = Math.min(...S.temp) - 1, tHi = Math.max(...S.temp) + 1;
    const tg = drawGrid(T.ctx, tPad, T.w, T.h, tMin, tMax, tLo, tHi, "s", "°C", 2, 6, 1);
    T.ctx.save(); T.ctx.beginPath(); T.ctx.rect(tPad.l, tPad.t, tg.pw, tg.ph); T.ctx.clip();
    // 加热 PWM 归一化背景曲线
    T.ctx.strokeStyle = "rgba(197, 134, 192, 0.55)"; T.ctx.lineWidth = 1; T.ctx.beginPath();
    S.t_s.forEach((tv, i) => {
      const y = tPad.t + (1 - S.heater_pct[i] / 100) * tg.ph;
      if (i === 0) T.ctx.moveTo(tg.sx(tv), y); else T.ctx.lineTo(tg.sx(tv), y);
    });
    T.ctx.stroke();
    // 温度主线
    T.ctx.strokeStyle = CH_COLORS.temp; T.ctx.lineWidth = 1.75; T.ctx.beginPath();
    S.t_s.forEach((tv, i) => { if (i === 0) T.ctx.moveTo(tg.sx(tv), tg.sy(S.temp[i])); else T.ctx.lineTo(tg.sx(tv), tg.sy(S.temp[i])); });
    T.ctx.stroke();
    if (cursorPx !== null) {
      T.ctx.strokeStyle = state.scope.frozen ? "rgba(224,122,47,0.85)" : "rgba(236,236,236,0.42)";
      T.ctx.beginPath(); T.ctx.moveTo(cursorPx, tPad.t); T.ctx.lineTo(cursorPx, tPad.t + tg.ph); T.ctx.stroke();
    }
    T.ctx.restore();
  }
  updateHud(hi, cursorPx, G.w);
}

function drawScatter() {
  if (document.getElementById("panelScatter").classList.contains("hidden")) return;
  const C = prepCanvas("cvScatter", state.layout.heights.scatter);
  const F = state.fit;
  if (!F || !F.series?.temp?.length) { drawEmptyState(C.ctx, C.w, C.h, "NO SCATTER", ""); return; }
  const axIdx = { X: 0, Y: 1, Z: 2 }[state.scatterAxis];
  const ax = F.axes[axIdx];
  const arr = F.series[{ X: "gyr_x", Y: "gyr_y", Z: "gyr_z" }[state.scatterAxis]];
  const T = F.series.temp, cool = F.series.cool;
  const t0 = Math.min(...T) - 0.5, t1 = Math.max(...T) + 0.5;
  const yLo = Math.min(...arr), yHi = Math.max(...arr), ym = Math.max(1e-4, (yHi - yLo) * 0.14);
  const pad = { l: 64, r: 12, t: 16, b: 20 };
  const g = drawGrid(C.ctx, pad, C.w, C.h, t0, t1, yLo - ym, yHi + ym, "°C", "", 4, 5, 4);

  for (let i = 0; i < T.length; i++) {
    C.ctx.fillStyle = cool[i] ? CH_COLORS.cool : CH_COLORS.heat;
    C.ctx.globalAlpha = 0.7;
    C.ctx.beginPath(); C.ctx.arc(g.sx(T[i]), g.sy(arr[i]), 2.1, 0, Math.PI * 2); C.ctx.fill();
  }
  C.ctx.globalAlpha = 1;
  const x0 = Math.min(...T), x1 = Math.max(...T);
  const ly0 = ax.b0_at_ref + ax.k_t * (x0 - F.ref_temp_c), ly1 = ax.b0_at_ref + ax.k_t * (x1 - F.ref_temp_c);
  C.ctx.strokeStyle = CH_COLORS.temp; C.ctx.lineWidth = 1.8;
  C.ctx.beginPath(); C.ctx.moveTo(g.sx(x0), g.sy(ly0)); C.ctx.lineTo(g.sx(x1), g.sy(ly1)); C.ctx.stroke();

  const b = document.getElementById("scatterBadge");
  b.textContent = `kT=${ax.k_t >= 0 ? "+" : ""}${ax.k_t.toExponential(2)}`;
  b.className = "tag " + (ax.recommend_write ? "b-ok" : "b-warn");
  document.getElementById("hystDetail").textContent = (ax.k_t_heat !== null && ax.k_t_cool !== null)
    ? `升 ${ax.k_t_heat.toExponential(1)} / 降 ${ax.k_t_cool.toExponential(1)} (${ax.hysteresis_ok ? "一致" : "回滞"})`
    : "单向扫温";
}

function drawGrad() {
  if (document.getElementById("panelGrad").classList.contains("hidden")) return;
  const C = prepCanvas("cvGrad", state.layout.heights.grad);
  const F = state.fit;
  if (!F || !F.series?.dtemp_dt?.length) { drawEmptyState(C.ctx, C.w, C.h, "NO GRADIENT", ""); return; }
  const axIdx = { X: 0, Y: 1, Z: 2 }[state.scatterAxis];
  const ax = F.axes[axIdx];
  const arr = F.series[{ X: "gyr_x", Y: "gyr_y", Z: "gyr_z" }[state.scatterAxis]];
  const T = F.series.temp, dt = F.series.dtemp_dt, cool = F.series.cool;
  const resid = arr.map((v, i) => v - (ax.b0_at_ref + ax.k_t * (T[i] - F.ref_temp_c)));
  const xLim = Math.max(0.05, Math.max(...dt.map(Math.abs)) * 1.1);
  const yLim = Math.max(1e-4, Math.max(...resid.map(Math.abs)) * 1.15);
  const pad = { l: 64, r: 12, t: 16, b: 20 };
  const g = drawGrid(C.ctx, pad, C.w, C.h, -xLim, xLim, -yLim, yLim, "", "", 4, 4, 4);
  for (let i = 0; i < dt.length; i++) {
    C.ctx.fillStyle = cool[i] ? CH_COLORS.cool : CH_COLORS.heat;
    C.ctx.globalAlpha = 0.65;
    C.ctx.beginPath(); C.ctx.arc(g.sx(dt[i]), g.sy(resid[i]), 2.0, 0, Math.PI * 2); C.ctx.fill();
  }
  C.ctx.globalAlpha = 1;
  document.getElementById("gradBadge").textContent = `${state.scatterAxis} · kdT=${ax.k_dt >= 0 ? "+" : ""}${ax.k_dt.toExponential(1)}`;
  document.getElementById("gradDetail").textContent = `RMSE lin=${ax.rmse_linear.toExponential(1)} → +dT/dt=${ax.rmse_with_dt.toExponential(1)}`;
}

function drawCi() {
  if (document.getElementById("panelCi").classList.contains("hidden")) return;
  const C = prepCanvas("cvCi", state.layout.heights.ci);
  const F = state.fit;
  if (!F || !F.axes?.length) { drawEmptyState(C.ctx, C.w, C.h, "NO CI", ""); return; }
  const vals = [0];
  F.axes.forEach(a => { vals.push(a.k_t); if (a.ci95_lo !== null) vals.push(a.ci95_lo, a.ci95_hi); });
  const lim = Math.max(3.5e-4, Math.min(1.2e-3, Math.max(...vals.map(Math.abs)) * 1.25));
  const pad = { l: 26, r: 12, t: 16, b: 22 };
  const pw = C.w - pad.l - pad.r, ph = C.h - pad.t - pad.b;
  const sx = v => pad.l + ((Math.max(-lim, Math.min(lim, v)) + lim) / (2 * lim)) * pw;

  C.ctx.font = "9.5px Consolas, monospace";
  [-lim, -lim / 2, 0, lim / 2, lim].forEach(tk => {
    const x = Math.round(sx(tk)) + 0.5;
    C.ctx.strokeStyle = tk === 0 ? "#424246" : "#222224";
    C.ctx.setLineDash(tk === 0 ? [3, 3] : []);
    C.ctx.beginPath(); C.ctx.moveTo(x, pad.t); C.ctx.lineTo(x, pad.t + ph); C.ctx.stroke();
    C.ctx.setLineDash([]);
    C.ctx.fillStyle = "#8e8e93"; C.ctx.textAlign = "center";
    C.ctx.fillText(tk.toExponential(1), x, C.h - 5);
  });
  C.ctx.textAlign = "left";

  F.axes.forEach((a, i) => {
    const cy = pad.t + ph * ((i + 0.5) / 3);
    const col = a.recommend_write ? CH_COLORS.heat : CH_COLORS.gx;
    C.ctx.fillStyle = "#ececec"; C.ctx.font = "600 10.5px Consolas, monospace";
    C.ctx.fillText(a.axis, 6, cy + 4);
    if (a.ci95_lo !== null && a.ci95_hi !== null) {
      const x0 = sx(a.ci95_lo), x1 = sx(a.ci95_hi);
      C.ctx.strokeStyle = col; C.ctx.lineWidth = 2;
      C.ctx.beginPath(); C.ctx.moveTo(x0, cy); C.ctx.lineTo(x1, cy); C.ctx.stroke();
      C.ctx.beginPath(); C.ctx.moveTo(x0, cy - 5); C.ctx.lineTo(x0, cy + 5); C.ctx.moveTo(x1, cy - 5); C.ctx.lineTo(x1, cy + 5); C.ctx.stroke();
    }
    C.ctx.fillStyle = col; C.ctx.beginPath(); C.ctx.arc(sx(a.k_t), cy, 3.6, 0, Math.PI * 2); C.ctx.fill();
  });
}

function drawAll() { drawSeries(); drawScatter(); drawGrad(); drawCi(); }

function findNearestIdx(tGuess) {
  const ts = state.fit?.series?.t_s;
  if (!ts || !ts.length) return -1;
  let best = 0, bestD = 1e9;
  for (let i = 0; i < ts.length; i++) { const d = Math.abs(ts[i] - tGuess); if (d < bestD) { bestD = d; best = i; } }
  return best;
}
function bindScopeGlobalDrag() {
  window.addEventListener("mousemove", (ev) => {
    const sc = state.scope;
    if (!sc.dragging) return;
    const dx = ev.clientX - sc.dragStartX, dy = ev.clientY - sc.dragStartY;
    if (Math.abs(dx) > 4 || Math.abs(dy) > 4) sc.dragMoved = true;
    if (!sc.dragMoved) return;
    sc.dragEl?.classList.add("scope-dragging");
    if (sc.viewMin !== null && sc.viewMax !== null) {
      const span = sc.dragStartMax - sc.dragStartMin, pw = Math.max(80, sc.width - sc.pad.l - sc.pad.r);
      let nMin = sc.dragStartMin - (dx / pw) * span, nMax = nMin + span;
      if (nMin < sc.tMin) { nMin = sc.tMin; nMax = nMin + span; }
      if (nMax > sc.tMax) { nMax = sc.tMax; nMin = nMax - span; }
      sc.viewMin = nMin; sc.viewMax = nMax;
    }
    if (sc.dragMode === "xy" && Math.abs(dy) > 4 && sc.dragEl?.id === "cvGyr") {
      if (sc.fitY) { sc.fitY = false; document.getElementById("btnFitY").classList.remove("active"); }
      const ySpan = sc.dragStartYMax - sc.dragStartYMin, ph = Math.max(60, sc.height - sc.pad.t - sc.pad.b);
      sc.yViewMin = sc.dragStartYMin + (dy / ph) * ySpan;
      sc.yViewMax = sc.dragStartYMax + (dy / ph) * ySpan;
    }
    drawSeries();
  });
  window.addEventListener("mouseup", () => {
    if (!state.scope.dragging) return;
    state.scope.dragging = false; state.scope.dragEl?.classList.remove("scope-dragging"); state.scope.dragEl = null;
  });
}
function bindScopeInteractions(canvasId) {
  const cv = document.getElementById(canvasId);
  if (!cv) return;
  const posOf = (ev) => {
    const r = cv.getBoundingClientRect(), mx = ev.clientX - r.left, my = ev.clientY - r.top, sc = state.scope;
    const t0 = sc.viewMin ?? sc.tMin, t1 = sc.viewMax ?? sc.tMax;
    const fx = Math.max(0, Math.min(1, (mx - sc.pad.l) / Math.max(1, r.width - sc.pad.l - sc.pad.r)));
    const fy = Math.max(0, Math.min(1, (my - sc.pad.t) / Math.max(1, r.height - sc.pad.t - sc.pad.b)));
    return { t: t0 + fx * (t1 - t0), fx, fy, mx };
  };
  cv.addEventListener("wheel", (ev) => {
    if (!state.fit?.series?.t_s?.length) return;
    ev.preventDefault();
    const sc = state.scope, p = posOf(ev), f = ev.deltaY < 0 ? 0.78 : 1.28;
    if (canvasId === "cvGyr" && (ev.shiftKey || p.mx < sc.pad.l)) {
      if (sc.fitY) { sc.fitY = false; sc.yViewMin = sc.yFullMin; sc.yViewMax = sc.yFullMax; document.getElementById("btnFitY").classList.remove("active"); }
      const span = Math.max(1e-4, (sc.yViewMax ?? sc.yFullMax) - (sc.yViewMin ?? sc.yFullMin));
      const yA = (sc.yViewMax ?? sc.yFullMax) - p.fy * span;
      const nSpan = Math.max(1e-4, Math.min(1, span * f));
      sc.yViewMax = yA + p.fy * nSpan; sc.yViewMin = sc.yViewMax - nSpan;
      drawSeries(); return;
    }
    const cMin = sc.viewMin ?? sc.tMin, cMax = sc.viewMax ?? sc.tMax, full = Math.max(1, sc.tMax - sc.tMin);
    const nSpan = Math.max(Math.min(5, full), Math.min(full, (cMax - cMin) * f));
    if (nSpan >= full * 0.995) { sc.viewMin = null; sc.viewMax = null; }
    else {
      let nMin = p.t - p.fx * nSpan, nMax = nMin + nSpan;
      if (nMin < sc.tMin) { nMin = sc.tMin; nMax = nMin + nSpan; }
      if (nMax > sc.tMax) { nMax = sc.tMax; nMin = nMax - nSpan; }
      sc.viewMin = nMin; sc.viewMax = nMax;
    }
    drawSeries();
  }, { passive: false });
  cv.addEventListener("mousedown", (ev) => {
    if ((ev.button !== 0 && ev.button !== 1) || !state.fit?.series?.t_s?.length) return;
    if (ev.button === 1) ev.preventDefault();
    const sc = state.scope;
    sc.dragging = true; sc.dragMode = ev.button === 1 ? "x" : "xy"; sc.dragMoved = false; sc.dragEl = cv;
    sc.dragStartX = ev.clientX; sc.dragStartY = ev.clientY;
    sc.dragStartMin = sc.viewMin ?? sc.tMin; sc.dragStartMax = sc.viewMax ?? sc.tMax;
    sc.dragStartYMin = sc.yViewMin ?? sc.yFullMin; sc.dragStartYMax = sc.yViewMax ?? sc.yFullMax;
  });
  cv.addEventListener("click", (ev) => {
    if (!state.fit?.series?.t_s?.length || state.scope.dragMoved) return;
    state.scope.hoverIdx = findNearestIdx(posOf(ev).t);
    toggleFreeze();
  });
  cv.addEventListener("dblclick", () => { if (state.fit?.series?.t_s?.length) resetZoom(); });
  cv.addEventListener("mousemove", (ev) => {
    if (!state.fit?.series?.t_s?.length || state.scope.dragging || state.scope.frozen) return;
    const idx = findNearestIdx(posOf(ev).t);
    if (idx !== state.scope.hoverIdx) { state.scope.hoverIdx = idx; drawSeries(); }
  });
  cv.addEventListener("mouseleave", () => { if (!state.scope.frozen && state.scope.hoverIdx !== -1) { state.scope.hoverIdx = -1; drawSeries(); } });
}

window.addEventListener("keydown", (ev) => {
  const tag = (ev.target?.tagName || "").toUpperCase();
  if (ev.key === "Escape") { if (document.getElementById("confirmModal").style.display === "flex") closeConfirm(); else if (state.scope.frozen) toggleFreeze(false); return; }
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  if (ev.key === "1") applyPreset("all");
  else if (ev.key === "2") applyPreset("wave");
  else if (ev.key === "3") applyPreset("scatter");
  else if (ev.key === "4") applyPreset("ci");
  else if (ev.key === "b" || ev.key === "B") toggleInspector();
  else if (ev.key === "f" || ev.key === "F") toggleFitY();
  else if (ev.key === "r" || ev.key === "R") resetZoom();
  else if (ev.key === " " && state.fit?.series?.t_s?.length) { ev.preventDefault(); toggleFreeze(); }
});
let resizeTimer = null;
window.addEventListener("resize", () => { clearTimeout(resizeTimer); resizeTimer = setTimeout(drawAll, 50); });

(async function init() {
  initLayoutInteractions();
  bindScopeGlobalDrag();
  bindScopeInteractions("cvGyr");
  bindScopeInteractions("cvTemp");
  applyLayoutToDOM(false);

  if (IS_STATIC) {
    const mb = document.getElementById("modeBadge");
    mb.className = "tag b-info"; mb.innerHTML = `<span class="led led-ok"></span>OFFLINE`;
    ["elfBadge", "topActions", "liveCard", "activityCard", "btnRunFit", "btnScanRuns", "fitControls"].forEach(id => document.getElementById(id)?.classList.add("hidden"));
    state.runs = EMBEDDED_REPORT.runs || [];
    state.fit = EMBEDDED_REPORT.fit;
    renderRuns(); renderFit();
    setStatusBar("离线温漂报告");
    document.getElementById("sbRight").textContent = `OFFLINE · ${state.runs.length} 包`;
  } else {
    await syncFromServer(true);
    if (state.runs.length && !state.fit) await runFit();
    pollLive();
    state.syncTimer = setInterval(() => syncFromServer(false), 1200);
  }
})();
</script>
</body>
</html>
"""


def render_html(embedded: dict[str, Any] | None = None) -> str:
    payload = "null" if embedded is None else json.dumps(embedded, ensure_ascii=False)
    return HTML_TEMPLATE.replace("__EMBERPROBE_BASE_CSS__", EMBERPROBE_BASE_CSS).replace("__EMBEDDED_JSON__", payload)


class ThermalStudioContext:
    def __init__(self, log_dir: Path):
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.jobs: dict[str, dict[str, Any]] = {}
        self.last_fit: dict[str, Any] | None = None
        self.events: list[dict[str, str]] = []
        self.rev = 1
        self.job_seq = 0
        self.lock = threading.Lock()

    def log_event(self, actor: str, msg: str) -> None:
        with self.lock:
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": msg})
            self.events = self.events[-30:]
            self.rev += 1

    def list_runs(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for path in sorted(self.log_dir.glob("*.bin")):
            try:
                out.append(tid.summarize_thermal_run_dict(tid.load_thermal_dump(path)))
            except Exception as exc:
                out.append({"name": path.name, "path": str(path), "error": str(exc), "count": 0, "valid_count": 0})
        return out

    def fit(self, body: dict[str, Any]) -> dict[str, Any]:
        actor = str(body.get("actor", "UI"))
        names = list(body.get("files", [])) or [r["name"] for r in self.list_runs() if not r.get("error")]
        runs = [tid.load_thermal_dump(self.log_dir / n) for n in names]
        align = str(body.get("align", "shift"))
        ref_temp = body.get("ref_temp", None)
        res = tid.identify_thermal_drift(runs, ref_temp_c=ref_temp, align_mode=align)
        vis = tid.build_thermal_visual_payload(runs, res)
        tid.write_thermal_dashboard(runs, res, self.log_dir)
        with self.lock:
            self.last_fit = vis
            pass_n = sum(1 for a in vis["axes"] if a["recommend_write"])
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": f"辨识({align}): ΔT={vis['temp_span_c']:.1f}°C, {pass_n}/3 轴通过"})
            self.events = self.events[-30:]
            self.rev += 1
        return vis

    def save_reports_to_workspace(self) -> dict[str, str]:
        with self.lock:
            fit = self.last_fit
        if not fit:
            raise RuntimeError("请先完成至少一次拟合再保存报告")
        runs = self.list_runs()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        html_path = self.log_dir / f"thermal_report_{stamp}.html"
        html_path.write_text(render_html({"runs": runs, "fit": fit}), encoding="utf-8")
        self.log_event("UI", f"保存报告 {html_path.name}")
        return {"html": str(html_path), "markdown": str(self.log_dir / "DASHBOARD.md")}

    def start_pull(self, tag: str, actor: str = "UI", auto_fit: bool = True) -> str:
        safe = "".join(ch for ch in tag if ch.isalnum() or ch in ("_", "-")) or "sweep"
        out_path = self.log_dir / f"{safe}_{datetime.now().strftime('%H%M%S')}.bin"
        with self.lock:
            self.job_seq += 1
            job_id = str(self.job_seq)
            self.jobs[job_id] = {"done": 0, "total": 1, "message": "准备拉取...", "finished": False, "fitted": False, "error": None}

        def worker() -> None:
            def on_prog(done: int, total: int, msg: str) -> None:
                with self.lock:
                    self.jobs[job_id].update({"done": done, "total": total, "message": msg})

            try:
                run = tid.pull_thermal_log_emberprobe(out_path, progress_cb=on_prog)
                self.log_event(actor, f"拉取 {out_path.name} ({run.header.count}窗)")
                fitted = False
                if auto_fit:
                    try:
                        self.fit({"actor": actor})
                        fitted = True
                    except Exception:
                        fitted = False
                with self.lock:
                    self.jobs[job_id].update({"finished": True, "fitted": fitted, "file": out_path.name})
            except Exception as exc:
                self.log_event(actor, f"拉取失败: {exc}")
                with self.lock:
                    self.jobs[job_id].update({"finished": True, "error": str(exc)})

        threading.Thread(target=worker, daemon=True).start()
        return job_id


def make_handler(ctx: ThermalStudioContext):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, obj: Any, status: int = HTTPStatus.OK) -> None:
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _send_html(self, html: str) -> None:
            raw = html.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store, max-age=0")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> dict[str, Any]:
            n = int(self.headers.get("Content-Length", "0"))
            return json.loads((self.rfile.read(n) if n > 0 else b"{}").decode("utf-8"))

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            try:
                if path == "/":
                    self._send_html(render_html(None))
                elif path == "/api/version":
                    self._send_json({"app": "thermal_id_studio", "version": UI_VERSION})
                elif path == "/api/runs":
                    self._send_json({"runs": ctx.list_runs()})
                elif path == "/api/live":
                    self._send_json(read_thermal_live_status())
                elif path == "/api/state":
                    with ctx.lock:
                        self._send_json({"rev": ctx.rev, "runs": ctx.list_runs(), "fit": ctx.last_fit, "events": ctx.events})
                elif path.startswith("/api/pull/"):
                    job = ctx.jobs.get(path.split("/")[-1])
                    self._send_json(job if job else {"error": "job not found"}, HTTPStatus.OK if job else HTTPStatus.NOT_FOUND)
                else:
                    self._send_json({"error": "not found"}, HTTPStatus.NOT_FOUND)
            except Exception as exc:
                self._send_json({"error": str(exc), "trace": traceback.format_exc(limit=3)}, HTTPStatus.BAD_REQUEST)

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            try:
                body = self._read_json()
                if path == "/api/fit":
                    self._send_json(ctx.fit(body))
                elif path == "/api/write":
                    actor = str(body.get("actor", "UI"))
                    label = str(body.get("label", "")) or ",".join(body.get("assignments", {}).keys())
                    res = ep.write_variables(body.get("assignments", {}), confirmation_id=body.get("confirmationId"), remember=bool(body.get("remember", False)))
                    if not res.get("confirmationRequired"):
                        ctx.log_event(actor, f"写 RAM: {label}")
                    self._send_json(res)
                elif path == "/api/watches":
                    res = add_thermal_watches_to_emberprobe(start_sampling=True, interval_ms=250)
                    ctx.log_event(str(body.get("actor", "UI")), "挂载温漂实时曲线")
                    self._send_json(res)
                elif path == "/api/pull":
                    job_id = ctx.start_pull(str(body.get("tag", "sweep")), actor=str(body.get("actor", "UI")), auto_fit=bool(body.get("auto_fit", True)))
                    self._send_json({"jobId": job_id})
                elif path == "/api/save-report":
                    self._send_json(ctx.save_reports_to_workspace())
                elif path == "/api/shutdown":
                    self._send_json({"ok": True})
                    threading.Thread(target=self.server.shutdown, daemon=True).start()
                else:
                    self._send_json({"error": "not found"}, HTTPStatus.NOT_FOUND)
            except ep.EmberProbeError as exc:
                self._send_json({"error": str(exc), "diagnostic": exc.diagnostic}, HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler


def export_standalone_report(out_html: Path, files: list[Path], align: str = "shift", ref_temp: float | None = None) -> dict[str, Any]:
    runs = [tid.load_thermal_dump(p) for p in files]
    res = tid.identify_thermal_drift(runs, ref_temp_c=ref_temp, align_mode=align)
    vis = tid.build_thermal_visual_payload(runs, res)
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(render_html({"runs": vis["runs"], "fit": vis}), encoding="utf-8")
    tid.write_thermal_dashboard(runs, res, out_html.parent)
    return vis


def _port_in_use(host: str, port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.25)
        return s.connect_ex((host, port)) == 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="EmberProbe 风格 IMU 宽温区温漂标定工作台")
    parser.add_argument("--dir", type=Path, default=Path("thermal_id_logs"), help="录包目录（默认 thermal_id_logs）")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--open", action="store_true")
    parser.add_argument("--export-html", type=Path, default=None, help="离线输出单文件交互报告")
    parser.add_argument("--files", nargs="*", type=Path, default=[], help="搭配 --export-html 使用的 .bin")
    parser.add_argument("--align", choices=("shift", "edge"), default="shift")
    parser.add_argument("--ref-temp", type=float, default=None)
    args = parser.parse_args(argv)

    if args.export_html is not None:
        if not args.files:
            parser.error("--export-html 需要至少一个 --files .bin")
        vis = export_standalone_report(args.export_html, args.files, align=args.align, ref_temp=args.ref_temp)
        print(f"已生成离线温漂报告: {args.export_html} (温跨={vis['temp_span_c']:.1f}°C)")
        return 0

    url = f"http://{args.host}:{args.port}/"
    st = check_or_replace_running_server(args.host, args.port, UI_VERSION)
    if st == "same":
        print(f"THERMAL_ID_STUDIO_READY {url} (already running, v={UI_VERSION})", flush=True)
        return 0
    if st == "stale_legacy":
        print(
            f"WARN: 端口 {args.port} 仍被旧版温漂工作台进程占用，请先关闭旧的「Thermal ID」后台终端后重试",
            flush=True,
        )
        print(f"THERMAL_ID_STUDIO_READY {url} (legacy running)", flush=True)
        return 0

    ctx = ThermalStudioContext(args.dir)
    server = ReusableThreadingHTTPServer((args.host, args.port), make_handler(ctx))
    print(f"THERMAL_ID_STUDIO_READY {url}", flush=True)
    print(f"在 VS Code 内打开: Ctrl+Shift+P -> Simple Browser: Show -> {url}", flush=True)
    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n已停止温漂工作台。")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
