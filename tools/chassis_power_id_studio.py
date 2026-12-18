#!/usr/bin/env python3
"""底盘功率模型标定工作台（EmberProbe 仪器面板风格 · 可自由编排与缩放窗口 + 独立 HTML 报告 + DASHBOARD.md 矢量 SVG）。

纯标准库 + numpy 实现，零额外前端/Python 依赖：
1. 7 节全链路状态监控（CAN1 -> 0x052 -> CCMRAM -> DAPLink -> 时延/滤波 -> 拟合 -> 验证）；
2. 经 EmberProbe 无线切换采样率（500/250/100 Hz）、触发录制（START/ARM/STOP）、切片拉取 CCMRAM 录包、写入预览参数；
3. EmberProbe 风格示波器与自由布局：窗口自由开关/跨列/独显/拖拽排序/拖拽调高、侧栏宽度拖拽与折叠、
   滚轮缩放（X/Y）、左键平移/中键纯时域平移、点击冻结与悬浮读数卡、Fit Y、双击独显通道；
4. 同步生成 EmberProbe 风格矢量 SVG 与 `DASHBOARD.md`，支持 `--export-html` 输出单文件离线报告。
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

import chassis_power_id as pid_tool  # noqa: E402
import emberprobe_bridge as ep  # noqa: E402
from emberprobe_ui_theme import (  # noqa: E402
    EMBERPROBE_BASE_CSS,
    PALETTE,
    ReusableThreadingHTTPServer,
    check_or_replace_running_server,
    compute_ui_version,
    svg_esc as _svg_esc,
    svg_frame_open as _svg_frame_open,
    svg_grid as _svg_grid,
    svg_polyline as _svg_polyline,
)

UI_VERSION = compute_ui_version(Path(__file__).resolve(), TOOLS_DIR / "emberprobe_ui_theme.py")


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>EmberProbe · Power ID</title>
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
    <span>EmberProbe · Power ID</span>
    <span id="modeBadge" class="tag b-ember"><span class="led led-ember"></span>LIVE</span>
    <span id="elfBadge" class="tag" style="cursor:pointer" title="点击刷新板端连接状态" onclick="pollLive()"><span class="led led-idle"></span>未连接</span>
  </div>

  <div class="toolbar-actions" id="topActions">
    <select id="selDecim" title="采样分频（下次 START/ARM 生效）" onchange="updateDecimSyncHint()">
      <option value="1">500 Hz · 3.2s</option>
      <option value="2">250 Hz · 6.4s</option>
      <option value="5">100 Hz · 16s</option>
    </select>
    <button id="btnApplyDecim" onclick="applyDecimation()" title="下发采样率到车端 RAM">下发</button>
    <span class="sep"></span>
    <button id="btnCmdStart" onclick="sendCmd(1)" title="立即录制（含急停，测静止空载 P0）">录 P0</button>
    <button id="btnCmdArm" class="btn-ember" onclick="sendCmd(2)" title="清空并进入 ARMED，离开急停自动开录">ARM</button>
    <button id="btnCmdStop" onclick="sendCmd(3)" title="提前冻结当前录制到 DONE">冻结</button>
    <span class="sep"></span>
    <select id="selTag" title="录包工况标签" onchange="state.userPickedTag = true">
      <option value="idle">idle (静止)</option>
      <option value="air">air (空转)</option>
      <option value="torque">torque (大扭)</option>
      <option value="dyn_train" selected>dyn_train (训练)</option>
      <option value="dyn_val">dyn_val (验证)</option>
    </select>
    <button class="btn-ok" id="btnPull" onclick="pullLog()" title="经 EmberProbe 无线切片拉取当前 CCMRAM 录包">拉取</button>
    <span class="sep"></span>
    <button class="btn-ghost" id="btnAddWatches" onclick="addEmberWatches()" title="挂载实时功率变量到 EmberProbe 曲线">挂载曲线</button>
    <button class="btn-ghost" id="btnExportHtml" onclick="exportHtmlReport()" title="导出单文件离线报告并更新 DASHBOARD.md">保存报告</button>
  </div>
</header>

<!-- 2. 单行 7 节全链路状态条 -->
<div class="pipeline" id="pipelineBar">
  <div class="stage" id="st1" title="CAN1 四轮 C620 在线状态 / 帧龄 / 峰值温度"><span class="led led-idle"></span><span class="stage-k">CAN1</span><span class="stage-v">--</span></div>
  <div class="stage" id="st2" title="CAN2 超电 0x052 帧率 / 帧龄 / 剩余能量"><span class="led led-idle"></span><span class="stage-k">0x052</span><span class="stage-v">--</span></div>
  <div class="stage" id="st3" title="CCMRAM 录制状态 / 分频 / 进度"><span class="led led-idle"></span><span class="stage-k">CCMRAM</span><span class="stage-v">--</span></div>
  <div class="stage" id="st4" title="EmberProbe DAPLink 会话与 ELF 一致性"><span class="led led-idle"></span><span class="stage-k">DAPLink</span><span class="stage-v">EmberProbe</span></div>
  <div class="stage clickable" id="st5" onclick="soloOrFocus('timing')" title="点击聚焦时延与 0x052 窗口"><span class="led led-idle"></span><span class="stage-k">时延</span><span class="stage-v">--</span></div>
  <div class="stage clickable" id="st6" onclick="soloOrFocus('cov')" title="点击聚焦四象限激励覆盖窗口"><span class="led led-idle"></span><span class="stage-k">拟合</span><span class="stage-v">--</span></div>
  <div class="stage clickable" id="st7" onclick="soloOrFocus('scatter')" title="点击聚焦拟合精度与裕量窗口"><span class="led led-idle"></span><span class="stage-k">验证</span><span class="stage-v">--</span></div>
</div>

<!-- 3. 主工作台：左示波区 + 垂直分割条 + 右 Watch 侧栏 -->
<div class="workbench">
  <main class="chart-stage">
    <!-- 紧凑模式预设 + 自由窗口多选 + 示波控制 -->
    <div class="scope-bar">
      <div class="row" style="gap:5px;flex-wrap:nowrap">
        <div class="seg-group" title="快捷布局预设（快捷键 1-4）">
          <button class="seg-btn active" data-preset="all" onclick="applyPreset('all')">总览</button>
          <button class="seg-btn" data-preset="wave" onclick="applyPreset('wave')">示波</button>
          <button class="seg-btn" data-preset="timing" onclick="applyPreset('timing')">时延</button>
          <button class="seg-btn" data-preset="fit" onclick="applyPreset('fit')">精度</button>
        </div>

        <div class="seg-group" title="自由勾选任意窗口组合（支持拖拽标题栏排序、拖拽底边调高）">
          <button class="win-chip on" data-win="wave" onclick="toggleWindow('wave')"><span class="wdot"></span>波形</button>
          <button class="win-chip on" data-win="resid" onclick="toggleResidual()"><span class="wdot"></span>残差</button>
          <button class="win-chip on" data-win="timing" onclick="toggleWindow('timing')"><span class="wdot"></span>时延</button>
          <button class="win-chip on" data-win="cov" onclick="toggleWindow('cov')"><span class="wdot"></span>覆盖</button>
          <button class="win-chip on" data-win="scatter" onclick="toggleWindow('scatter')"><span class="wdot"></span>精度</button>
        </div>

        <div class="seg-group" title="网格列数：自动 / 单列 / 双列">
          <button class="seg-btn active" data-cols="auto" onclick="setGridCols('auto')">自动</button>
          <button class="seg-btn" data-cols="1" onclick="setGridCols('1')">1列</button>
          <button class="seg-btn" data-cols="2" onclick="setGridCols('2')">2列</button>
        </div>
      </div>

      <div class="scope-right">
        <span id="zoomBadge" class="tag">全时域</span>
        <button id="btnFitY" class="btn-mini btn-toggle active" onclick="toggleFitY()" title="自动纵轴量程 (F)；关闭后支持 Shift+滚轮缩放 Y / 拖拽平移 Y">Fit Y</button>
        <button id="btnFreeze" class="btn-mini btn-toggle" onclick="toggleFreeze()" title="点击波形或按 Space 冻结游标">冻结</button>
        <button class="btn-mini" onclick="resetZoom()" title="重置缩放与游标 (R / 双击画布)">重置</button>
        <span class="sep"></span>
        <button class="btn-ghost btn-mini" onclick="resetLayout()" title="恢复默认窗口排列、高度与侧栏宽度">复位布局</button>
        <button id="btnToggleInspector" class="btn-mini btn-toggle active" onclick="toggleInspector()" title="展开/收起右侧监视面板 (B)">侧栏</button>
      </div>
    </div>

    <div class="chart-body">
      <div class="progress-wrap hidden" id="pullProgWrap" style="margin:0"><div class="progress-bar" id="pullProgBar"></div></div>

      <div class="charts-grid cols-auto" id="chartsGrid">
        <!-- 窗口 1：功率示波波形 + 可独立开关/调高的残差子图 -->
        <section class="plot-panel span-2" id="panelWave" data-win="wave">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>功率示波</span>
            <div class="plot-actions">
              <span id="cursorTimeBadge" class="tag">t=--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('wave')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('wave')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('wave')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="channel-strip" id="channelStrip" title="单击开关通道，双击独显单通道">
              <div class="ch-pill" data-ch="cap" onclick="toggleChannel('cap')" ondblclick="soloChannel('cap')" title="实测超电功率（双击独显）">
                <span class="ch-bar" style="background:var(--ch-cap)"></span><span class="ch-name">P_cap</span><span class="ch-val" id="cvValCap">--</span>
              </div>
              <div class="ch-pill" data-ch="pred" onclick="toggleChannel('pred')" ondblclick="soloChannel('pred')" title="模型预测功率（双击独显）">
                <span class="ch-bar dashed" style="color:var(--ch-pred)"></span><span class="ch-name">P_pred</span><span class="ch-val" id="cvValPred">--</span>
              </div>
              <div class="ch-pill" data-ch="mech" onclick="toggleChannel('mech')" ondblclick="soloChannel('mech')" title="机械功率 Στω（双击独显）">
                <span class="ch-bar" style="background:var(--ch-mech)"></span><span class="ch-name">Στω</span><span class="ch-val" id="cvValMech">--</span>
              </div>
              <div class="ch-pill" data-ch="k1" onclick="toggleChannel('k1')" ondblclick="soloChannel('k1')" title="铜损 k1·Στ²（双击独显）">
                <span class="ch-bar" style="background:var(--ch-k1)"></span><span class="ch-name">k1·Στ²</span><span class="ch-val" id="cvValK1">--</span>
              </div>
              <div class="ch-pill off" data-ch="k2" onclick="toggleChannel('k2')" ondblclick="soloChannel('k2')" title="铁损 k2·Σω²（双击独显）">
                <span class="ch-bar" style="background:var(--ch-k2)"></span><span class="ch-name">k2·Σω²</span><span class="ch-val" id="cvValK2">--</span>
              </div>
              <div class="ch-right">
                <span>err <b id="cvValErr" style="color:var(--text-bright)">--</b></span>
                <span style="color:var(--warn)" title="制动回馈区（Στω < -5W，不参与主拟合）">■ 制动区</span>
              </div>
            </div>

            <div class="canvas-well" id="wellSeries">
              <canvas id="cvSeries" class="scope-interactive"></canvas>
              <div class="scope-hud" id="scopeHud"></div>
            </div>

            <div id="residBlock">
              <div class="inner-sash" id="residSash" title="上下拖拽调整波形与残差高度比例"></div>
              <div class="sub-bar" style="margin:2px 0 3px">
                <span title="P_err = P_cap − P_pred（正值表示模型低估）">残差 <span style="color:var(--ch-err)">P_err</span></span>
                <span id="residSummary">RMSE --</span>
              </div>
              <div class="canvas-well">
                <canvas id="cvResid" class="scope-interactive"></canvas>
              </div>
            </div>
          </div>
          <div class="h-resize" data-resize="wave" title="上下拖拽调整主波形高度"></div>
        </section>

        <!-- 窗口 2：时延 / 一阶滤波扫描 + 0x052 直方图 -->
        <section class="plot-panel" id="panelTiming" data-win="timing">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>时延 / 0x052</span>
            <div class="plot-actions">
              <div class="seg-group">
                <button id="btnCurveDelay" class="seg-btn active-ember" onclick="setTimingMode('delay')">Δt</button>
                <button id="btnCurveLpf" class="seg-btn" onclick="setTimingMode('lpf')">τ</button>
              </div>
              <span id="delaySummary" class="tag">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('timing')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('timing')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('timing')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="canvas-well"><canvas id="cvDelay"></canvas></div>
            <div class="sub-bar">
              <span>0x052 帧间隔 (ms)</span>
              <span id="histHover">--</span>
            </div>
            <div class="canvas-well"><canvas id="cvHist"></canvas></div>
          </div>
          <div class="h-resize" data-resize="timing" title="上下拖拽调整时延窗口高度"></div>
        </section>

        <!-- 窗口 3：四象限激励覆盖 -->
        <section class="plot-panel" id="panelCov" data-win="cov">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>激励覆盖 · Σω²–Στ²</span>
            <div class="plot-actions">
              <span id="covBadge" class="tag b-warn">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('cov')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('cov')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('cov')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="canvas-well"><canvas id="cvCov"></canvas></div>
            <div class="cov-grid" id="covGrid"></div>
            <ul class="advice" id="covAdvice"></ul>
          </div>
          <div class="h-resize" data-resize="cov" title="上下拖拽调整覆盖窗口高度"></div>
        </section>

        <!-- 窗口 4：45° 拟合精度与指标表 -->
        <section class="plot-panel span-2" id="panelScatter" data-win="scatter">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>拟合精度 · 45°</span>
            <div class="plot-actions">
              <span class="run-meta" style="margin-right:3px">
                <span style="color:var(--info)">●</span>Train
                <span style="color:var(--ok);margin-left:4px">●</span>Val
                <span style="color:var(--warn);margin-left:4px">●</span>Regen
              </span>
              <span id="marginBadge" class="tag">--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('scatter')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('scatter')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('scatter')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd" style="display:grid;grid-template-columns:minmax(220px,275px) minmax(0,1fr);gap:8px;align-items:start">
            <div class="canvas-well"><canvas id="cvScatter"></canvas></div>
            <div style="overflow-x:auto">
              <table class="metrics" id="metricsTable">
                <thead>
                  <tr>
                    <th>集合</th>
                    <th>样本 (N_eff)</th>
                    <th title="平均残差 mean(P_cap − P_pred)">Bias</th>
                    <th>RMSE</th>
                    <th>MAE</th>
                    <th>|err| P95</th>
                    <th title="P_cap − P_pred 的 P95/P99 分位（正值=模型低估）">低估 P95/99</th>
                    <th title="高功率段 P≥30W 的 P_cap/P_pred 分位，作 MARGIN 初值（须 E4 闭环验证）">裕量 P95/99</th>
                  </tr>
                </thead>
                <tbody>
                  <tr><td colspan="8" style="text-align:center;color:var(--dim);padding:12px">待拟合</td></tr>
                </tbody>
              </table>
            </div>
          </div>
          <div class="h-resize" data-resize="scatter" title="上下拖拽调整精度窗口高度"></div>
        </section>
      </div>
    </div>
  </main>

  <!-- 侧栏宽度拖拽分割条 -->
  <div class="v-sash" id="inspectorSash" title="左右拖拽调整侧栏宽度（双击恢复默认）"></div>

  <!-- 右侧：EmberProbe 可折叠 Watch & Control 面板 -->
  <aside class="inspector" id="inspectorPane">
    <!-- 1. LIVE WATCH -->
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
            <tr><td class="wk"><span class="wbar" style="background:var(--ch-cap)"></span>p_cap_w</td><td class="wv" id="kpiPcap">--<span class="wunit">W</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--ch-pred)"></span>p_model_w</td><td class="wv" id="kpiPmod">--<span class="wunit">W</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--ch-err)"></span>p_err_w</td><td class="wv" id="kpiPerr">--<span class="wunit">W</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--info)"></span>cap_hz_est</td><td class="wv" id="kpiHz">--<span class="wunit">Hz</span></td></tr>
            <tr><td class="wk"><span class="wbar" style="background:var(--warn)"></span>peak_temp_c</td><td class="wv" id="kpiTemp">--<span class="wunit">°C</span></td></tr>
            <tr><td class="wk"><span class="wbar"></span>record_state</td><td class="wv" id="kpiState">--</td></tr>
          </tbody>
        </table>
        <div class="gauge-box">
          <div class="gauge-hd"><span id="gaugeLabel">CCMRAM</span><span id="gaugePct">0% (0/1600)</span></div>
          <div class="progress-wrap"><div class="progress-bar" id="recProgress"></div></div>
        </div>
        <div class="run-meta" id="liveSub" style="margin-top:5px">等待板端遥测</div>
        <div class="toast" id="liveToast"></div>
      </div>
    </section>

    <!-- 2. CAPTURES -->
    <section class="sec" data-sec="runs">
      <div class="sec-hd" onclick="toggleSec('runs')">
        <span class="sec-title"><span class="chev">▾</span>CAPTURES <span id="runsCountBadge" class="tag" style="padding:0 4px">0</span></span>
        <button class="btn-ghost btn-mini" id="btnScanRuns" onclick="event.stopPropagation(); refreshRuns()">扫描</button>
      </div>
      <div class="sec-bd" style="padding:5px 7px">
        <div class="runs-list" id="runsList"></div>
      </div>
    </section>

    <!-- 3. MODEL FIT -->
    <section class="sec" data-sec="fit">
      <div class="sec-hd" onclick="toggleSec('fit')">
        <span class="sec-title"><span class="chev">▾</span>MODEL FIT</span>
        <button id="btnRunFit" class="btn-ember btn-mini" onclick="event.stopPropagation(); runFit()">拟合</button>
      </div>
      <div class="sec-bd">
        <div class="param-grid">
          <div class="param-cell"><span class="pl">K1</span><span class="pv" id="outK1">--</span><span class="pu">W/Nm²</span></div>
          <div class="param-cell"><span class="pl">K2</span><span class="pv" id="outK2">--</span><span class="pu">W/(rad/s)²</span></div>
          <div class="param-cell"><span class="pl">P0</span><span class="pv" id="outP0">--</span><span class="pu">W</span></div>
        </div>
        <div class="row" style="margin-bottom:6px;gap:4px">
          <span class="tag" id="diagCond">cond --</span>
          <span class="tag" id="diagCorr">corr --</span>
          <span class="tag" id="diagSrc">fdb</span>
        </div>

        <div id="fitControls">
          <div class="row" style="margin-bottom:4px">
            <select id="optSource" style="flex:1" onchange="markOptionsDirty()">
              <option value="fdb" selected>fdb · 反馈力矩</option>
              <option value="cmd">cmd · 指令力矩</option>
            </select>
            <input id="optFixedP0" type="number" step="0.05" placeholder="固定 P0" style="width:82px" oninput="markOptionsDirty()" title="留空自动辨识；填值锁定 P0 (W)">
            <button class="btn-ghost btn-mini" onclick="clearFixedP0()" title="清除固定 P0">×</button>
          </div>
          <div class="row" style="margin-bottom:6px;gap:4px">
            <label class="pill-check" title="联合搜索超电一阶低通 τ_lpf"><input type="checkbox" id="optLpf" checked onchange="markOptionsDirty()"><span>滤波 τ</span></label>
            <label class="pill-check" title="四象限均衡加权"><input type="checkbox" id="optBalanced" checked onchange="markOptionsDirty()"><span>均衡</span></label>
            <label class="pill-check" title="Huber 鲁棒权重抑制离群毛刺"><input type="checkbox" id="optHuber" checked onchange="markOptionsDirty()"><span>Huber</span></label>
          </div>
        </div>

        <div class="row">
          <button class="btn-ok" style="flex:1" id="btnPushPreview" onclick="pushPreviewToMcu()" title="仅写 preview_* 在线对比，不改动正式 QCP 常量">写入预览</button>
          <button onclick="copyMacros()">复制宏</button>
        </div>
        <pre class="code" id="macroBox"><span class="tok-cmt">// E2 离线拟合宏（须 E4 闭环验收）</span></pre>
        <div class="toast" id="fitToast"></div>
      </div>
    </section>

    <!-- 4. SYNC LOG -->
    <section class="sec" id="activityCard" data-sec="log" style="border-bottom:none">
      <div class="sec-hd" onclick="toggleSec('log')">
        <span class="sec-title"><span class="chev">▾</span>SYNC LOG</span>
        <span id="revBadge" class="tag" style="padding:0 4px">rev 0</span>
      </div>
      <div class="sec-bd" style="padding:4px 7px">
        <div id="activityLog" class="runs-list" style="max-height:145px"></div>
      </div>
    </section>
  </aside>
</div>

<!-- 底部状态栏（附紧凑推荐工况提示，不占用画布纵深） -->
<footer class="statusbar">
  <span class="sb-left">
    <span class="accent-pill">EMBERPROBE</span>
    <span id="sbLeft" class="sb-text">就绪</span>
    <button id="nextTagChip" class="sb-chip hidden" onclick="adoptSuggestedTag()" title="点击填入推荐工况标签"></button>
  </span>
  <span class="sb-right">
    <span style="color:var(--dim)" title="1-4 预设 · B 侧栏 · F 自动Y · R 复位 · Space 冻结 · 滚轮缩放 · Shift+滚轮缩放Y · 中键横移">1-4 预设 · B 侧栏 · 滚轮缩放 · 点击冻结</span>
    <span id="sbRight" class="sb-text">rev 0 · 0 包</span>
  </span>
</footer>

<!-- EmberProbe 两步写 RAM 确认弹窗 -->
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
const LAYOUT_KEY = "emberprobe_power_id_layout_v2";

const CH_COLORS = {
  cap: "#4ec9b0",
  pred: "#e07a2f",
  mech: "#569cd6",
  k1: "#d7ba7d",
  k2: "#c586c0",
  err: "#f48771"
};
const RUN_COLORS = ["#4ec9b0", "#e07a2f", "#569cd6", "#d7ba7d", "#c586c0", "#9cdcfe", "#f48771"];

const DEFAULT_LAYOUT = () => ({
  preset: "all",
  gridCols: "auto",
  visible: { wave: true, timing: true, cov: true, scatter: true },
  showResid: true,
  spans: { wave: true, timing: false, cov: false, scatter: true },
  order: ["wave", "timing", "cov", "scatter"],
  heights: { wave: 245, resid: 90, timing: 175, cov: 185, scatter: 205 },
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
      ...base,
      ...saved,
      visible: { ...base.visible, ...(saved.visible || {}) },
      spans: { ...base.spans, ...(saved.spans || {}) },
      heights: { ...base.heights, ...(saved.heights || {}) },
      folded: { ...base.folded, ...(saved.folded || {}) },
      order: Array.isArray(saved.order) && saved.order.length === 4 ? saved.order : base.order
    };
  } catch (_) {
    return base;
  }
}

const state = {
  live: null,
  lastMcuDecimation: null,
  runs: [],
  roles: {},
  fit: null,
  events: [],
  rev: -1,
  pollTimer: null,
  syncTimer: null,
  pendingWrite: null,
  timingMode: "delay",
  channels: { cap: true, pred: true, mech: true, k1: true, k2: false },
  optionsDirty: false,
  userPickedTag: false,
  suggestedTag: null,
  layout: loadLayout(),
  // EmberProbe 示波器 X/Y 缩放、平移、冻结状态
  scope: {
    tMin: 0, tMax: 1,
    yFullMin: 0, yFullMax: 100,
    viewMin: null, viewMax: null,
    yViewMin: null, yViewMax: null,
    fitY: true,
    frozen: false,
    hoverIdx: -1,
    dragging: false,
    dragMode: "xy",
    dragMoved: false,
    dragEl: null,
    dragStartX: 0, dragStartY: 0,
    dragStartMin: 0, dragStartMax: 0,
    dragStartYMin: 0, dragStartYMax: 0,
    pad: { l: 52, r: 12, t: 20, b: 20 },
    width: 600,
    height: 245
  },
  histBars: []
};

function saveLayout() {
  try { localStorage.setItem(LAYOUT_KEY, JSON.stringify(state.layout)); } catch (_) {}
}

function escapeHtml(s) {
  return String(s ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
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

/* ===== 窗口编排、自由缩放与布局持久化 ===== */
function applyLayoutToDOM(redraw = true) {
  const L = state.layout;
  const grid = document.getElementById("chartsGrid");

  // 网格列数
  grid.classList.remove("cols-auto", "cols-1", "cols-2");
  grid.classList.add("cols-" + (L.solo ? "1" : L.gridCols));
  document.querySelectorAll("[data-cols]").forEach(b => {
    b.classList.toggle("active", b.dataset.cols === L.gridCols);
  });

  // 预设按钮高亮
  document.querySelectorAll("[data-preset]").forEach(b => {
    b.classList.toggle("active", !L.solo && b.dataset.preset === L.preset);
  });

  // 顺序重排 + 显隐 + 跨列 + 独显按钮状态
  const ids = { wave: "panelWave", timing: "panelTiming", cov: "panelCov", scatter: "panelScatter" };
  let visibleCount = 0;
  L.order.forEach(k => {
    const el = document.getElementById(ids[k]);
    if (!el) return;
    grid.appendChild(el);
    const on = L.solo ? L.solo === k : !!L.visible[k];
    el.classList.toggle("hidden", !on);
    if (on) visibleCount++;
    const full = Boolean(L.solo === k || L.spans[k]);
    el.classList.toggle("span-2", full);
    const spanBtn = el.querySelector('[data-act="span"]');
    if (spanBtn) spanBtn.classList.toggle("active", full);
    const soloBtn = el.querySelector('[data-act="solo"]');
    if (soloBtn) soloBtn.classList.toggle("active", L.solo === k);
  });
  // 若仅剩 1 个可见窗口，自动撑满两列节约空间
  if (visibleCount === 1 && !L.solo) {
    L.order.forEach(k => {
      if (L.visible[k]) document.getElementById(ids[k])?.classList.add("span-2");
    });
  }

  // 顶部自由窗口多选胶囊
  document.querySelectorAll(".win-chip[data-win]").forEach(ch => {
    const w = ch.dataset.win;
    if (w === "resid") {
      ch.classList.toggle("on", !!L.showResid);
    } else {
      ch.classList.toggle("on", L.solo ? L.solo === w : !!L.visible[w]);
    }
  });
  document.getElementById("residBlock").classList.toggle("hidden", !L.showResid);

  // 右侧栏宽度与开关
  document.documentElement.style.setProperty("--inspector-w", Math.round(L.inspectorWidth) + "px");
  const pane = document.getElementById("inspectorPane");
  const sash = document.getElementById("inspectorSash");
  pane.classList.toggle("collapsed", !L.inspectorOpen);
  sash.classList.toggle("collapsed", !L.inspectorOpen);
  document.getElementById("btnToggleInspector").classList.toggle("active", !!L.inspectorOpen);

  // 折叠面板同步
  document.querySelectorAll(".sec[data-sec]").forEach(sec => {
    sec.classList.toggle("folded", !!L.folded[sec.dataset.sec]);
  });

  saveLayout();
  if (redraw) requestAnimationFrame(drawAll);
}

function applyPreset(preset) {
  const L = state.layout;
  L.solo = null;
  L.preset = preset;
  if (preset === "all") {
    L.visible = { wave: true, timing: true, cov: true, scatter: true };
    L.spans = { wave: true, timing: false, cov: false, scatter: true };
  } else if (preset === "wave") {
    L.visible = { wave: true, timing: false, cov: false, scatter: false };
    L.spans.wave = true;
  } else if (preset === "timing") {
    L.visible = { wave: false, timing: true, cov: false, scatter: false };
    L.spans.timing = true;
  } else if (preset === "fit") {
    L.visible = { wave: false, timing: false, cov: true, scatter: true };
    L.spans.cov = true;
    L.spans.scatter = true;
  }
  applyLayoutToDOM();
}

function toggleWindow(win) {
  const L = state.layout;
  if (L.solo) {
    if (L.solo === win) { L.solo = null; }
    else { L.solo = null; L.visible[win] = true; }
  } else {
    const next = !L.visible[win];
    const onCount = Object.values(L.visible).filter(Boolean).length;
    if (!next && onCount <= 1) return; // 至少保留 1 个窗口
    L.visible[win] = next;
  }
  L.preset = "custom";
  applyLayoutToDOM();
}

function toggleResidual() {
  state.layout.showResid = !state.layout.showResid;
  applyLayoutToDOM();
}

function togglePanelSpan(win) {
  state.layout.solo = null;
  state.layout.spans[win] = !state.layout.spans[win];
  state.layout.preset = "custom";
  applyLayoutToDOM();
}

function togglePanelSolo(win) {
  state.layout.solo = state.layout.solo === win ? null : win;
  applyLayoutToDOM();
}

function soloOrFocus(win) {
  if (!state.layout.visible[win] && !state.layout.solo) {
    state.layout.visible[win] = true;
    state.layout.preset = "custom";
    applyLayoutToDOM();
  } else if (state.layout.solo && state.layout.solo !== win) {
    state.layout.solo = win;
    applyLayoutToDOM();
  }
  const map = { wave: "panelWave", timing: "panelTiming", cov: "panelCov", scatter: "panelScatter" };
  document.getElementById(map[win])?.scrollIntoView({ behavior: "smooth", block: "nearest" });
}

function setGridCols(cols) {
  state.layout.solo = null;
  state.layout.gridCols = cols;
  applyLayoutToDOM();
}

function toggleInspector() {
  state.layout.inspectorOpen = !state.layout.inspectorOpen;
  applyLayoutToDOM();
}

function toggleSec(secName) {
  state.layout.folded[secName] = !state.layout.folded[secName];
  applyLayoutToDOM(false);
}

function resetLayout() {
  state.layout = DEFAULT_LAYOUT();
  applyLayoutToDOM();
  setStatusBar("已恢复默认窗口布局");
}

function initLayoutInteractions() {
  // 1) 右侧栏宽度拖拽
  const sash = document.getElementById("inspectorSash");
  let vDrag = false, vStartX = 0, vStartW = 316;
  sash.addEventListener("mousedown", (ev) => {
    vDrag = true; vStartX = ev.clientX; vStartW = state.layout.inspectorWidth;
    sash.classList.add("dragging");
    document.body.style.userSelect = "none";
  });
  sash.addEventListener("dblclick", () => {
    state.layout.inspectorWidth = 316;
    applyLayoutToDOM();
  });

  // 2) 各窗口底部高度拖拽 + 主波形/残差内分割条拖拽
  let hTarget = null, hStartY = 0, hStartH = 0, hStartR = 0, hHandle = null;
  document.querySelectorAll(".h-resize[data-resize]").forEach(el => {
    el.addEventListener("mousedown", (ev) => {
      ev.preventDefault();
      hTarget = el.dataset.resize;
      hStartY = ev.clientY;
      hStartH = state.layout.heights[hTarget] || 200;
      hHandle = el;
      el.classList.add("dragging");
      document.body.style.userSelect = "none";
    });
  });

  const residSash = document.getElementById("residSash");
  residSash.addEventListener("mousedown", (ev) => {
    ev.preventDefault();
    hTarget = "inner_resid";
    hStartY = ev.clientY;
    hStartH = state.layout.heights.wave;
    hStartR = state.layout.heights.resid;
    hHandle = residSash;
    residSash.classList.add("dragging");
    document.body.style.userSelect = "none";
  });

  window.addEventListener("mousemove", (ev) => {
    if (vDrag) {
      const dx = vStartX - ev.clientX;
      state.layout.inspectorWidth = Math.max(236, Math.min(540, vStartW + dx));
      document.documentElement.style.setProperty("--inspector-w", Math.round(state.layout.inspectorWidth) + "px");
      drawAll();
    } else if (hTarget) {
      const dy = ev.clientY - hStartY;
      if (hTarget === "inner_resid") {
        state.layout.heights.wave = Math.max(130, Math.min(560, hStartH + dy));
        state.layout.heights.resid = Math.max(58, Math.min(240, hStartR - dy));
        drawSeries();
      } else {
        const minH = hTarget === "wave" ? 140 : 120;
        const maxH = hTarget === "wave" ? 620 : 480;
        state.layout.heights[hTarget] = Math.max(minH, Math.min(maxH, hStartH + dy));
        drawAll();
      }
    }
  });

  window.addEventListener("mouseup", () => {
    if (vDrag) {
      vDrag = false;
      sash.classList.remove("dragging");
      document.body.style.userSelect = "";
      saveLayout();
    }
    if (hTarget) {
      hTarget = null;
      if (hHandle) { hHandle.classList.remove("dragging"); hHandle = null; }
      document.body.style.userSelect = "";
      saveLayout();
    }
  });

  // 3) 拖拽窗口标题栏自由重排顺序
  let dragWin = null;
  document.querySelectorAll(".plot-panel[data-win]").forEach(panel => {
    const hd = panel.querySelector(".plot-hd");
    const win = panel.dataset.win;
    hd.addEventListener("dragstart", (ev) => {
      if (ev.target.closest("button")) { ev.preventDefault(); return; }
      dragWin = win;
      panel.classList.add("dragging-src");
      ev.dataTransfer.effectAllowed = "move";
      ev.dataTransfer.setData("text/plain", win);
    });
    hd.addEventListener("dragend", () => {
      dragWin = null;
      document.querySelectorAll(".plot-panel").forEach(p => p.classList.remove("drag-over", "dragging-src"));
    });
    panel.addEventListener("dragover", (ev) => {
      if (!dragWin || dragWin === win) return;
      ev.preventDefault();
      panel.classList.add("drag-over");
    });
    panel.addEventListener("dragleave", () => panel.classList.remove("drag-over"));
    panel.addEventListener("drop", (ev) => {
      ev.preventDefault();
      panel.classList.remove("drag-over");
      if (!dragWin || dragWin === win) return;
      const ord = state.layout.order.slice();
      const from = ord.indexOf(dragWin), to = ord.indexOf(win);
      if (from >= 0 && to >= 0) {
        ord.splice(from, 1);
        ord.splice(to, 0, dragWin);
        state.layout.order = ord;
        applyLayoutToDOM();
      }
    });
  });
}

function setTimingMode(mode) {
  state.timingMode = mode;
  document.getElementById("btnCurveDelay").classList.toggle("active-ember", mode === "delay");
  document.getElementById("btnCurveLpf").classList.toggle("active-ember", mode === "lpf");
  drawDelayAndHist();
}

function syncChannelPills() {
  Object.keys(state.channels).forEach(k => {
    const pill = document.querySelector(`.ch-pill[data-ch="${k}"]`);
    if (pill) pill.classList.toggle("off", !state.channels[k]);
  });
}

function toggleChannel(ch) {
  state.channels[ch] = !state.channels[ch];
  syncChannelPills();
  drawSeries();
}

function soloChannel(ch) {
  const active = Object.keys(state.channels).filter(k => state.channels[k]);
  const isAlreadySolo = active.length === 1 && active[0] === ch;
  Object.keys(state.channels).forEach(k => {
    state.channels[k] = isAlreadySolo ? (k !== "k2") : (k === ch);
  });
  syncChannelPills();
  drawSeries();
}

function toggleFitY(forceVal) {
  state.scope.fitY = typeof forceVal === "boolean" ? forceVal : !state.scope.fitY;
  if (state.scope.fitY) {
    state.scope.yViewMin = null;
    state.scope.yViewMax = null;
  }
  document.getElementById("btnFitY").classList.toggle("active", state.scope.fitY);
  drawSeries();
}

function toggleFreeze(forceVal) {
  state.scope.frozen = typeof forceVal === "boolean" ? forceVal : !state.scope.frozen;
  const btn = document.getElementById("btnFreeze");
  btn.classList.toggle("active", state.scope.frozen);
  btn.textContent = state.scope.frozen ? "已冻结" : "冻结";
  drawSeries();
}

function resetZoom() {
  state.scope.viewMin = null;
  state.scope.viewMax = null;
  state.scope.yViewMin = null;
  state.scope.yViewMax = null;
  state.scope.hoverIdx = -1;
  toggleFitY(true);
  toggleFreeze(false);
  updateZoomBadge();
  drawSeries();
}

function updateZoomBadge() {
  const sc = state.scope;
  const el = document.getElementById("zoomBadge");
  const xZoom = sc.viewMin !== null && sc.viewMax !== null;
  const yZoom = !sc.fitY && sc.yViewMin !== null && sc.yViewMax !== null;
  if (!xZoom && !yZoom) {
    el.textContent = "全时域";
    el.className = "tag";
  } else {
    const parts = [];
    if (xZoom) parts.push(`${sc.viewMin.toFixed(2)}~${sc.viewMax.toFixed(2)}s`);
    if (yZoom) parts.push(`${sc.yViewMin.toFixed(0)}~${sc.yViewMax.toFixed(0)}W`);
    el.textContent = parts.join(" · ");
    el.className = "tag b-ember";
  }
}

async function api(path, opts = {}) {
  const r = await fetch(path, {
    headers: { "Content-Type": "application/json" },
    ...opts
  });
  const data = await r.json();
  if (!r.ok && !data.confirmationRequired) throw new Error(data.error || r.statusText);
  return data;
}

function setStage(id, level, text) {
  const el = document.getElementById(id);
  if (!el) return;
  const led = el.querySelector(".led");
  if (led) led.className = "led led-" + level;
  const val = el.querySelector(".stage-v");
  if (val) val.textContent = text;
}

function updatePipeline() {
  const L = state.live?.live;
  const C = state.live?.ctrl;
  if (L) {
    const f = Number(L.flags || 0);
    const motOk = (f & 1) !== 0;
    const capOk = (f & 2) !== 0 && (f & 4) !== 0;
    const abOn = (f & 8) !== 0;
    setStage("st1", motOk ? "ok" : "err", motOk ? `${L.motor_age_max_ms}ms · ${L.peak_temp_c}°C` : "离线");
    setStage("st2", capOk ? (abOn ? "ok" : "warn") : "err", capOk ? `${Number(L.cap_hz_est || 0).toFixed(0)}Hz · E${L.cap_energy}` : "离线");
    const stNames = ["IDLE", "ARM", "REC", "DONE"];
    const st = Number(L.state ?? C?.state ?? 0);
    const dec = Number(C?.decimation || 1);
    const stLevel = st === 2 ? "ember led-pulse" : (st === 3 ? "ok" : (st === 1 ? "warn" : "idle"));
    setStage("st3", stLevel, `${stNames[st] || st} ${Math.round(500 / dec)}Hz ${L.progress_pct || 0}%`);
    const cons = state.live.firmwareConsistency || "unknown";
    setStage("st4", cons === "mismatch" ? "err" : "ok", cons === "mismatch" ? "ELF 失配!" : cons);
  } else if (IS_STATIC) {
    setStage("st1", "ok", "离线");
    setStage("st2", "ok", "见直方图");
    setStage("st3", "ok", "已归档");
    setStage("st4", "ok", "HTML");
  }

  const F = state.fit;
  if (F) {
    setStage("st5", F.delay_identifiable ? "ok" : "warn", `${F.delay_ms >= 0 ? "+" : ""}${F.delay_ms}ms / τ${F.lpf_tau_ms}`);
    const condOk = F.cond_number !== null && F.cond_number < 30 && F.coverage.score_pct >= 85;
    setStage("st6", condOk ? "ok" : "warn", `K1=${F.k1.toFixed(2)} · ${F.coverage.score_pct}%`);
    const vm = F.val_metrics || F.train_metrics;
    const vOk = vm && vm.rmse_w < 12;
    setStage("st7", vOk ? "ok" : "warn", `${F.val_metrics ? "Val" : "Trn"} ${vm ? vm.rmse_w.toFixed(2) : "--"}W`);
  }
}

function updateDecimSyncHint() {
  const btn = document.getElementById("btnApplyDecim");
  if (!btn || state.lastMcuDecimation === null) return;
  const diff = Number(document.getElementById("selDecim").value) !== state.lastMcuDecimation;
  btn.classList.toggle("btn-dirty", diff);
  btn.textContent = diff ? "下发*" : "下发";
}

function renderLive() {
  const L = state.live?.live;
  const C = state.live?.ctrl;
  const badge = document.getElementById("elfBadge");
  if (!L) return;

  const cons = state.live.firmwareConsistency || "unknown";
  const isMismatch = cons === "mismatch";
  badge.className = "tag " + (isMismatch ? "b-err" : "b-ok");
  badge.innerHTML = `<span class="led ${isMismatch ? "led-err" : "led-ok"}"></span>${isMismatch ? "ELF 失配" : escapeHtml(cons)}`;

  document.getElementById("kpiPcap").innerHTML = `${Number(L.p_cap_w).toFixed(1)}<span class="wunit">W</span>`;
  document.getElementById("kpiPmod").innerHTML = `${Number(L.p_model_w).toFixed(1)}<span class="wunit">W</span>`;
  const err = Number(L.p_err_w);
  const errEl = document.getElementById("kpiPerr");
  errEl.innerHTML = `${err >= 0 ? "+" : ""}${err.toFixed(1)}<span class="wunit">W</span>`;
  errEl.style.color = Math.abs(err) < 8 ? "var(--ok)" : (Math.abs(err) < 20 ? "var(--warn)" : "var(--err)");
  document.getElementById("kpiHz").innerHTML = `${Number(L.cap_hz_est || 0).toFixed(1)}<span class="wunit">Hz</span>`;
  document.getElementById("kpiTemp").innerHTML = `${L.peak_temp_c}<span class="wunit">°C</span>`;

  const stNames = ["IDLE", "ARMED", "RECORDING", "DONE"];
  const st = Number(L.state ?? C?.state ?? 0);
  const cnt = Number(C?.count ?? 0);
  const pct = Number(L.progress_pct || 0);
  const stateCol = st === 2 ? "var(--ember-hi)" : (st === 3 ? "var(--ok)" : (st === 1 ? "var(--warn)" : "var(--muted)"));
  document.getElementById("kpiState").innerHTML = `<span style="color:${stateCol};font-weight:600">${stNames[st] || st}</span>`;

  const bar = document.getElementById("recProgress");
  bar.style.width = `${pct}%`;
  bar.classList.toggle("ok", st === 3 && cnt > 0);
  document.getElementById("gaugeLabel").textContent = `CCMRAM · #${C?.run_id ?? 0}`;
  document.getElementById("gaugePct").textContent = `${pct}% (${cnt}/1600)`;

  const mcuDec = C?.decimation ? Number(C.decimation) : null;
  if (mcuDec !== null && mcuDec !== state.lastMcuDecimation) {
    state.lastMcuDecimation = mcuDec;
    document.getElementById("selDecim").value = String(mcuDec);
  }
  updateDecimSyncHint();

  document.getElementById("btnPull")?.classList.toggle("btn-pulse", st === 3 && cnt > 0);
  document.getElementById("btnCmdStop")?.classList.toggle("btn-danger", st === 2);

  document.getElementById("liveSub").innerHTML =
    `Στ²=${Number(L.sum_tau_sq || 0).toFixed(2)} · Σω²=${Number(L.sum_w_sq || 0).toFixed(0)}<br>` +
    `预览 K1=${Number(C?.preview_k1 || 0).toFixed(3)} · K2=${Number(C?.preview_k2 || 0).toExponential(2)} · P0=${Number(C?.preview_p0 || 0).toFixed(2)}W`;

  const pollLed = document.getElementById("pollLed");
  if (pollLed) pollLed.className = "led led-ok" + (state.pollTimer ? " led-pulse" : "");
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
    badge.className = "tag b-warn";
    badge.innerHTML = `<span class="led led-warn"></span>未连接`;
    const pollLed = document.getElementById("pollLed");
    if (pollLed) pollLed.className = "led led-warn";
    setToast("liveToast", "读取失败: " + e.message, "err");
  }
}

function togglePoll() {
  if (state.pollTimer) { clearInterval(state.pollTimer); state.pollTimer = null; }
  const on = document.getElementById("chkPoll").checked;
  const pollLed = document.getElementById("pollLed");
  if (on) {
    const ms = Number(document.getElementById("selPollMs").value || 1200);
    pollLive();
    state.pollTimer = setInterval(pollLive, ms);
    if (pollLed) pollLed.className = "led led-ok led-pulse";
  } else if (pollLed) {
    pollLed.className = "led " + (state.live ? "led-ok" : "led-idle");
  }
}

function renderConfirmPlanTable(plan, assignments) {
  const wrap = document.getElementById("confirmTableWrap");
  const items = Array.isArray(plan?.writes) ? plan.writes : (Array.isArray(plan?.changes) ? plan.changes : null);
  const rows = items && items.length
    ? items.map(it => `<tr><td>${escapeHtml(it.variable || it.name || it.expression || "--")}</td><td style="color:var(--muted)">${escapeHtml(it.address || it.addr || "--")}</td><td>${escapeHtml(it.currentValue ?? it.oldValue ?? "--")}</td><td style="color:var(--ember-hi);font-weight:600">${escapeHtml(it.targetValue ?? it.newValue ?? it.value ?? "--")}</td></tr>`).join("")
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

function closeConfirm() {
  document.getElementById("confirmModal").style.display = "none";
  state.pendingWrite = null;
}

async function submitConfirm(remember) {
  if (!state.pendingWrite) return;
  const { assignments, label, confirmationId } = state.pendingWrite;
  closeConfirm();
  try {
    setToast("liveToast", "写入并回读中...", "info");
    await api("/api/write", { method: "POST", body: JSON.stringify({ assignments, label, actor: "UI", confirmationId, remember }) });
    setToast("liveToast", `已写入: ${label}`, "ok");
    setStatusBar(`RAM 已写入: ${label}`);
    setTimeout(pollLive, 250);
  } catch (e) {
    setToast("liveToast", "写入失败: " + e.message, "err");
  }
}

async function sendCmd(cmd) {
  const names = { 1: "录 P0 (START)", 2: "ARM 就绪", 3: "冻结 (STOP)" };
  try {
    const r = await writeVarsWithConfirm({ "chassis_power_id_ctrl.cmd": cmd }, names[cmd] || `cmd=${cmd}`);
    if (r) {
      setToast("liveToast", `已下发 ${names[cmd] || cmd}`, "ok");
      setStatusBar(`已下发: ${names[cmd] || cmd}`);
      setTimeout(pollLive, 250);
    }
  } catch (e) { setToast("liveToast", e.message, "err"); }
}

async function applyDecimation() {
  const d = Number(document.getElementById("selDecim").value);
  const hz = Math.round(500 / d);
  try {
    const r = await writeVarsWithConfirm({ "chassis_power_id_ctrl.decimation": d }, `采样率=${hz}Hz`);
    if (r) {
      state.lastMcuDecimation = d;
      updateDecimSyncHint();
      setToast("liveToast", `采样率已设 ${hz}Hz（下次生效）`, "ok");
      setTimeout(pollLive, 250);
    }
  } catch (e) { setToast("liveToast", e.message, "err"); }
}

async function addEmberWatches() {
  if (IS_STATIC) return;
  try {
    setToast("liveToast", "正在挂载实时曲线...", "info");
    await api("/api/watches", { method: "POST", body: "{}" });
    setToast("liveToast", "已挂载 5 路功率变量至 EmberProbe", "ok");
  } catch (e) { setToast("liveToast", "挂载失败: " + e.message, "err"); }
}

async function pullLog() {
  const tag = document.getElementById("selTag").value;
  const btn = document.getElementById("btnPull");
  const wrap = document.getElementById("pullProgWrap");
  const bar = document.getElementById("pullProgBar");
  btn.disabled = true;
  wrap.classList.remove("hidden");
  bar.style.width = "6%";
  setToast("liveToast", `拉取 ${tag} 中...`, "info");
  try {
    const start = await api("/api/pull", { method: "POST", body: JSON.stringify({ tag, auto_fit: true }) });
    const jobId = start.jobId;
    while (true) {
      await new Promise(r => setTimeout(r, 380));
      const st = await api(`/api/pull/${jobId}`);
      const pct = st.total > 0 ? Math.round((st.done / st.total) * 100) : 12;
      bar.style.width = Math.max(8, pct) + "%";
      setToast("liveToast", st.message || `拉取 ${pct}%`, "info");
      if (st.finished) {
        if (st.error) throw new Error(st.error);
        bar.style.width = "100%";
        state.userPickedTag = false;
        await syncFromServer(true);
        if (!st.fitted && state.runs.length) await runFit();
        setToast("liveToast", `已入库: ${st.file || tag}`, "ok");
        break;
      }
    }
  } catch (e) {
    setToast("liveToast", "拉取失败: " + e.message, "err");
  } finally {
    btn.disabled = false;
    setTimeout(() => wrap.classList.add("hidden"), 900);
  }
}

async function pushPreviewToMcu() {
  if (!state.fit) { setToast("fitToast", "请先拟合", "warn"); return; }
  const F = state.fit;
  try {
    const r = await writeVarsWithConfirm({
      "chassis_power_id_ctrl.preview_k1": Number(F.k1.toFixed(6)),
      "chassis_power_id_ctrl.preview_k2": Number(F.k2.toExponential(6)),
      "chassis_power_id_ctrl.preview_p0": Number(F.p_no_load_w.toFixed(4))
    }, `预览 K1=${F.k1.toFixed(3)} P0=${F.p_no_load_w.toFixed(2)}W`);
    if (r) {
      setToast("fitToast", "已写入 preview_*（不影响正式 QCP）", "ok");
      setTimeout(pollLive, 250);
    }
  } catch (e) { setToast("fitToast", "写入失败: " + e.message, "err"); }
}

function renderActivity() {
  const box = document.getElementById("activityLog");
  if (!box) return;
  document.getElementById("revBadge").textContent = `rev ${Math.max(0, state.rev)}`;
  const sbR = document.getElementById("sbRight");
  if (sbR) sbR.textContent = `rev ${Math.max(0, state.rev)} · ${state.runs.length} 包`;
  if (!state.events.length) {
    box.innerHTML = `<div class="run-meta" style="padding:3px">暂无记录</div>`;
    return;
  }
  const latest = state.events[state.events.length - 1];
  if (latest) setStatusBar(`[${latest.actor}] ${latest.msg}`);
  box.innerHTML = state.events.slice().reverse().map(ev => {
    const cls = ev.actor === "AI" ? "b-ember" : "b-ok";
    return `<div class="event-item"><span style="color:var(--dim)">${escapeHtml(ev.time)}</span> <span class="tag ${cls}" style="padding:0 4px;font-size:9.5px">${escapeHtml(ev.actor)}</span> ${escapeHtml(ev.msg)}</div>`;
  }).join("");
}

function syncOptionsFromServer(opts) {
  if (!opts || state.optionsDirty) return;
  if (opts.source) document.getElementById("optSource").value = String(opts.source);
  document.getElementById("optFixedP0").value = opts.fixed_p0 === null || opts.fixed_p0 === undefined ? "" : String(opts.fixed_p0);
  if (typeof opts.use_lpf === "boolean") document.getElementById("optLpf").checked = opts.use_lpf;
  if (typeof opts.balanced === "boolean") document.getElementById("optBalanced").checked = opts.balanced;
  if (typeof opts.huber === "boolean") document.getElementById("optHuber").checked = opts.huber;
}

function markOptionsDirty() {
  state.optionsDirty = true;
  const btn = document.getElementById("btnRunFit");
  if (btn) { btn.classList.add("btn-dirty"); btn.textContent = "拟合*"; }
}

function clearOptionsDirty() {
  state.optionsDirty = false;
  const btn = document.getElementById("btnRunFit");
  if (btn) { btn.classList.remove("btn-dirty"); btn.textContent = "拟合"; }
}

function clearFixedP0() {
  document.getElementById("optFixedP0").value = "";
  markOptionsDirty();
}

function useStaticP0(val) {
  document.getElementById("optFixedP0").value = Number(val).toFixed(3);
  markOptionsDirty();
  setToast("fitToast", `已填 P0=${Number(val).toFixed(3)}W，点「拟合*」生效`, "info");
}

function updateNextStepSuggestion() {
  const chip = document.getElementById("nextTagChip");
  if (!chip || IS_STATIC) return;
  let sug = null, label = "";
  if (!state.runs.length) {
    sug = "idle"; label = "下一步: 录 idle (P0)";
  } else if (state.fit && state.fit.coverage) {
    const q = state.fit.coverage.quadrants || {};
    const hasVal = state.runs.some(r => state.roles[r.name] === "val");
    if (q.static && !q.static.ok) { sug = "idle"; label = `缺静止 idle (${q.static.count}/${q.static.target})`; }
    else if (q.air_spin && !q.air_spin.ok) { sug = "air"; label = `缺空转 air (${q.air_spin.count}/${q.air_spin.target})`; }
    else if (q.high_torque && !q.high_torque.ok) { sug = "torque"; label = `缺大扭 torque (${q.high_torque.count}/${q.high_torque.target})`; }
    else if (q.dynamic && !q.dynamic.ok) { sug = "dyn_train"; label = `缺动态 dyn_train (${q.dynamic.count}/${q.dynamic.target})`; }
    else if (!hasVal) { sug = "dyn_val"; label = "建议补留出集 dyn_val"; }
  }
  state.suggestedTag = sug;
  if (sug) {
    chip.textContent = label + " ↗";
    chip.classList.remove("hidden");
    if (!state.userPickedTag) document.getElementById("selTag").value = sug;
  } else {
    chip.classList.add("hidden");
  }
}

function adoptSuggestedTag() {
  if (!state.suggestedTag) return;
  document.getElementById("selTag").value = state.suggestedTag;
  state.userPickedTag = false;
  setToast("liveToast", `已选标签: ${state.suggestedTag}`, "info");
}

async function onRoleChange(name, role) {
  state.roles[name] = role;
  renderRuns();
  await api("/api/roles", { method: "POST", body: JSON.stringify({ roles: state.roles, actor: "UI" }) });
  await runFit();
}

async function syncFromServer(force = false) {
  if (IS_STATIC) return;
  try {
    const st = await api("/api/state");
    if (force || st.rev !== state.rev) {
      state.rev = st.rev;
      state.runs = st.runs || [];
      if (st.roles && Object.keys(st.roles).length) state.roles = { ...state.roles, ...st.roles };
      state.events = st.events || [];
      syncOptionsFromServer(st.options);
      renderRuns();
      renderActivity();
      if (st.fit) { state.fit = st.fit; renderFit(); }
      else drawAll();
      updateNextStepSuggestion();
    }
  } catch (_) {}
}

function renderRuns() {
  const box = document.getElementById("runsList");
  let trN = 0, vaN = 0;
  state.runs.filter(r => !r.error).forEach(r => {
    const role = state.roles[r.name] || (r.name.includes("val") ? "val" : "train");
    state.roles[r.name] = role;
    if (role === "train") trN++;
    else if (role === "val") vaN++;
  });
  const cntBadge = document.getElementById("runsCountBadge");
  if (cntBadge) cntBadge.textContent = `${trN}训/${vaN}验`;

  if (!state.runs.length) {
    box.innerHTML = `<div class="run-meta" style="padding:4px">power_id_logs/ 暂无录包</div>`;
    return;
  }
  box.innerHTML = state.runs.map((r, i) => {
    const safeName = escapeHtml(r.name);
    if (r.error) {
      return `<div class="run-item"><div class="run-head"><span class="run-name" style="color:var(--err)">✕ ${safeName}</span><span class="tag b-err">损坏</span></div><div class="run-meta" style="color:var(--err)">${escapeHtml(r.error)}</div></div>`;
    }
    const role = state.roles[r.name] || (r.name.includes("val") ? "val" : "train");
    const col = RUN_COLORS[i % RUN_COLORS.length];
    const staticBtn = (r.static_p_mean !== null && r.static_p_mean !== undefined && !IS_STATIC)
      ? `<button class="btn-ghost btn-mini" style="color:var(--ok)" onclick="useStaticP0(${Number(r.static_p_mean).toFixed(4)})" title="填为固定 P0">P0=${Number(r.static_p_mean).toFixed(2)}W↗</button>`
      : (r.static_p_mean !== null && r.static_p_mean !== undefined ? `<span class="tag b-ok">${Number(r.static_p_mean).toFixed(2)}W</span>` : "");
    return `<div class="run-item ${role === "off" ? "is-off" : ""}">
      <div class="run-head">
        <span class="run-name" title="${safeName}"><span style="color:${col}">●</span>${safeName}</span>
        <select style="height:20px;padding:0 4px;font-size:10.5px" ${IS_STATIC ? "disabled" : ""} data-run="${safeName}" onchange="onRoleChange(this.dataset.run, this.value)">
          <option value="train" ${role === "train" ? "selected" : ""}>训练</option>
          <option value="val" ${role === "val" ? "selected" : ""}>验证</option>
          <option value="off" ${role === "off" ? "selected" : ""}>停用</option>
        </select>
      </div>
      <div class="run-actions">
        <span class="run-meta">${r.valid_count}/${r.count} · ${r.sample_hz}Hz(${r.duration_s}s) · ${r.cap_hz ? r.cap_hz.toFixed(0) + "Hz" : "-"} · ${r.temp_max_c ?? "-"}°C</span>
        ${staticBtn}
      </div>
    </div>`;
  }).join("");
}

async function refreshRuns() {
  if (IS_STATIC) return;
  try {
    const data = await api("/api/runs");
    state.runs = data.runs || [];
    renderRuns();
    updateNextStepSuggestion();
    setToast("fitToast", `已扫描 ${state.runs.length} 个录包`, "ok");
  } catch (e) { setToast("fitToast", "扫描失败: " + e.message, "err"); }
}

async function runFit() {
  if (IS_STATIC) return;
  const train = state.runs.filter(r => !r.error && (state.roles[r.name] || "train") === "train").map(r => r.name);
  const val = state.runs.filter(r => !r.error && state.roles[r.name] === "val").map(r => r.name);
  if (!train.length) { setToast("fitToast", "至少需 1 个训练录包", "warn"); return; }
  const fixedVal = document.getElementById("optFixedP0").value.trim();
  const payload = {
    train, val, actor: "UI",
    source: document.getElementById("optSource").value,
    fixed_p0: fixedVal === "" ? null : Number(fixedVal),
    use_lpf: document.getElementById("optLpf").checked,
    balanced: document.getElementById("optBalanced").checked,
    huber: document.getElementById("optHuber").checked
  };
  try {
    setToast("fitToast", "拟合中...", "info");
    state.fit = await api("/api/fit", { method: "POST", body: JSON.stringify(payload) });
    clearOptionsDirty();
    resetZoom();
    renderFit();
    updateNextStepSuggestion();
    const vm = state.fit.val_metrics || state.fit.train_metrics;
    setToast("fitToast", `完成 · Δt=${state.fit.delay_ms >= 0 ? "+" : ""}${state.fit.delay_ms}ms · RMSE=${vm.rmse_w.toFixed(2)}W`, "ok");
  } catch (e) { setToast("fitToast", "拟合失败: " + e.message, "err"); }
}

function highlightMacros(raw) {
  return escapeHtml(raw).split("\n").map(line =>
    line.replace(/^(\s*#define)(\s+)([A-Z0-9_]+)(\s+)(.+)$/,
      '<span class="tok-pp">$1</span>$2<span class="tok-id">$3</span>$4<span class="tok-num">$5</span>')
  ).join("\n");
}

function copyMacros() {
  if (!state.fit) { setToast("fitToast", "暂无宏可复制", "warn"); return; }
  const txt = state.fit.macros;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(txt).then(
      () => setToast("fitToast", "已复制 C 宏", "ok"),
      () => fallbackCopy(txt)
    );
  } else fallbackCopy(txt);
}

function fallbackCopy(txt) {
  const ta = document.createElement("textarea");
  ta.value = txt; ta.style.position = "fixed"; ta.style.opacity = "0";
  document.body.appendChild(ta); ta.select();
  try { document.execCommand("copy"); setToast("fitToast", "已复制 C 宏", "ok"); }
  catch (_) { setToast("fitToast", "请手动选中复制（已同步 DASHBOARD.md）", "warn"); }
  document.body.removeChild(ta);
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

  document.getElementById("outK1").textContent = Number(F.k1).toFixed(4);
  document.getElementById("outK2").textContent = Number(F.k2).toExponential(2);
  document.getElementById("outP0").textContent = Number(F.p_no_load_w).toFixed(2);

  const condEl = document.getElementById("diagCond");
  condEl.textContent = `cond ${F.cond_number ?? "∞"}`;
  condEl.className = "tag " + (F.cond_number !== null && F.cond_number < 30 ? "b-ok" : "b-warn");

  const corrVal = Number(F.corr_tau_w || 0);
  const corrEl = document.getElementById("diagCorr");
  corrEl.textContent = `corr ${corrVal >= 0 ? "+" : ""}${corrVal.toFixed(2)}`;
  corrEl.className = "tag " + (Math.abs(corrVal) < 0.85 ? "b-ok" : "b-warn");

  const srcEl = document.getElementById("diagSrc");
  srcEl.textContent = `${F.source}${F.fixed_p0 ? "·锁P0" : ""}`;
  srcEl.className = "tag b-info";

  document.getElementById("macroBox").innerHTML = highlightMacros(F.macros);

  const hasLpf = Array.isArray(F.lpf_curve) && F.lpf_curve.length >= 2;
  document.getElementById("btnCurveLpf").disabled = !hasLpf;
  if (!hasLpf && state.timingMode === "lpf") setTimingMode("delay");

  const ds = document.getElementById("delaySummary");
  ds.textContent = `Δt ${F.delay_ms >= 0 ? "+" : ""}${F.delay_ms}ms · τ ${F.lpf_tau_ms}ms`;
  ds.className = "tag " + (F.delay_identifiable ? "b-ok" : "b-warn");

  const cov = F.coverage;
  const cb = document.getElementById("covBadge");
  cb.textContent = `${cov.score_pct}% · cond ${F.cond_number ?? "∞"}`;
  cb.className = "tag " + (cov.score_pct >= 85 && (F.cond_number || 999) < 30 ? "b-ok" : "b-warn");

  document.getElementById("covGrid").innerHTML = Object.values(cov.quadrants).map(q => {
    const ratio = Math.min(100, Math.round((q.count / Math.max(1, q.target)) * 100));
    return `<div class="cov-item">
      <div class="cov-item-top">
        <span>${escapeHtml(q.label)}</span>
        <span class="tag ${q.ok ? "b-ok" : "b-warn"}" style="padding:0 4px">${q.count}/${q.target}</span>
      </div>
      <div class="cov-bar ${q.ok ? "ok" : ""}"><i style="width:${ratio}%"></i></div>
    </div>`;
  }).join("");
  document.getElementById("covAdvice").innerHTML = cov.advice.map(a => `<li>${escapeHtml(a)}</li>`).join("");

  const refM = F.val_metrics || F.train_metrics;
  const mb = document.getElementById("marginBadge");
  if (refM && refM.margin_p95) {
    mb.textContent = `MARGIN ≈ ${Math.max(1.05, refM.margin_p95).toFixed(2)} (P99 ${refM.margin_p99.toFixed(2)})`;
    mb.className = "tag b-ok";
  } else {
    mb.textContent = "裕量待补高功率样本";
    mb.className = "tag b-warn";
  }

  document.getElementById("residSummary").textContent = refM
    ? `${F.val_metrics ? "Val" : "Trn"} RMSE ${refM.rmse_w.toFixed(2)}W · P95 ${refM.p95_abs_w.toFixed(2)}W`
    : "RMSE --";

  const rows = [
    ["Train", F.train_metrics, "var(--info)"],
    ["Val", F.val_metrics, "var(--ok)"],
    ["Regen", F.regen_metrics, "var(--warn)"]
  ].filter(x => x[1]);

  document.querySelector("#metricsTable tbody").innerHTML = rows.map(([lbl, m, col]) => {
    const rmseCol = lbl === "Regen" ? "var(--warn)" : (m.rmse_w < 8 ? "var(--ok)" : (m.rmse_w < 15 ? "var(--warn)" : "var(--err)"));
    const biasCol = Math.abs(m.bias_w) < 3 ? "var(--ok)" : (m.bias_w > 5 ? "var(--err)" : "var(--warn)");
    return `<tr>
      <td><span style="color:${col};margin-right:4px">●</span>${lbl}</td>
      <td>${m.n_samples} <span style="color:var(--muted)">(${m.n_eff})</span></td>
      <td style="color:${biasCol}">${m.bias_w >= 0 ? "+" : ""}${m.bias_w.toFixed(2)}W</td>
      <td style="color:${rmseCol};font-weight:700">${m.rmse_w.toFixed(2)}W</td>
      <td>${m.mae_w.toFixed(2)}W</td>
      <td>${m.p95_abs_w.toFixed(2)}W</td>
      <td>${m.p95_under_w >= 0 ? "+" : ""}${m.p95_under_w.toFixed(1)} / ${m.p99_under_w >= 0 ? "+" : ""}${m.p99_under_w.toFixed(1)}W</td>
      <td>${m.margin_p95 ? m.margin_p95.toFixed(3) + " / " + m.margin_p99.toFixed(3) : "n/a"}</td>
    </tr>`;
  }).join("");

  updatePipeline();
  drawAll();
}

/* ===== EmberProbe 示波器 Canvas 渲染引擎 ===== */
function prepCanvas(id, logicalH) {
  const cv = document.getElementById(id);
  const dpr = Math.min(2.5, window.devicePixelRatio || 1);
  const w = Math.max(200, Math.floor(cv.parentElement?.clientWidth || cv.clientWidth || 560));
  const h = Math.max(56, Math.round(logicalH));
  cv.style.width = w + "px";
  cv.style.height = h + "px";
  const bw = Math.round(w * dpr);
  const bh = Math.round(h * dpr);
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
  ctx.textAlign = "center";
  ctx.fillStyle = "#8e8e93";
  ctx.font = "600 11.5px -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif";
  ctx.fillText(title, w / 2, h / 2 - 4);
  if (sub) {
    ctx.fillStyle = "#68686d";
    ctx.font = "10.5px Consolas, monospace";
    ctx.fillText(sub, w / 2, h / 2 + 13);
  }
  ctx.textAlign = "left";
}

function drawGrid(ctx, pad, w, h, xMin, xMax, yMin, yMax, xUnit, yUnit, yTicks = 4, xTicks = 5) {
  const pw = Math.max(10, w - pad.l - pad.r);
  const ph = Math.max(10, h - pad.t - pad.b);
  const sx = v => pad.l + ((v - xMin) / Math.max(1e-9, xMax - xMin)) * pw;
  const sy = v => pad.t + (1 - (v - yMin) / Math.max(1e-9, yMax - yMin)) * ph;

  ctx.font = "10px Consolas, monospace";
  ctx.lineWidth = 1;

  for (let i = 0; i <= yTicks; i++) {
    const y = Math.round(pad.t + ph * (i / yTicks)) + 0.5;
    ctx.strokeStyle = (i === 0 || i === yTicks) ? "#2d2d30" : "#222224";
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
    const v = yMax - (yMax - yMin) * (i / yTicks);
    const span = Math.abs(yMax - yMin);
    ctx.fillStyle = "#8e8e93";
    ctx.textAlign = "right";
    ctx.fillText(v.toFixed(span < 3 ? 2 : (span < 25 ? 1 : 0)) + yUnit, pad.l - 5, y + 3);
  }

  ctx.textAlign = "center";
  for (let i = 0; i <= xTicks; i++) {
    const x = Math.round(pad.l + pw * (i / xTicks)) + 0.5;
    ctx.strokeStyle = (i === 0 || i === xTicks) ? "#2d2d30" : "#222224";
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
    const v = xMin + (xMax - xMin) * (i / xTicks);
    const span = Math.abs(xMax - xMin);
    ctx.fillStyle = "#8e8e93";
    ctx.fillText(v.toFixed(span < 5 ? 2 : (span < 40 ? 1 : 0)) + xUnit, x, h - 5);
  }
  ctx.textAlign = "left";

  if (yMin < 0 && yMax > 0) {
    const y0 = Math.round(sy(0)) + 0.5;
    ctx.strokeStyle = "#424246";
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(pad.l, y0); ctx.lineTo(w - pad.r, y0); ctx.stroke();
    ctx.setLineDash([]);
  }
  return { sx, sy, pw, ph };
}

function updateCursorHud(idx, cursorPx, canvasW) {
  const F = state.fit;
  const hud = document.getElementById("scopeHud");
  const setTxt = (id, v) => {
    const el = document.getElementById(id);
    if (!el) return;
    el.textContent = (v === null || v === undefined || Number.isNaN(Number(v))) ? "--" : Number(v).toFixed(1) + "W";
  };
  if (!F || idx < 0 || !F.series || F.series.t[idx] === null || F.series.t[idx] === undefined) {
    document.getElementById("cursorTimeBadge").textContent = "t=--";
    document.getElementById("cursorTimeBadge").className = "tag";
    setTxt("cvValCap", null); setTxt("cvValPred", null); setTxt("cvValMech", null);
    setTxt("cvValK1", null); setTxt("cvValK2", null);
    document.getElementById("cvValErr").textContent = "--";
    if (hud) hud.style.display = "none";
    return;
  }

  const S = F.series;
  const tb = document.getElementById("cursorTimeBadge");
  tb.textContent = `${state.scope.frozen ? "❄ " : ""}t=${S.t[idx].toFixed(3)}s`;
  tb.className = "tag " + (state.scope.frozen ? "b-ember" : "b-ok");
  setTxt("cvValCap", S.p_cap[idx]);
  setTxt("cvValPred", S.p_pred[idx]);
  setTxt("cvValMech", S.p_mech[idx]);
  setTxt("cvValK1", S.p_k1[idx]);
  setTxt("cvValK2", S.p_k2[idx]);

  const ev = S.p_err[idx];
  const errEl = document.getElementById("cvValErr");
  if (errEl && ev !== null && ev !== undefined) {
    errEl.textContent = `${ev >= 0 ? "+" : ""}${Number(ev).toFixed(1)}W`;
    errEl.style.color = Math.abs(ev) < 8 ? "var(--ok)" : (Math.abs(ev) < 18 ? "var(--warn)" : "var(--err)");
  }

  if (hud && cursorPx !== null) {
    const rows = [
      ["cap", "P_cap", S.p_cap[idx], CH_COLORS.cap],
      ["pred", "P_pred", S.p_pred[idx], CH_COLORS.pred],
      ["mech", "Στω", S.p_mech[idx], CH_COLORS.mech],
      ["k1", "k1·Στ²", S.p_k1[idx], CH_COLORS.k1],
      ["k2", "k2·Σω²", S.p_k2[idx], CH_COLORS.k2]
    ].filter(([k, , v]) => state.channels[k] && v !== null && v !== undefined);

    const errRow = (ev !== null && ev !== undefined)
      ? `<div class="hud-row" style="border-top:1px solid var(--border-subtle);margin-top:2px;padding-top:2px"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.err}"></span>P_err</span><span class="hud-v" style="color:${Math.abs(ev) < 8 ? "var(--ok)" : "var(--err)"}">${ev >= 0 ? "+" : ""}${Number(ev).toFixed(1)} W</span></div>`
      : "";

    hud.innerHTML = `<div class="hud-hd"><span>t = ${S.t[idx].toFixed(3)} s</span><span style="color:${state.scope.frozen ? "var(--ember-hi)" : "var(--muted)"}">${state.scope.frozen ? "FROZEN" : (S.regen[idx] ? "REGEN" : "DRIVE")}</span></div>` +
      rows.map(([, name, val, col]) => `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${col}"></span>${name}</span><span class="hud-v">${Number(val).toFixed(1)} W</span></div>`).join("") +
      errRow;
    hud.classList.toggle("frozen", state.scope.frozen);
    hud.style.display = "block";
    const hudW = hud.offsetWidth || 142;
    const placeLeft = cursorPx + 14 + hudW > canvasW - 10;
    hud.style.left = Math.max(8, placeLeft ? (cursorPx - hudW - 12) : (cursorPx + 12)) + "px";
  }
}

function drawSeries() {
  if (document.getElementById("panelWave").classList.contains("hidden")) return;
  const mainH = state.layout.solo === "wave"
    ? Math.max(state.layout.heights.wave, Math.floor((window.innerHeight - (state.layout.showResid ? 305 : 195))))
    : state.layout.heights.wave;
  const resH = state.layout.heights.resid;
  const main = prepCanvas("cvSeries", mainH);
  const showResid = !!state.layout.showResid;
  const res = showResid ? prepCanvas("cvResid", resH) : null;

  const F = state.fit;
  if (!F || !F.series || !F.series.t.length) {
    drawEmptyState(main.ctx, main.w, main.h, "NO SIGNAL", "录制并拉取录包后展示功率分解波形");
    if (res) drawEmptyState(res.ctx, res.w, res.h, "NO RESIDUAL", "");
    updateCursorHud(-1, null, main.w);
    return;
  }

  const S = F.series;
  const validT = S.t.filter(v => v !== null);
  if (!validT.length) {
    drawEmptyState(main.ctx, main.w, main.h, "NO VALID SAMPLES", "");
    updateCursorHud(-1, null, main.w);
    return;
  }

  const fullMin = Math.min(...validT);
  const fullMax = Math.max(...validT, fullMin + 0.1);
  state.scope.tMin = fullMin;
  state.scope.tMax = fullMax;
  state.scope.width = main.w;
  state.scope.height = main.h;

  const tMin = state.scope.viewMin !== null ? state.scope.viewMin : fullMin;
  const tMax = state.scope.viewMax !== null ? state.scope.viewMax : fullMax;

  const yPool = [];
  for (let i = 0; i < S.t.length; i++) {
    const tv = S.t[i];
    if (tv === null) continue;
    if (state.scope.fitY && (tv < tMin || tv > tMax)) continue;
    if (state.channels.cap && S.p_cap[i] !== null) yPool.push(S.p_cap[i]);
    if (state.channels.pred && S.p_pred[i] !== null) yPool.push(S.p_pred[i]);
    if (state.channels.mech && S.p_mech[i] !== null) yPool.push(S.p_mech[i]);
    if (state.channels.k1 && S.p_k1[i] !== null) yPool.push(S.p_k1[i]);
    if (state.channels.k2 && S.p_k2[i] !== null) yPool.push(S.p_k2[i]);
  }
  const fbPool = yPool.length ? yPool : S.p_cap.filter(v => v !== null);
  const rawLo = Math.min(0, ...fbPool);
  const rawHi = Math.max(30, ...fbPool);
  const yPad = Math.max(8, (rawHi - rawLo) * 0.08);
  state.scope.yFullMin = rawLo - yPad;
  state.scope.yFullMax = rawHi + yPad;

  const yMin = (!state.scope.fitY && state.scope.yViewMin !== null) ? state.scope.yViewMin : state.scope.yFullMin;
  const yMax = (!state.scope.fitY && state.scope.yViewMax !== null) ? state.scope.yViewMax : state.scope.yFullMax;
  updateZoomBadge();

  const pad = state.scope.pad;
  const ctx = main.ctx;
  const { sx, sy, pw, ph } = drawGrid(ctx, pad, main.w, main.h, tMin, tMax, yMin, yMax, "s", "W", 4, 6);

  ctx.save();
  ctx.beginPath(); ctx.rect(pad.l, pad.t, pw, ph); ctx.clip();

  // 制动区阴影
  ctx.fillStyle = "rgba(215, 186, 125, 0.11)";
  for (let i = 0; i < S.t.length - 1; i++) {
    if (S.regen[i] && S.t[i] !== null && S.t[i + 1] !== null) {
      if (S.t[i + 1] < tMin || S.t[i] > tMax) continue;
      const x1 = sx(S.t[i]), x2 = sx(S.t[i + 1]);
      ctx.fillRect(x1, pad.t, Math.max(1.5, x2 - x1), ph);
    }
  }

  for (const m of (S.marks || [])) {
    const x = sx(m.t_start);
    if (x >= pad.l && x <= main.w - pad.r) {
      ctx.strokeStyle = m.role === "val" ? "rgba(78,201,176,0.34)" : "rgba(142,142,147,0.26)";
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  const plotLine = (arr, color, width, dash = []) => {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
    ctx.lineJoin = "round";
    ctx.beginPath();
    let pen = false;
    for (let i = 0; i < S.t.length; i++) {
      const tv = S.t[i], yv = arr[i];
      if (tv === null || yv === null) { pen = false; continue; }
      if (tv < tMin - 0.5 || tv > tMax + 0.5) { pen = false; continue; }
      const x = sx(tv), y = sy(yv);
      if (!pen) { ctx.moveTo(x, y); pen = true; } else ctx.lineTo(x, y);
    }
    ctx.stroke(); ctx.setLineDash([]);
  };

  if (state.channels.mech) plotLine(S.p_mech, CH_COLORS.mech, 1.15);
  if (state.channels.k1) plotLine(S.p_k1, CH_COLORS.k1, 1.15);
  if (state.channels.k2) plotLine(S.p_k2, CH_COLORS.k2, 1.15);
  if (state.channels.cap) plotLine(S.p_cap, CH_COLORS.cap, 1.75);
  if (state.channels.pred) plotLine(S.p_pred, CH_COLORS.pred, 1.65, [5, 3]);

  const hi = state.scope.hoverIdx;
  let cursorPx = null;
  if (hi >= 0 && S.t[hi] !== null && S.t[hi] >= tMin && S.t[hi] <= tMax) {
    cursorPx = sx(S.t[hi]);
    ctx.strokeStyle = state.scope.frozen ? "rgba(224,122,47,0.85)" : "rgba(236,236,236,0.42)";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(cursorPx, pad.t); ctx.lineTo(cursorPx, pad.t + ph); ctx.stroke();
    const dot = (on, arr, col) => {
      if (!on || arr[hi] === null) return;
      ctx.fillStyle = col;
      ctx.beginPath(); ctx.arc(cursorPx, sy(arr[hi]), 3.2, 0, Math.PI * 2); ctx.fill();
      ctx.strokeStyle = "#141415"; ctx.lineWidth = 1.2; ctx.stroke();
    };
    dot(state.channels.mech, S.p_mech, CH_COLORS.mech);
    dot(state.channels.k1, S.p_k1, CH_COLORS.k1);
    dot(state.channels.k2, S.p_k2, CH_COLORS.k2);
    dot(state.channels.cap, S.p_cap, CH_COLORS.cap);
    dot(state.channels.pred, S.p_pred, CH_COLORS.pred);
  }
  ctx.restore();

  // 顶部录包区段标签条（独立位于 pad.t 上方，永不遮挡曲线）
  ctx.font = "9.8px Consolas, monospace";
  for (const m of (S.marks || [])) {
    const x0 = Math.max(pad.l, sx(m.t_start));
    const x1 = Math.min(main.w - pad.r, sx(m.t_end));
    if (x1 - x0 < 30) continue;
    const isVal = m.role === "val";
    ctx.fillStyle = isVal ? "rgba(78,201,176,0.14)" : "rgba(86,156,214,0.11)";
    ctx.fillRect(x0 + 1, 3, x1 - x0 - 2, 13);
    ctx.fillStyle = isVal ? CH_COLORS.cap : "#9e9ea3";
    ctx.save();
    ctx.beginPath(); ctx.rect(x0 + 3, 2, x1 - x0 - 6, 15); ctx.clip();
    ctx.fillText(`${m.name} [${isVal ? "VAL" : "TRN"}]`, x0 + 5, 12.5);
    ctx.restore();
  }

  // 同步残差子图
  if (res) {
    const rPad = { l: 52, r: 12, t: 8, b: 18 };
    const visErrs = [];
    for (let i = 0; i < S.t.length; i++) {
      const tv = S.t[i], ev = S.p_err[i];
      if (tv === null || ev === null) continue;
      if (state.scope.fitY && (tv < tMin || tv > tMax)) continue;
      visErrs.push(Math.abs(ev));
    }
    const eLim = Math.max(12, Math.min(90, Math.ceil((visErrs.length ? Math.max(...visErrs) : 20) / 5) * 5));
    const rg = drawGrid(res.ctx, rPad, res.w, res.h, tMin, tMax, -eLim, eLim, "s", "W", 2, 6);

    res.ctx.save();
    res.ctx.beginPath(); res.ctx.rect(rPad.l, rPad.t, rg.pw, rg.ph); res.ctx.clip();
    const refM = F.val_metrics || F.train_metrics;
    if (refM && refM.rmse_w > 0) {
      const band = Math.min(eLim, refM.rmse_w);
      res.ctx.fillStyle = "rgba(78, 201, 176, 0.08)";
      res.ctx.fillRect(rPad.l, rg.sy(band), rg.pw, rg.sy(-band) - rg.sy(band));
    }
    res.ctx.strokeStyle = CH_COLORS.err; res.ctx.lineWidth = 1.2; res.ctx.beginPath();
    let pen = false;
    for (let i = 0; i < S.t.length; i++) {
      const tv = S.t[i], ev = S.p_err[i];
      if (tv === null || ev === null) { pen = false; continue; }
      if (tv < tMin - 0.5 || tv > tMax + 0.5) { pen = false; continue; }
      const x = rg.sx(tv), y = rg.sy(Math.max(-eLim, Math.min(eLim, ev)));
      if (!pen) { res.ctx.moveTo(x, y); pen = true; } else res.ctx.lineTo(x, y);
    }
    res.ctx.stroke();

    if (cursorPx !== null) {
      res.ctx.strokeStyle = state.scope.frozen ? "rgba(224,122,47,0.85)" : "rgba(236,236,236,0.42)";
      res.ctx.beginPath(); res.ctx.moveTo(cursorPx, rPad.t); res.ctx.lineTo(cursorPx, rPad.t + rg.ph); res.ctx.stroke();
      if (S.p_err[hi] !== null) {
        res.ctx.fillStyle = CH_COLORS.err;
        res.ctx.beginPath(); res.ctx.arc(cursorPx, rg.sy(Math.max(-eLim, Math.min(eLim, S.p_err[hi]))), 2.8, 0, Math.PI * 2); res.ctx.fill();
      }
    }
    res.ctx.restore();
  }

  updateCursorHud(hi, cursorPx, main.w);
}

function findNearestTimeIndex(tGuess) {
  const S = state.fit?.series;
  if (!S || !S.t.length) return -1;
  let bestI = -1, bestD = 1e9;
  for (let i = 0; i < S.t.length; i++) {
    if (S.t[i] === null) continue;
    const d = Math.abs(S.t[i] - tGuess);
    if (d < bestD) { bestD = d; bestI = i; }
  }
  return bestI;
}

function bindScopeGlobalDrag() {
  window.addEventListener("mousemove", (ev) => {
    const sc = state.scope;
    if (!sc.dragging) return;
    const dx = ev.clientX - sc.dragStartX;
    const dy = ev.clientY - sc.dragStartY;
    if (Math.abs(dx) > 4 || Math.abs(dy) > 4) sc.dragMoved = true;
    if (!sc.dragMoved) return;
    if (sc.dragEl) sc.dragEl.classList.add("scope-dragging");

    // X 轴平移
    if (sc.viewMin !== null && sc.viewMax !== null) {
      const span = sc.dragStartMax - sc.dragStartMin;
      const pw = Math.max(80, sc.width - sc.pad.l - sc.pad.r);
      let nMin = sc.dragStartMin - (dx / pw) * span;
      let nMax = nMin + span;
      if (nMin < sc.tMin) { nMin = sc.tMin; nMax = nMin + span; }
      if (nMax > sc.tMax) { nMax = sc.tMax; nMin = nMax - span; }
      sc.viewMin = nMin; sc.viewMax = nMax;
    }

    // Y 轴平移（EmberProbe 风格：左键可双向平移，中键仅平移时间轴）
    if (sc.dragMode === "xy" && Math.abs(dy) > 4 && sc.dragEl?.id === "cvSeries") {
      if (sc.fitY) {
        sc.fitY = false;
        document.getElementById("btnFitY").classList.remove("active");
      }
      const ySpan = sc.dragStartYMax - sc.dragStartYMin;
      const ph = Math.max(60, sc.height - sc.pad.t - sc.pad.b);
      const dY = (dy / ph) * ySpan;
      sc.yViewMin = sc.dragStartYMin + dY;
      sc.yViewMax = sc.dragStartYMax + dY;
    }
    drawSeries();
  });

  window.addEventListener("mouseup", () => {
    if (!state.scope.dragging) return;
    state.scope.dragging = false;
    if (state.scope.dragEl) {
      state.scope.dragEl.classList.remove("scope-dragging");
      state.scope.dragEl = null;
    }
  });
}

function bindScopeInteractions(canvasId) {
  const cv = document.getElementById(canvasId);
  if (!cv) return;

  const clientPos = (ev) => {
    const rect = cv.getBoundingClientRect();
    const mx = ev.clientX - rect.left;
    const my = ev.clientY - rect.top;
    const sc = state.scope;
    const tMin = sc.viewMin !== null ? sc.viewMin : sc.tMin;
    const tMax = sc.viewMax !== null ? sc.viewMax : sc.tMax;
    const fracX = Math.max(0, Math.min(1, (mx - sc.pad.l) / Math.max(1, rect.width - sc.pad.l - sc.pad.r)));
    const fracY = Math.max(0, Math.min(1, (my - sc.pad.t) / Math.max(1, rect.height - sc.pad.t - sc.pad.b)));
    return { t: tMin + fracX * (tMax - tMin), fracX, fracY, mx };
  };

  cv.addEventListener("wheel", (ev) => {
    if (!state.fit?.series?.t?.length) return;
    ev.preventDefault();
    const sc = state.scope;
    const pos = clientPos(ev);
    const factor = ev.deltaY < 0 ? 0.78 : 1.28;

    // Shift + 滚轮 或 在 Y 轴刻度区滚轮 -> 缩放 Y 轴（EmberProbe 交互习惯）
    if (canvasId === "cvSeries" && (ev.shiftKey || pos.mx < sc.pad.l)) {
      if (sc.fitY) {
        sc.fitY = false;
        sc.yViewMin = sc.yFullMin;
        sc.yViewMax = sc.yFullMax;
        document.getElementById("btnFitY").classList.remove("active");
      }
      const curMin = sc.yViewMin ?? sc.yFullMin;
      const curMax = sc.yViewMax ?? sc.yFullMax;
      const curSpan = Math.max(5, curMax - curMin);
      const yAnchor = curMax - pos.fracY * curSpan;
      const nextSpan = Math.max(8, Math.min(2000, curSpan * factor));
      sc.yViewMax = yAnchor + pos.fracY * nextSpan;
      sc.yViewMin = sc.yViewMax - nextSpan;
      drawSeries();
      return;
    }

    const curMin = sc.viewMin !== null ? sc.viewMin : sc.tMin;
    const curMax = sc.viewMax !== null ? sc.viewMax : sc.tMax;
    const fullSpan = Math.max(0.1, sc.tMax - sc.tMin);
    const nextSpan = Math.max(Math.min(0.12, fullSpan), Math.min(fullSpan, (curMax - curMin) * factor));
    if (nextSpan >= fullSpan * 0.995) {
      sc.viewMin = null; sc.viewMax = null;
    } else {
      let nMin = pos.t - pos.fracX * nextSpan;
      let nMax = nMin + nextSpan;
      if (nMin < sc.tMin) { nMin = sc.tMin; nMax = nMin + nextSpan; }
      if (nMax > sc.tMax) { nMax = sc.tMax; nMin = nMax - nextSpan; }
      sc.viewMin = nMin; sc.viewMax = nMax;
    }
    drawSeries();
  }, { passive: false });

  cv.addEventListener("mousedown", (ev) => {
    if ((ev.button !== 0 && ev.button !== 1) || !state.fit?.series?.t?.length) return;
    if (ev.button === 1) ev.preventDefault();
    const sc = state.scope;
    sc.dragging = true;
    sc.dragMode = ev.button === 1 ? "x" : "xy";
    sc.dragMoved = false;
    sc.dragEl = cv;
    sc.dragStartX = ev.clientX;
    sc.dragStartY = ev.clientY;
    sc.dragStartMin = sc.viewMin !== null ? sc.viewMin : sc.tMin;
    sc.dragStartMax = sc.viewMax !== null ? sc.viewMax : sc.tMax;
    sc.dragStartYMin = sc.yViewMin !== null ? sc.yViewMin : sc.yFullMin;
    sc.dragStartYMax = sc.yViewMax !== null ? sc.yViewMax : sc.yFullMax;
  });

  cv.addEventListener("click", (ev) => {
    if (!state.fit?.series?.t?.length || state.scope.dragMoved) return;
    const idx = findNearestTimeIndex(clientPos(ev).t);
    if (idx >= 0) {
      state.scope.hoverIdx = idx;
      toggleFreeze();
    }
  });

  cv.addEventListener("dblclick", () => {
    if (state.fit?.series?.t?.length) resetZoom();
  });

  cv.addEventListener("mousemove", (ev) => {
    if (!state.fit?.series?.t?.length || state.scope.dragging || state.scope.frozen) return;
    const idx = findNearestTimeIndex(clientPos(ev).t);
    if (idx !== state.scope.hoverIdx && idx >= 0) {
      state.scope.hoverIdx = idx;
      drawSeries();
    }
  });

  cv.addEventListener("mouseleave", () => {
    if (!state.scope.frozen && state.scope.hoverIdx !== -1) {
      state.scope.hoverIdx = -1;
      drawSeries();
    }
  });
}

function drawDelayAndHist() {
  if (document.getElementById("panelTiming").classList.contains("hidden")) return;
  const hMain = state.layout.heights.timing;
  const D = prepCanvas("cvDelay", hMain);
  const H = prepCanvas("cvHist", Math.max(72, Math.round(hMain * 0.46)));
  const F = state.fit;
  if (!F) {
    drawEmptyState(D.ctx, D.w, D.h, "NO DELAY SCAN", "拟合后展示 Δt / τ 谷底");
    drawEmptyState(H.ctx, H.w, H.h, "NO 0x052 DATA", "");
    return;
  }

  const isLpf = state.timingMode === "lpf" && (F.lpf_curve || []).length >= 2;
  const curve = isLpf ? (F.lpf_curve || []) : (F.delay_curve || []);
  const optX = isLpf ? F.lpf_tau_ms : F.delay_ms;

  if (curve.length >= 2) {
    const xs = curve.map(p => p[0]), ys = curve.map(p => p[1]);
    const yLo = Math.max(0, Math.min(...ys) * 0.9);
    const yHi = Math.max(yLo + 1, Math.max(...ys) * 1.07);
    const pad = { l: 46, r: 12, t: 14, b: 20 };
    const g = drawGrid(D.ctx, pad, D.w, D.h, Math.min(...xs), Math.max(...xs), yLo, yHi, "ms", "W", 4, 5);

    D.ctx.fillStyle = isLpf ? "rgba(197, 134, 192, 0.10)" : "rgba(86, 156, 214, 0.10)";
    D.ctx.beginPath();
    curve.forEach(([x, y], i) => i ? D.ctx.lineTo(g.sx(x), g.sy(y)) : D.ctx.moveTo(g.sx(x), g.sy(y)));
    D.ctx.lineTo(g.sx(xs[xs.length - 1]), D.h - pad.b);
    D.ctx.lineTo(g.sx(xs[0]), D.h - pad.b);
    D.ctx.closePath();
    D.ctx.fill();

    D.ctx.strokeStyle = isLpf ? CH_COLORS.k2 : CH_COLORS.mech;
    D.ctx.lineWidth = 1.75;
    D.ctx.beginPath();
    curve.forEach(([x, y], i) => i ? D.ctx.lineTo(g.sx(x), g.sy(y)) : D.ctx.moveTo(g.sx(x), g.sy(y)));
    D.ctx.stroke();

    const opt = curve.reduce((a, b) => Math.abs(b[0] - optX) < Math.abs(a[0] - optX) ? b : a, curve[0]);
    const ox = g.sx(opt[0]), oy = g.sy(opt[1]);

    D.ctx.strokeStyle = "rgba(224, 122, 47, 0.52)";
    D.ctx.setLineDash([3, 3]);
    D.ctx.beginPath(); D.ctx.moveTo(ox, pad.t); D.ctx.lineTo(ox, D.h - pad.b); D.ctx.stroke();
    D.ctx.setLineDash([]);

    D.ctx.fillStyle = "rgba(224, 122, 47, 0.24)";
    D.ctx.beginPath(); D.ctx.arc(ox, oy, 7.5, 0, Math.PI * 2); D.ctx.fill();
    D.ctx.fillStyle = CH_COLORS.pred;
    D.ctx.beginPath(); D.ctx.arc(ox, oy, 3.6, 0, Math.PI * 2); D.ctx.fill();

    const tagTxt = isLpf ? `τ=${opt[0]}ms · ${opt[1].toFixed(2)}W` : `Δt=${opt[0] >= 0 ? "+" : ""}${opt[0]}ms · ${opt[1].toFixed(2)}W`;
    D.ctx.font = "600 10px Consolas, monospace";
    const tw = D.ctx.measureText(tagTxt).width + 10;
    const bx = Math.min(D.w - pad.r - tw, Math.max(pad.l + 2, ox - tw / 2));
    const by = oy > pad.t + 28 ? oy - 24 : oy + 10;
    D.ctx.fillStyle = "rgba(24, 24, 24, 0.94)";
    D.ctx.strokeStyle = "rgba(224, 122, 47, 0.65)";
    D.ctx.fillRect(bx, by, tw, 16);
    D.ctx.strokeRect(bx, by, tw, 16);
    D.ctx.fillStyle = "#ee883b";
    D.ctx.fillText(tagTxt, bx + 5, by + 11.5);
  } else {
    drawEmptyState(D.ctx, D.w, D.h, "扫描点数不足", "");
  }

  const hist = F.dt_hist || [];
  state.histBars = [];
  if (hist.length) {
    const maxC = Math.max(...hist.map(b => b.count), 1);
    const pad = { l: 36, r: 10, t: 13, b: 18 };
    const pw = H.w - pad.l - pad.r;
    const ph = H.h - pad.t - pad.b;
    const step = pw / hist.length;
    const bw = Math.max(6, Math.min(32, step - 4));

    H.ctx.strokeStyle = "#2d2d30";
    H.ctx.beginPath(); H.ctx.moveTo(pad.l, H.h - pad.b + 0.5); H.ctx.lineTo(H.w - pad.r, H.h - pad.b + 0.5); H.ctx.stroke();

    H.ctx.font = "10px Consolas, monospace";
    H.ctx.fillStyle = "#8e8e93";
    H.ctx.textAlign = "right";
    H.ctx.fillText(String(maxC), pad.l - 5, pad.t + 6);
    H.ctx.fillText("0", pad.l - 5, H.h - pad.b + 3);
    H.ctx.textAlign = "center";

    let dom = hist[0];
    hist.forEach((b, i) => {
      if (b.count > dom.count) dom = b;
      const cx = pad.l + i * step + step / 2;
      const x = cx - bw / 2;
      const bh = Math.max(2, (b.count / maxC) * ph);
      const y = H.h - pad.b - bh;
      H.ctx.fillStyle = b.count === maxC ? CH_COLORS.cap : "rgba(78, 201, 176, 0.5)";
      H.ctx.fillRect(x, y, bw, bh);
      state.histBars.push({ x, y, w: bw, h: bh, dt_ms: b.dt_ms, count: b.count });
      if (hist.length <= 16 || i % Math.ceil(hist.length / 10) === 0 || b.count === maxC) {
        H.ctx.fillStyle = "#8e8e93";
        H.ctx.fillText(String(b.dt_ms), cx, H.h - 4);
      }
      if (bh > 13 && (hist.length <= 10 || b.count === maxC)) {
        H.ctx.fillStyle = "#d4d4d4";
        H.ctx.fillText(String(b.count), cx, y - 3);
      }
    });
    H.ctx.textAlign = "left";
    const estHz = dom.dt_ms > 0 ? (1000 / dom.dt_ms).toFixed(0) : "--";
    document.getElementById("histHover").textContent = `主峰 ${dom.dt_ms}ms (~${estHz}Hz · ${dom.count}帧)`;
  } else {
    drawEmptyState(H.ctx, H.w, H.h, "无 0x052 数据", "");
  }
}

function drawCoverage() {
  if (document.getElementById("panelCov").classList.contains("hidden")) return;
  const C = prepCanvas("cvCov", state.layout.heights.cov);
  const F = state.fit;
  if (!F) {
    drawEmptyState(C.ctx, C.w, C.h, "NO COVERAGE", "拟合后展示 Σω²–Στ² 激励覆盖");
    return;
  }
  const pts = F.exc_scatter || [];
  const wMax = Math.max(400, ...pts.map(p => p.w2)) * 1.06;
  const tMax = Math.max(6, ...pts.map(p => p.t2)) * 1.08;
  const pad = { l: 44, r: 12, t: 16, b: 22 };
  const g = drawGrid(C.ctx, pad, C.w, C.h, 0, wMax, 0, tMax, "", "", 4, 5);

  C.ctx.fillStyle = "rgba(78, 201, 176, 0.08)";
  C.ctx.strokeStyle = "rgba(78, 201, 176, 0.34)";
  C.ctx.fillRect(g.sx(150), g.sy(0.8), g.sx(wMax) - g.sx(150), g.sy(0) - g.sy(0.8));
  C.ctx.strokeRect(g.sx(150), g.sy(0.8), g.sx(wMax) - g.sx(150), g.sy(0) - g.sy(0.8));

  C.ctx.fillStyle = "rgba(224, 122, 47, 0.09)";
  C.ctx.strokeStyle = "rgba(224, 122, 47, 0.36)";
  C.ctx.fillRect(g.sx(0), g.sy(tMax), g.sx(120) - g.sx(0), g.sy(2.0) - g.sy(tMax));
  C.ctx.strokeRect(g.sx(0), g.sy(tMax), g.sx(120) - g.sx(0), g.sy(2.0) - g.sy(tMax));

  C.ctx.font = "10px -apple-system, sans-serif";
  C.ctx.fillStyle = "rgba(78, 201, 176, 0.88)";
  C.ctx.fillText("K2 空转", g.sx(150) + 5, g.sy(0.8) + 12);
  C.ctx.fillStyle = "rgba(224, 122, 47, 0.9)";
  C.ctx.fillText("K1 大扭", g.sx(0) + 5, g.sy(tMax) + 12);

  const nameToCol = {};
  state.runs.forEach((r, i) => nameToCol[r.name] = RUN_COLORS[i % RUN_COLORS.length]);
  for (const p of pts) {
    C.ctx.fillStyle = nameToCol[p.run] || CH_COLORS.mech;
    C.ctx.globalAlpha = 0.68;
    C.ctx.beginPath(); C.ctx.arc(g.sx(p.w2), g.sy(p.t2), 2.2, 0, Math.PI * 2); C.ctx.fill();
  }
  C.ctx.globalAlpha = 1;

  // 轴名置于图内右上/左下角，绝不与刻度文字重叠
  C.ctx.fillStyle = "#8e8e93";
  C.ctx.font = "9.5px Consolas, monospace";
  C.ctx.fillText("Y: Στ² (Nm²)", pad.l + 4, pad.t - 4);
  C.ctx.textAlign = "right";
  C.ctx.fillText("X: Σω² (rad/s)²", C.w - pad.r, pad.t - 4);
  C.ctx.textAlign = "left";
}

function drawPredScatter() {
  if (document.getElementById("panelScatter").classList.contains("hidden")) return;
  const S = prepCanvas("cvScatter", state.layout.heights.scatter);
  const F = state.fit;
  if (!F) {
    drawEmptyState(S.ctx, S.w, S.h, "NO SCATTER", "");
    return;
  }
  const pts = F.pred_scatter || [];
  const allV = pts.flatMap(p => [p.pred, p.cap]);
  const lo = Math.min(0, ...allV) - 10;
  const hi = Math.max(60, ...allV) + 15;
  const pad = { l: 46, r: 12, t: 16, b: 22 };
  const g = drawGrid(S.ctx, pad, S.w, S.h, lo, hi, lo, hi, "W", "W", 4, 4);

  S.ctx.save();
  S.ctx.beginPath(); S.ctx.rect(pad.l, pad.t, g.pw, g.ph); S.ctx.clip();
  S.ctx.strokeStyle = "rgba(142, 142, 147, 0.24)";
  S.ctx.setLineDash([2, 4]);
  S.ctx.beginPath();
  S.ctx.moveTo(g.sx(lo), g.sy(lo + 10)); S.ctx.lineTo(g.sx(hi), g.sy(hi + 10));
  S.ctx.moveTo(g.sx(lo), g.sy(lo - 10)); S.ctx.lineTo(g.sx(hi), g.sy(hi - 10));
  S.ctx.stroke();

  S.ctx.strokeStyle = "rgba(78, 201, 176, 0.65)";
  S.ctx.lineWidth = 1.2;
  S.ctx.setLineDash([5, 3]);
  S.ctx.beginPath(); S.ctx.moveTo(g.sx(lo), g.sy(lo)); S.ctx.lineTo(g.sx(hi), g.sy(hi)); S.ctx.stroke();
  S.ctx.setLineDash([]);

  for (const p of pts) {
    S.ctx.fillStyle = p.regen ? CH_COLORS.k1 : (p.role === "val" ? CH_COLORS.cap : CH_COLORS.mech);
    S.ctx.globalAlpha = p.role === "val" ? 0.8 : 0.62;
    S.ctx.beginPath(); S.ctx.arc(g.sx(p.pred), g.sy(p.cap), 2.1, 0, Math.PI * 2); S.ctx.fill();
  }
  S.ctx.globalAlpha = 1;
  S.ctx.restore();

  S.ctx.fillStyle = "#8e8e93";
  S.ctx.font = "9.5px Consolas, monospace";
  S.ctx.fillText("Y: P_cap", pad.l + 4, pad.t - 4);
  S.ctx.textAlign = "right";
  S.ctx.fillText("X: P_pred (±10W)", S.w - pad.r, pad.t - 4);
  S.ctx.textAlign = "left";
}

function drawAll() {
  drawSeries();
  drawDelayAndHist();
  drawCoverage();
  drawPredScatter();
}

document.getElementById("cvHist").addEventListener("mousemove", (ev) => {
  if (!state.histBars.length) return;
  const rect = ev.currentTarget.getBoundingClientRect();
  const mx = ev.clientX - rect.left;
  const hit = state.histBars.find(b => mx >= b.x - 2 && mx <= b.x + b.w + 2);
  if (hit) {
    const hz = hit.dt_ms > 0 ? (1000 / hit.dt_ms).toFixed(1) : "--";
    document.getElementById("histHover").textContent = `${hit.dt_ms}ms (${hz}Hz · ${hit.count}帧)`;
  }
});

window.addEventListener("keydown", (ev) => {
  const tag = (ev.target?.tagName || "").toUpperCase();
  if (ev.key === "Escape") {
    if (document.getElementById("confirmModal").style.display === "flex") closeConfirm();
    else if (state.scope.frozen) toggleFreeze(false);
    return;
  }
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  if (ev.key === "1") applyPreset("all");
  else if (ev.key === "2") applyPreset("wave");
  else if (ev.key === "3") applyPreset("timing");
  else if (ev.key === "4") applyPreset("fit");
  else if (ev.key === "b" || ev.key === "B") toggleInspector();
  else if (ev.key === "f" || ev.key === "F") toggleFitY();
  else if (ev.key === "r" || ev.key === "R") resetZoom();
  else if (ev.key === " " && state.fit?.series?.t?.length) {
    ev.preventDefault();
    toggleFreeze();
  }
});

let resizeTimer = null;
window.addEventListener("resize", () => {
  clearTimeout(resizeTimer);
  resizeTimer = setTimeout(drawAll, 50);
});

(async function init() {
  initLayoutInteractions();
  bindScopeGlobalDrag();
  bindScopeInteractions("cvSeries");
  bindScopeInteractions("cvResid");
  applyLayoutToDOM(false);

  if (IS_STATIC) {
    const mb = document.getElementById("modeBadge");
    mb.className = "tag b-info";
    mb.innerHTML = `<span class="led led-ok"></span>OFFLINE`;
    document.getElementById("elfBadge").classList.add("hidden");
    document.getElementById("topActions").classList.add("hidden");
    document.getElementById("liveCard").classList.add("hidden");
    document.getElementById("activityCard").classList.add("hidden");
    document.getElementById("btnPushPreview").classList.add("hidden");
    document.getElementById("btnRunFit").classList.add("hidden");
    document.getElementById("btnScanRuns").classList.add("hidden");
    document.getElementById("fitControls").classList.add("hidden");
    state.runs = EMBEDDED_REPORT.runs || [];
    state.roles = EMBEDDED_REPORT.roles || {};
    state.fit = EMBEDDED_REPORT.fit;
    renderRuns();
    renderFit();
    setStatusBar("离线交互报告");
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


def _render_series_svg(vis: dict[str, Any]) -> str:
    """生成 EmberProbe 风格双联示波 SVG：上联功率分解，下联同步残差。"""
    S = vis["series"]
    ts = [v for v in S["t"] if v is not None]
    t0, t1 = (min(ts), max(ts, default=1.0)) if ts else (0.0, 1.0)
    if t1 <= t0:
        t1 = t0 + 0.1
    vals = [v for v in (S["p_cap"] + S["p_pred"] + S["p_mech"]) if v is not None]
    y0, y1 = (min(0.0, min(vals)) - 12.0, max(45.0, max(vals)) + 16.0) if vals else (0.0, 100.0)

    w, h = 880, 360
    ox, pw = 56, 808
    top_y, top_h = 46, 190
    bot_y, bot_h = 262, 76

    def sx(v: float) -> float:
        return ox + ((v - t0) / max(1e-9, t1 - t0)) * pw

    def seg_paths(arr: list[float | None], color: str, width: float, y_lo: float, y_hi: float,
                  oy_box: int, ph_box: int, dash: str = "", clip_y: bool = False) -> list[str]:
        out: list[str] = []
        pts: list[str] = []
        d_attr = f' stroke-dasharray="{dash}"' if dash else ""
        for tv, yv in zip(S["t"], arr):
            if tv is None or yv is None:
                if len(pts) >= 2:
                    out.append(
                        f'<polyline fill="none" stroke="{color}" stroke-width="{width}" '
                        f'stroke-linejoin="round"{d_attr} points="{" ".join(pts)}"/>'
                    )
                pts = []
            else:
                yv_use = max(y_lo, min(y_hi, yv)) if clip_y else yv
                px = ox + ((tv - t0) / max(1e-9, t1 - t0)) * pw
                py = oy_box + (1.0 - (yv_use - y_lo) / max(1e-9, y_hi - y_lo)) * ph_box
                pts.append(f"{px:.1f},{py:.1f}")
        if len(pts) >= 2:
            out.append(
                f'<polyline fill="none" stroke="{color}" stroke-width="{width}" '
                f'stroke-linejoin="round"{d_attr} points="{" ".join(pts)}"/>'
            )
        return out

    regen_rects: list[str] = []
    in_seg = False
    seg_t0 = 0.0
    for i, tv in enumerate(S["t"]):
        is_r = bool(S["regen"][i]) and tv is not None
        if is_r and not in_seg:
            in_seg = True
            seg_t0 = float(tv)
        elif not is_r and in_seg:
            prev_t = float(S["t"][i - 1]) if i > 0 and S["t"][i - 1] is not None else seg_t0
            rx0, rx1 = sx(seg_t0), sx(prev_t)
            regen_rects.append(
                f'<rect x="{rx0:.1f}" y="{top_y}" width="{max(2.0, rx1 - rx0):.1f}" height="{top_h}" '
                f'fill="rgba(215,186,125,0.12)"/>'
            )
            in_seg = False
    if in_seg and ts:
        rx0, rx1 = sx(seg_t0), sx(ts[-1])
        regen_rects.append(
            f'<rect x="{rx0:.1f}" y="{top_y}" width="{max(2.0, rx1 - rx0):.1f}" height="{top_h}" '
            f'fill="rgba(215,186,125,0.12)"/>'
        )

    mark_elems: list[str] = []
    for m in S.get("marks", []):
        mx0 = sx(float(m["t_start"]))
        mx1 = sx(float(m["t_end"]))
        is_val = m.get("role") == "val"
        col = PALETTE["ch_cap"] if is_val else "#9e9ea3"
        mark_elems.append(
            f'<line x1="{mx0:.1f}" y1="{top_y}" x2="{mx0:.1f}" y2="{top_y + top_h}" '
            f'stroke="{col}" stroke-opacity="0.34" stroke-dasharray="3,3"/>'
        )
        if mx1 - mx0 >= 48:
            mark_elems.append(
                f'<rect x="{mx0 + 1:.1f}" y="{top_y - 15}" width="{mx1 - mx0 - 2:.1f}" height="13" rx="2" '
                f'fill="{col}" fill-opacity="0.14"/>'
            )
            mark_elems.append(
                f'<text x="{mx0 + 5:.1f}" y="{top_y - 5.5}" fill="{col}" font-size="9.5" '
                f'font-family="Consolas,monospace">{_svg_esc(m["name"])} [{"VAL" if is_val else "TRN"}]</text>'
            )

    errs = [abs(v) for v in S["p_err"] if v is not None]
    e_lim = max(12.0, min(85.0, ((max(errs) if errs else 20.0) // 5 + 1) * 5.0))
    ref_m = vis.get("val_metrics") or vis.get("train_metrics")
    rmse_band = ""
    if ref_m and ref_m["rmse_w"] > 0:
        b_w = min(e_lim, float(ref_m["rmse_w"]))
        by_hi = bot_y + (1.0 - (b_w + e_lim) / (2 * e_lim)) * bot_h
        by_lo = bot_y + (1.0 - (-b_w + e_lim) / (2 * e_lim)) * bot_h
        rmse_band = f'<rect x="{ox}" y="{by_hi:.1f}" width="{pw}" height="{by_lo - by_hi:.1f}" fill="rgba(78,201,176,0.10)"/>'

    resid_title = f'残差 P_err (±RMSE {ref_m["rmse_w"]:.2f}W)' if ref_m else "残差 P_err"
    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect x="0.5" y="0.5" width="{w - 1}" height="{h - 1}" rx="3" fill="{PALETTE["bg_deep"]}" stroke="{PALETTE["border"]}"/>',
        f'<rect x="1" y="1" width="{w - 2}" height="27" rx="2" fill="{PALETTE["bg_surface"]}"/>',
        f'<line x1="1" y1="28" x2="{w - 1}" y2="28" stroke="{PALETTE["border"]}"/>',
        f'<rect x="11" y="8" width="3.5" height="12" rx="1" fill="{PALETTE["ember"]}"/>',
        f'<text x="20" y="18" fill="{PALETTE["text_bright"]}" font-size="11" font-weight="600" '
        f'font-family="Segoe UI,PingFang SC,sans-serif">功率示波 · 分解与残差</text>',
        # 图例严格固定在标题栏中段 [185..540]，右端摘要固定在 [w-12] 右对齐，互不重叠
        f'<line x1="190" y1="14.5" x2="203" y2="14.5" stroke="{PALETTE["ch_cap"]}" stroke-width="2"/>'
        f'<text x="207" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">P_cap</text>',
        f'<line x1="255" y1="14.5" x2="268" y2="14.5" stroke="{PALETTE["ch_pred"]}" stroke-width="2" stroke-dasharray="4,2"/>'
        f'<text x="272" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">P_pred</text>',
        f'<line x1="326" y1="14.5" x2="339" y2="14.5" stroke="{PALETTE["ch_mech"]}" stroke-width="1.5"/>'
        f'<text x="343" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">Στω</text>',
        f'<line x1="382" y1="14.5" x2="395" y2="14.5" stroke="{PALETTE["ch_k1"]}" stroke-width="1.5"/>'
        f'<text x="399" y="18" fill="{PALETTE["text"]}" font-size="10" font-family="Consolas,monospace">k1·Στ²</text>',
        f'<rect x="454" y="10" width="8" height="8" fill="rgba(215,186,125,0.28)" stroke="{PALETTE["warn"]}" stroke-width="0.6"/>'
        f'<text x="466" y="18" fill="{PALETTE["muted"]}" font-size="10" font-family="Segoe UI,sans-serif">制动区</text>',
        f'<text x="{w - 12}" y="18" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" '
        f'font-family="Consolas,monospace">Δt={vis["delay_ms"]:+.0f}ms · τ={vis["lpf_tau_ms"]:.1f}ms · {vis["source"]}</text>',
        *_svg_grid(t0, t1, y0, y1, ox, top_y, pw, top_h, "s", "W", 4, 6),
        *regen_rects,
        *mark_elems,
        *seg_paths(S["p_mech"], PALETTE["ch_mech"], 1.1, y0, y1, top_y, top_h),
        *seg_paths(S["p_k1"], PALETTE["ch_k1"], 1.1, y0, y1, top_y, top_h),
        *seg_paths(S["p_cap"], PALETTE["ch_cap"], 1.75, y0, y1, top_y, top_h),
        *seg_paths(S["p_pred"], PALETTE["ch_pred"], 1.65, y0, y1, top_y, top_h, "5,3"),
        f'<text x="{ox}" y="{bot_y - 5}" fill="{PALETTE["muted"]}" font-size="10" '
        f'font-family="Consolas,monospace">{_svg_esc(resid_title)}</text>',
    ]
    parts.extend(_svg_grid(t0, t1, -e_lim, e_lim, ox, bot_y, pw, bot_h, "s", "W", 2, 6))
    if rmse_band:
        parts.append(rmse_band)
    parts.extend(seg_paths(S["p_err"], PALETTE["err"], 1.2, -e_lim, e_lim, bot_y, bot_h, clip_y=True))
    parts.append("</svg>")
    return "\n".join(parts)


def _render_delay_svg(vis: dict[str, Any]) -> str:
    """生成 EmberProbe 风格双联时序 SVG：左 Δt 延迟扫描，右 0x052 帧间隔分布。"""
    w, h = 880, 218
    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect x="0.5" y="0.5" width="{w - 1}" height="{h - 1}" rx="3" fill="{PALETTE["bg_deep"]}" stroke="{PALETTE["border"]}"/>',
        f'<rect x="1" y="1" width="{w - 2}" height="27" rx="2" fill="{PALETTE["bg_surface"]}"/>',
        f'<line x1="1" y1="28" x2="{w - 1}" y2="28" stroke="{PALETTE["border"]}"/>',
        f'<rect x="11" y="8" width="3.5" height="12" rx="1" fill="{PALETTE["ember"]}"/>',
        f'<text x="20" y="18" fill="{PALETTE["text_bright"]}" font-size="11" font-weight="600" '
        f'font-family="Segoe UI,PingFang SC,sans-serif">时延扫描与 0x052 帧间隔</text>',
        f'<text x="{w - 12}" y="18" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" '
        f'font-family="Consolas,monospace">Δt={vis["delay_ms"]:+.0f}ms · τ={vis["lpf_tau_ms"]:.1f}ms · 降 {vis["delay_rmse_gain_w"]:.2f}W</text>',
    ]

    dc = vis.get("delay_curve", [])
    lx, ly, lpw, lph = 54, 42, 378, 148
    if len(dc) >= 2:
        dx = [float(p[0]) for p in dc]
        dy = [float(p[1]) for p in dc]
        dx0, dx1 = min(dx), max(dx)
        dy0, dy1 = max(0.0, min(dy) * 0.9), max(max(dy) * 1.07, min(dy) + 1.0)
        parts.extend(_svg_grid(dx0, dx1, dy0, dy1, lx, ly, lpw, lph, "ms", "W", 4, 5))
        pts = _svg_polyline(dx, dy, dx0, dx1, dy0, dy1, lx + lpw, ly + lph, (lx, 0, ly, 0))
        area_pts = f"{pts} {lx + lpw:.1f},{ly + lph:.1f} {lx:.1f},{ly + lph:.1f}"
        parts.append(f'<polygon fill="rgba(86,156,214,0.10)" points="{area_pts}"/>')
        parts.append(f'<polyline fill="none" stroke="{PALETTE["ch_mech"]}" stroke-width="1.75" points="{pts}"/>')
        opt = min(dc, key=lambda p: abs(float(p[0]) - float(vis["delay_ms"])))
        ox = lx + ((float(opt[0]) - dx0) / max(1e-9, dx1 - dx0)) * lpw
        oy = ly + (1.0 - (float(opt[1]) - dy0) / max(1e-9, dy1 - dy0)) * lph
        parts.append(
            f'<line x1="{ox:.1f}" y1="{ly}" x2="{ox:.1f}" y2="{ly + lph}" '
            f'stroke="{PALETTE["ember"]}" stroke-opacity="0.52" stroke-dasharray="3,3"/>'
        )
        parts.append(f'<circle cx="{ox:.1f}" cy="{oy:.1f}" r="7" fill="rgba(224,122,47,0.24)"/>')
        parts.append(f'<circle cx="{ox:.1f}" cy="{oy:.1f}" r="3.5" fill="{PALETTE["ember"]}"/>')
        lbl = f'Δt={float(opt[0]):+.0f}ms ({float(opt[1]):.2f}W)'
        bx = min(lx + lpw - 116, max(lx + 4, ox - 56))
        by = oy - 23 if oy > ly + 28 else oy + 9
        parts.append(
            f'<rect x="{bx:.1f}" y="{by:.1f}" width="112" height="16" rx="2" '
            f'fill="{PALETTE["bg_deep"]}" stroke="{PALETTE["ember"]}" stroke-opacity="0.7"/>'
        )
        parts.append(
            f'<text x="{bx + 56:.1f}" y="{by + 11.5:.1f}" text-anchor="middle" fill="#ee883b" '
            f'font-size="9.6" font-family="Consolas,monospace">{_svg_esc(lbl)}</text>'
        )

    hist = vis.get("dt_hist", [])
    rx, ry, rpw, rph = 486, 42, 378, 148
    parts.append(
        f'<rect x="{rx}" y="{ry}" width="{rpw}" height="{rph}" fill="{PALETTE["bg_well"]}" stroke="{PALETTE["border_subtle"]}"/>'
    )
    if hist:
        max_c = max(int(b["count"]) for b in hist) or 1
        dom = max(hist, key=lambda b: int(b["count"]))
        step = rpw / max(1, len(hist))
        bw = max(6.0, min(32.0, step - 4.0))
        parts.append(f'<text x="{rx - 6}" y="{ry + 9}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" font-family="Consolas,monospace">{max_c}</text>')
        parts.append(f'<text x="{rx - 6}" y="{ry + rph + 3}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" font-family="Consolas,monospace">0</text>')
        for i, b in enumerate(hist):
            cnt = int(b["count"])
            cx = rx + i * step + step / 2.0
            bh = max(2.0, (cnt / max_c) * (rph - 18))
            by = ry + rph - bh
            col = PALETTE["ch_cap"] if cnt == max_c else "rgba(78,201,176,0.5)"
            parts.append(f'<rect x="{cx - bw / 2:.1f}" y="{by:.1f}" width="{bw:.1f}" height="{bh:.1f}" fill="{col}"/>')
            if len(hist) <= 14 or i % max(1, len(hist) // 10) == 0 or cnt == max_c:
                parts.append(f'<text x="{cx:.1f}" y="{ry + rph + 13}" text-anchor="middle" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">{b["dt_ms"]}</text>')
            if bh > 14 and (len(hist) <= 10 or cnt == max_c):
                parts.append(f'<text x="{cx:.1f}" y="{by - 3:.1f}" text-anchor="middle" fill="{PALETTE["text"]}" font-size="9.5" font-family="Consolas,monospace">{cnt}</text>')
        hz_txt = f"~{1000.0 / float(dom['dt_ms']):.0f}Hz" if float(dom["dt_ms"]) > 0 else "n/a"
        parts.append(
            f'<text x="{rx + rpw - 6}" y="{ry + 13}" text-anchor="end" fill="{PALETTE["ch_cap"]}" '
            f'font-size="10" font-family="Consolas,monospace">0x052 主峰 {dom["dt_ms"]}ms ({hz_txt})</text>'
        )
    else:
        parts.append(f'<text x="{rx + rpw / 2:.1f}" y="{ry + rph / 2:.1f}" text-anchor="middle" fill="{PALETTE["muted"]}" font-size="10.5" font-family="Consolas,monospace">无 0x052 统计</text>')

    parts.append("</svg>")
    return "\n".join(parts)


def _render_diagnostics_svg(vis: dict[str, Any]) -> str:
    """生成 EmberProbe 风格双联评估 SVG：左四象限激励覆盖，右 45° 预测精度。"""
    w, h = 880, 236
    cov = vis["coverage"]
    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect x="0.5" y="0.5" width="{w - 1}" height="{h - 1}" rx="3" fill="{PALETTE["bg_deep"]}" stroke="{PALETTE["border"]}"/>',
        f'<rect x="1" y="1" width="{w - 2}" height="27" rx="2" fill="{PALETTE["bg_surface"]}"/>',
        f'<line x1="1" y1="28" x2="{w - 1}" y2="28" stroke="{PALETTE["border"]}"/>',
        f'<rect x="11" y="8" width="3.5" height="12" rx="1" fill="{PALETTE["ember"]}"/>',
        f'<text x="20" y="18" fill="{PALETTE["text_bright"]}" font-size="11" font-weight="600" '
        f'font-family="Segoe UI,PingFang SC,sans-serif">激励覆盖与 45° 拟合精度</text>',
        f'<text x="{w - 12}" y="18" text-anchor="end" fill="{PALETTE["muted"]}" font-size="10" '
        f'font-family="Consolas,monospace">覆盖 {cov["score_pct"]}% · cond {vis["cond_number"]}</text>',
    ]

    lx, ly, lpw, lph = 52, 46, 380, 162
    exc = vis.get("exc_scatter", [])
    w_max = max([400.0, *(float(p["w2"]) for p in exc)]) * 1.06
    t_max = max([6.0, *(float(p["t2"]) for p in exc)]) * 1.08
    parts.extend(_svg_grid(0.0, w_max, 0.0, t_max, lx, ly, lpw, lph, "", "", 4, 5))

    def lsx(v: float) -> float:
        return lx + (v / max(1e-9, w_max)) * lpw

    def lsy(v: float) -> float:
        return ly + (1.0 - v / max(1e-9, t_max)) * lph

    parts.append(f'<rect x="{lsx(150):.1f}" y="{lsy(0.8):.1f}" width="{lsx(w_max) - lsx(150):.1f}" height="{lsy(0) - lsy(0.8):.1f}" fill="rgba(78,201,176,0.08)" stroke="rgba(78,201,176,0.34)"/>')
    parts.append(f'<rect x="{lsx(0):.1f}" y="{lsy(t_max):.1f}" width="{lsx(120) - lsx(0):.1f}" height="{lsy(2.0) - lsy(t_max):.1f}" fill="rgba(224,122,47,0.09)" stroke="rgba(224,122,47,0.36)"/>')
    parts.append(f'<text x="{lsx(150) + 5:.1f}" y="{lsy(0.8) + 12:.1f}" fill="{PALETTE["ch_cap"]}" font-size="9.5" font-family="Segoe UI,sans-serif">K2 空转</text>')
    parts.append(f'<text x="{lsx(0) + 5:.1f}" y="{lsy(t_max) + 12:.1f}" fill="{PALETTE["ch_pred"]}" font-size="9.5" font-family="Segoe UI,sans-serif">K1 大扭</text>')
    parts.append(f'<text x="{lx + 2}" y="{ly - 4}" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">Y: Στ² (Nm²)</text>')
    parts.append(f'<text x="{lx + lpw}" y="{ly - 4}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">X: Σω² (rad/s)²</text>')

    run_cols = [PALETTE["ch_cap"], PALETTE["ch_pred"], PALETTE["ch_mech"], PALETTE["ch_k1"], PALETTE["ch_k2"]]
    run_map: dict[str, str] = {}
    stride_e = max(1, len(exc) // 450)
    for p in exc[::stride_e]:
        rn = str(p["run"])
        if rn not in run_map:
            run_map[rn] = run_cols[len(run_map) % len(run_cols)]
        parts.append(f'<circle cx="{lsx(float(p["w2"])):.1f}" cy="{lsy(float(p["t2"])):.1f}" r="2.1" fill="{run_map[rn]}" fill-opacity="0.68"/>')

    rx, ry, rpw, rph = 492, 46, 372, 162
    pred = vis.get("pred_scatter", [])
    all_v = [float(p["pred"]) for p in pred] + [float(p["cap"]) for p in pred]
    lo = min([0.0, *all_v]) - 10.0
    hi = max([60.0, *all_v]) + 15.0
    parts.extend(_svg_grid(lo, hi, lo, hi, rx, ry, rpw, rph, "W", "W", 4, 4))

    def rsx(v: float) -> float:
        return rx + ((v - lo) / max(1e-9, hi - lo)) * rpw

    def rsy(v: float) -> float:
        return ry + (1.0 - (v - lo) / max(1e-9, hi - lo)) * rph

    parts.append(f'<line x1="{rsx(lo):.1f}" y1="{rsy(lo):.1f}" x2="{rsx(hi):.1f}" y2="{rsy(hi):.1f}" stroke="{PALETTE["ch_cap"]}" stroke-opacity="0.65" stroke-width="1.2" stroke-dasharray="5,3"/>')
    stride_p = max(1, len(pred) // 450)
    for p in pred[::stride_p]:
        col = PALETTE["ch_k1"] if p["regen"] else (PALETTE["ch_cap"] if p["role"] == "val" else PALETTE["ch_mech"])
        parts.append(f'<circle cx="{rsx(float(p["pred"])):.1f}" cy="{rsy(float(p["cap"])):.1f}" r="2.1" fill="{col}" fill-opacity="0.68"/>')
    parts.append(f'<text x="{rx + 2}" y="{ry - 4}" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">Y: P_cap / X: P_pred</text>')
    parts.append(f'<text x="{rx + rpw}" y="{ry - 4}" text-anchor="end" fill="{PALETTE["muted"]}" font-size="9.5" font-family="Consolas,monospace">蓝 Train · 青 Val · 黄 Regen</text>')
    parts.append("</svg>")
    return "\n".join(parts)


def render_dashboard_markdown(runs_summary: list[dict[str, Any]], vis: dict[str, Any], out_dir: Path) -> Path:
    """生成 EmberProbe 风格矢量 SVG 图表与精简 DASHBOARD.md。"""
    svg_dir = out_dir / "_charts"
    svg_dir.mkdir(parents=True, exist_ok=True)

    (svg_dir / "series.svg").write_text(_render_series_svg(vis), encoding="utf-8")
    (svg_dir / "delay.svg").write_text(_render_delay_svg(vis), encoding="utf-8")
    (svg_dir / "diagnostics.svg").write_text(_render_diagnostics_svg(vis), encoding="utf-8")

    tm = vis["train_metrics"]
    vm = vis["val_metrics"]
    rm = vis["regen_metrics"]
    cov = vis["coverage"]
    ref_m = vm or tm
    margin_txt = (
        f"`{max(1.05, float(ref_m['margin_p95'])):.2f}` (P95 {ref_m['margin_p95']:.3f})"
        if ref_m and ref_m.get("margin_p95")
        else "待补高功率样本"
    )

    def mrow(name: str, m: dict[str, Any] | None) -> str:
        if not m:
            return ""
        mg = f"{m['margin_p95']:.3f} / {m['margin_p99']:.3f}" if m["margin_p95"] else "n/a"
        return (
            f"| {name} | {m['n_samples']} ({m['n_eff']}) | {m['bias_w']:+.2f}W | **{m['rmse_w']:.2f}W** | "
            f"{m['mae_w']:.2f}W | {m['p95_abs_w']:.2f}W | {m['p95_under_w']:+.1f} / {m['p99_under_w']:+.1f}W | {mg} |"
        )

    q_lines = [
        f"| {'`PASS`' if q['ok'] else '`NEED`'} | {q['label']} | `{q['count']} / {q['target']}` |"
        for q in cov["quadrants"].values()
    ]
    run_lines = []
    for r in runs_summary:
        hz_txt = f"{r['cap_hz']:.0f}Hz" if r.get("cap_hz") else "n/a"
        p0_txt = f"{r['static_p_mean']:.2f}W" if r.get("static_p_mean") is not None else "--"
        run_lines.append(
            f"| `{r['name']}` | {r.get('valid_count', 0)}/{r.get('count', 0)} | {r.get('sample_hz', '-')}Hz | "
            f"{hz_txt} | {r.get('temp_min_c', '-')}~{r.get('temp_max_c', '-')}°C | {p0_txt} |"
        )
    md = "\n".join(
        [
            "# EmberProbe · Power ID 标定看板",
            "",
            f"> `{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}` · **E2 离线拟合（须 E4 闭环验收）**",
            "",
            "| 口径 | K1 (W/Nm²) | K2 (W/(rad/s)²) | P0 (W) | Δt / τ | 覆盖 / cond | 建议 MARGIN |",
            "|---|---|---|---|---|---|---|",
            f"| `{vis['source']}`{'(锁P0)' if vis.get('fixed_p0') else ''} | `{vis['k1']:.6e}` | `{vis['k2']:.6e}` | `{vis['p_no_load_w']:.3f}` | "
            f"`{vis['delay_ms']:+.0f}ms` / `{vis['lpf_tau_ms']:.1f}ms` | **{cov['score_pct']}%** / `{vis['cond_number']}` | {margin_txt} |",
            "",
            "```c",
            vis["macros"],
            "```",
            "",
            "![功率示波](_charts/series.svg)",
            "",
            "![时延与 0x052](_charts/delay.svg)",
            "",
            "![激励覆盖与 45° 精度](_charts/diagnostics.svg)",
            "",
            "## 激励与精度指标",
            "",
            "| 集合 | 样本 (N_eff) | Bias | RMSE | MAE | \\|err\\| P95 | 低估 P95/99 | 裕量 P95/99 |",
            "|---|---|---|---|---|---|---|---|",
            *[row for row in (mrow("Train", tm), mrow("Val", vm), mrow("Regen", rm)) if row],
            "",
            "| 状态 | 激励象限 | 样本 / 目标 |",
            "|---|---|---|",
            *q_lines,
            "",
            *[f"> {a}" for a in cov["advice"]],
            "",
            "## 录包清单",
            "",
            "| 文件 | 有效/总帧 | 采样率 | 0x052 | 温度 | 静止 P0 |",
            "|---|---|---|---|---|---|",
            *run_lines,
            "",
        ]
    )
    md_path = out_dir / "DASHBOARD.md"
    md_path.write_text(md, encoding="utf-8")
    return md_path


def render_html(embedded: dict[str, Any] | None = None) -> str:
    payload = "null" if embedded is None else json.dumps(embedded, ensure_ascii=False)
    return HTML_TEMPLATE.replace("__EMBERPROBE_BASE_CSS__", EMBERPROBE_BASE_CSS).replace("__EMBEDDED_JSON__", payload)


class StudioContext:
    def __init__(self, log_dir: Path):
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.session_file = self.log_dir / "session.json"
        self.jobs: dict[str, dict[str, Any]] = {}
        self.last_fit: dict[str, Any] | None = None
        self.last_roles: dict[str, str] = {}
        self.last_options: dict[str, Any] = {"source": "fdb", "fixed_p0": None, "use_lpf": True, "balanced": True, "huber": True}
        self.events: list[dict[str, str]] = []
        self.rev: int = 1
        self.lock = threading.Lock()
        self.job_seq = 0
        self._load_session()

    def _load_session(self) -> None:
        if not self.session_file.exists():
            return
        try:
            data = json.loads(self.session_file.read_text(encoding="utf-8"))
            self.last_roles = dict(data.get("roles", {}))
            self.last_options.update(data.get("options", {}))
            self.events = list(data.get("events", []))[-30:]
        except Exception:
            pass

    def _persist_locked(self) -> None:
        payload = {
            "rev": self.rev,
            "roles": self.last_roles,
            "options": self.last_options,
            "events": self.events[-30:],
            "summary": {
                "k1": self.last_fit["k1"],
                "k2": self.last_fit["k2"],
                "p_no_load_w": self.last_fit["p_no_load_w"],
                "delay_ms": self.last_fit["delay_ms"],
                "lpf_tau_ms": self.last_fit["lpf_tau_ms"],
                "source": self.last_fit["source"],
                "cond_number": self.last_fit["cond_number"],
                "coverage": self.last_fit["coverage"],
                "train_metrics": self.last_fit["train_metrics"],
                "val_metrics": self.last_fit["val_metrics"],
            }
            if self.last_fit
            else None,
        }
        self.session_file.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    def log_event(self, actor: str, msg: str) -> None:
        with self.lock:
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": msg})
            self.events = self.events[-30:]
            self.rev += 1
            self._persist_locked()

    def set_roles(self, roles: dict[str, str], actor: str = "UI") -> None:
        with self.lock:
            self.last_roles = {str(k): str(v) for k, v in roles.items()}
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": f"更新录包分组 ({len(self.last_roles)})"})
            self.events = self.events[-30:]
            self.rev += 1
            self._persist_locked()

    def list_runs(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for path in sorted(self.log_dir.glob("*.bin")):
            try:
                run = pid_tool.load_dump(path)
                out.append(pid_tool.summarize_run_dict(run))
            except Exception as exc:
                out.append({"name": path.name, "path": str(path), "error": str(exc), "count": 0, "valid_count": 0})
        return out

    def fit(self, body: dict[str, Any]) -> dict[str, Any]:
        actor = str(body.get("actor", "UI"))
        all_names = [r["name"] for r in self.list_runs() if not r.get("error")]
        with self.lock:
            saved_roles = dict(self.last_roles)
            opts = dict(self.last_options)

        train_names = list(body.get("train", []))
        val_names = list(body.get("val", []))
        if not train_names:
            for name in all_names:
                role = saved_roles.get(name, "val" if "val" in name else "train")
                if role == "train":
                    train_names.append(name)
                elif role == "val" and name not in val_names:
                    val_names.append(name)

        train_runs = [pid_tool.load_dump(self.log_dir / name) for name in train_names]
        val_runs = [pid_tool.load_dump(self.log_dir / name) for name in val_names]
        source = str(body.get("source", opts.get("source", "fdb")))
        fixed_p0 = body.get("fixed_p0", opts.get("fixed_p0", None))
        use_lpf = bool(body.get("use_lpf", opts.get("use_lpf", True)))
        lpf_grid = (0.0, 4.0, 8.0, 12.0, 16.0, 24.0) if use_lpf else (0.0,)
        balanced = bool(body.get("balanced", opts.get("balanced", True)))
        huber = bool(body.get("huber", opts.get("huber", True)))
        huber_delta = 5.0 if huber else None

        res = pid_tool.identify_power_model(
            train_runs=train_runs,
            val_runs=val_runs,
            source=source,
            delay_min_ms=-40,
            delay_max_ms=40,
            delay_step_ms=1,
            lpf_tau_grid_ms=lpf_grid,
            fixed_p0=fixed_p0,
            huber_delta=huber_delta,
            balanced=balanced,
        )
        vis = pid_tool.build_visual_payload(train_runs, val_runs, res)
        render_dashboard_markdown(self.list_runs(), vis, self.log_dir)
        with self.lock:
            self.last_fit = vis
            self.last_options = {"source": source, "fixed_p0": fixed_p0, "use_lpf": use_lpf, "balanced": balanced, "huber": huber}
            for n in train_names:
                self.last_roles[n] = "train"
            for n in val_names:
                self.last_roles[n] = "val"
            vm = vis["val_metrics"] or vis["train_metrics"]
            self.events.append(
                {
                    "time": datetime.now().strftime("%H:%M:%S"),
                    "actor": actor,
                    "msg": f"拟合({source}): K1={vis['k1']:.3f} K2={vis['k2']:.5f} P0={vis['p_no_load_w']:.2f}W Δt={vis['delay_ms']:+.0f}ms RMSE={vm['rmse_w']:.2f}W",
                }
            )
            self.events = self.events[-30:]
            self.rev += 1
            self._persist_locked()
        return vis

    def save_reports_to_workspace(self) -> dict[str, str]:
        with self.lock:
            fit = self.last_fit
            roles = dict(self.last_roles)
        if not fit:
            raise RuntimeError("请先完成至少一次拟合再保存报告")
        runs = self.list_runs()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        html_path = self.log_dir / f"report_{stamp}.html"
        html_path.write_text(render_html({"runs": runs, "roles": roles, "fit": fit}), encoding="utf-8")
        md_path = render_dashboard_markdown(runs, fit, self.log_dir)
        self.log_event("UI", f"保存报告 {html_path.name}")
        return {"html": str(html_path), "markdown": str(md_path)}

    def start_pull(self, tag: str, actor: str = "UI", auto_fit: bool = True) -> str:
        safe_tag = "".join(ch for ch in tag if ch.isalnum() or ch in ("_", "-")) or "capture"
        stamp = datetime.now().strftime("%H%M%S")
        out_path = self.log_dir / f"{safe_tag}_{stamp}.bin"
        with self.lock:
            self.job_seq += 1
            job_id = str(self.job_seq)
            self.jobs[job_id] = {
                "done": 0,
                "total": 1,
                "message": "准备拉取...",
                "finished": False,
                "fitted": False,
                "error": None,
            }

        def worker() -> None:
            def on_prog(done: int, total: int, msg: str) -> None:
                with self.lock:
                    self.jobs[job_id].update({"done": done, "total": total, "message": msg})

            try:
                _, run = ep.pull_ccmr_log(out_path, progress_cb=on_prog)
                role = "val" if "val" in safe_tag else "train"
                with self.lock:
                    self.last_roles[out_path.name] = role
                    self.events.append(
                        {
                            "time": datetime.now().strftime("%H:%M:%S"),
                            "actor": actor,
                            "msg": f"拉取 {out_path.name} ({run.header.count}帧, {role})",
                        }
                    )
                    self.events = self.events[-30:]
                    self.rev += 1
                    self._persist_locked()
                fitted = False
                if auto_fit:
                    try:
                        self.fit({"actor": actor})
                        fitted = True
                    except Exception:
                        fitted = False
                with self.lock:
                    self.jobs[job_id]["finished"] = True
                    self.jobs[job_id]["fitted"] = fitted
                    self.jobs[job_id]["file"] = out_path.name
            except Exception as exc:
                self.log_event(actor, f"拉取失败: {exc}")
                with self.lock:
                    self.jobs[job_id]["finished"] = True
                    self.jobs[job_id]["error"] = str(exc)

        threading.Thread(target=worker, daemon=True).start()
        return job_id


def make_handler(ctx: StudioContext):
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

        def _send_html(self, html: str, download_name: str | None = None) -> None:
            raw = html.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store, max-age=0")
            if download_name:
                self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            try:
                if path == "/":
                    self._send_html(render_html(None))
                elif path == "/api/version":
                    self._send_json({"app": "power_id_studio", "version": UI_VERSION})
                elif path == "/api/runs":
                    self._send_json({"runs": ctx.list_runs()})
                elif path == "/api/live":
                    self._send_json(ep.read_live_status())
                elif path == "/api/state":
                    with ctx.lock:
                        self._send_json(
                            {
                                "rev": ctx.rev,
                                "runs": ctx.list_runs(),
                                "roles": ctx.last_roles,
                                "options": ctx.last_options,
                                "fit": ctx.last_fit,
                                "events": ctx.events,
                            }
                        )
                elif path == "/api/export-html":
                    with ctx.lock:
                        embedded = {"runs": ctx.list_runs(), "roles": ctx.last_roles, "fit": ctx.last_fit}
                    self._send_html(render_html(embedded), download_name="chassis_power_id_report.html")
                elif path.startswith("/api/pull/"):
                    job_id = path.split("/")[-1]
                    with ctx.lock:
                        job = ctx.jobs.get(job_id)
                    if not job:
                        self._send_json({"error": "job not found"}, HTTPStatus.NOT_FOUND)
                    else:
                        self._send_json(job)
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
                elif path == "/api/roles":
                    ctx.set_roles(body.get("roles", {}), actor=str(body.get("actor", "UI")))
                    self._send_json({"ok": True, "rev": ctx.rev})
                elif path == "/api/write":
                    actor = str(body.get("actor", "UI"))
                    label = str(body.get("label", "")) or ",".join(body.get("assignments", {}).keys())
                    res = ep.write_variables(
                        body.get("assignments", {}),
                        confirmation_id=body.get("confirmationId"),
                        remember=bool(body.get("remember", False)),
                    )
                    if not res.get("confirmationRequired"):
                        ctx.log_event(actor, f"写 RAM: {label}")
                    self._send_json(res)
                elif path == "/api/watches":
                    res = ep.add_live_watches_to_emberprobe(start_sampling=True, interval_ms=100)
                    ctx.log_event(str(body.get("actor", "UI")), "挂载 EmberProbe 实时曲线")
                    self._send_json(res)
                elif path == "/api/pull":
                    job_id = ctx.start_pull(
                        str(body.get("tag", "capture")),
                        actor=str(body.get("actor", "UI")),
                        auto_fit=bool(body.get("auto_fit", True)),
                    )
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


def export_standalone_report(
    out_html: Path,
    train_files: list[Path],
    val_files: list[Path],
    source: str = "fdb",
    fixed_p0: float | None = None,
    use_lpf: bool = True,
    balanced: bool = True,
) -> dict[str, Any]:
    train_runs = [pid_tool.load_dump(p) for p in train_files]
    val_runs = [pid_tool.load_dump(p) for p in val_files]
    res = pid_tool.identify_power_model(
        train_runs=train_runs,
        val_runs=val_runs,
        source=source,
        lpf_tau_grid_ms=(0.0, 4.0, 8.0, 12.0, 16.0, 24.0) if use_lpf else (0.0,),
        fixed_p0=fixed_p0,
        balanced=balanced,
    )
    vis = pid_tool.build_visual_payload(train_runs, val_runs, res)
    embedded = {
        "runs": [pid_tool.summarize_run_dict(r) for r in train_runs + val_runs],
        "roles": {**{r.path.name: "train" for r in train_runs}, **{r.path.name: "val" for r in val_runs}},
        "fit": vis,
    }
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(render_html(embedded), encoding="utf-8")
    render_dashboard_markdown(embedded["runs"], vis, out_html.parent)
    return vis


def _port_in_use(host: str, port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.25)
        return s.connect_ex((host, port)) == 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="EmberProbe 风格底盘功率模型可视化标定工作台")
    parser.add_argument("--dir", type=Path, default=Path("power_id_logs"), help="录包 .bin 目录（默认 power_id_logs）")
    parser.add_argument("--host", default="127.0.0.1", help="监听地址，默认 127.0.0.1")
    parser.add_argument("--port", type=int, default=8765, help="监听端口，默认 8765")
    parser.add_argument("--open", action="store_true", help="启动后打开系统外部浏览器（VS Code 内使用请勿加此参数）")
    parser.add_argument("--export-html", type=Path, default=None, help="离线直接生成单文件交互 HTML 报告并退出")
    parser.add_argument("--train", nargs="*", type=Path, default=[], help="搭配 --export-html 使用的训练 .bin")
    parser.add_argument("--val", nargs="*", type=Path, default=[], help="搭配 --export-html 使用的验证 .bin")
    parser.add_argument("--source", choices=("fdb", "cmd"), default="fdb")
    args = parser.parse_args(argv)

    if args.export_html is not None:
        if not args.train:
            parser.error("--export-html 需要至少一个 --train .bin 文件")
        vis = export_standalone_report(args.export_html, args.train, args.val, source=args.source)
        print(
            f"已生成离线交互报告: {args.export_html} "
            f"(K1={vis['k1']:.4f}, K2={vis['k2']:.6f}, P0={vis['p_no_load_w']:.3f}, "
            f"Δt={vis['delay_ms']:+.0f}ms, τ_lpf={vis['lpf_tau_ms']:.1f}ms)"
        )
        return 0

    url = f"http://{args.host}:{args.port}/"
    st = check_or_replace_running_server(args.host, args.port, UI_VERSION)
    if st == "same":
        print(f"POWER_ID_STUDIO_READY {url} (already running, v={UI_VERSION})", flush=True)
        return 0
    if st == "stale_legacy":
        print(
            f"WARN: 端口 {args.port} 仍被旧版工作台进程占用，请先关闭旧的「Power ID」后台终端后重试（或执行 pkill -f chassis_power_id_studio.py）",
            flush=True,
        )
        print(f"POWER_ID_STUDIO_READY {url} (legacy running)", flush=True)
        return 0

    ctx = StudioContext(args.dir)
    server = ReusableThreadingHTTPServer((args.host, args.port), make_handler(ctx))
    print(f"POWER_ID_STUDIO_READY {url}", flush=True)
    print(f"在 VS Code 内打开: Ctrl+Shift+P -> Simple Browser: Show -> {url}", flush=True)
    print(f"或打开自动同步看板: {(args.dir / 'DASHBOARD.md')}", flush=True)
    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n已停止工作台。")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
