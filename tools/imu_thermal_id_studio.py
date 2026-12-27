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

UI_VERSION = compute_ui_version(
    Path(__file__).resolve(),
    TOOLS_DIR / "emberprobe_ui_theme.py",
    TOOLS_DIR / "emberprobe_bridge.py",
)

THERMAL_WATCH_VARS = [
    "imu_thermal_id_live.temp_c",
    "imu_thermal_id_live.gyr_mean_z",
    "imu_thermal_id_live.gyr_std_max",
    "imu_thermal_id_live.heater_out",
    "imu_thermal_id_live.progress_pct",
]

CALIB_WATCH_VARS = [
    "imu_calib_live.temp_c",
    "imu_calib_live.gyr_std_max",
    "imu_calib_live.acc_std_max",
    "imu_calib_live.bias_z",
    "imu_calib_live.progress_pct",
]


def read_thermal_live_status() -> dict[str, Any]:
    res = ep.read_variables(["imu_thermal_id_live", "imu_thermal_id_ctrl", "imu_calib_live"])
    values = res.get("values", {}) if isinstance(res, dict) else {}
    live = ep._extract_struct_fields(values.get("imu_thermal_id_live", {}))
    ctrl = ep._extract_struct_fields(values.get("imu_thermal_id_ctrl", {}))
    calib = ep._extract_struct_fields(values.get("imu_calib_live", {}))
    if not live and not ctrl and not calib:
        verrs = res.get("variableErrors", []) if isinstance(res, dict) else []
        if verrs and isinstance(verrs[0], dict):
            raise ep.EmberProbeError(
                str(verrs[0].get("message") or "无法读取温漂或静止零偏标定变量（请确认已开启 IMU_THERMAL_ID_ENABLE 或 CAL_ON_STARTUP）"),
                {"ok": False, "error": verrs[0]},
            )
    return {
        "firmwareConsistency": ep._normalize_firmware_consistency(res.get("firmwareConsistency")),
        "warnings": res.get("warnings", []),
        "live": live,
        "ctrl": ctrl,
        "calib": calib,
        "hasThermal": bool(live or ctrl),
        "hasCalib": bool(calib),
    }


def add_thermal_watches_to_emberprobe(start_sampling: bool = True, interval_ms: int = 250) -> dict[str, Any]:
    watch_vars: list[str] = []
    try:
        st = read_thermal_live_status()
        if st.get("hasThermal"):
            watch_vars.extend(THERMAL_WATCH_VARS)
        if st.get("hasCalib"):
            watch_vars.extend(CALIB_WATCH_VARS)
    except Exception:
        pass
    if not watch_vars:
        watch_vars = list(THERMAL_WATCH_VARS)
    return ep.add_watches_and_start_sampling(
        watch_vars,
        start_sampling=start_sampling,
        interval_ms=interval_ms,
        destination="both",
    )


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>EmberProbe · IMU Calib &amp; Thermal ID</title>
<style>
__EMBERPROBE_BASE_CSS__
.bias-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(250px,100%),1fr));gap:8px;align-items:stretch}
.bias-grid>*,.ci-grid>*{min-width:0}
.ci-grid{display:grid;grid-template-columns:minmax(210px,280px) minmax(0,1fr);gap:8px;align-items:start}
.manual-box{margin-top:6px;padding:5px 6px;border-radius:3px;background:var(--panel);border:1px solid var(--border-subtle)}
.manual-box summary{cursor:pointer;font-size:10.5px;color:var(--muted);user-select:none}
.manual-box[open] summary{margin-bottom:5px;color:var(--text)}
@media (max-width:1120px){.ci-grid{grid-template-columns:minmax(0,1fr)}}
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
    <span>IMU Calib / Thermal</span>
    <span id="modeBadge" class="tag b-ember"><span class="led led-ember"></span>LIVE</span>
    <span id="elfBadge" class="tag" style="cursor:pointer" title="点击立即刷新/重连板端" onclick="manualReconnect()"><span class="led led-idle"></span>未连接</span>
  </div>

  <div class="toolbar-actions" id="topActions">
    <span id="autoStageBadge" class="tag b-ember" title="板端全自动平滑斜坡扫温状态">自动扫温 · 待连接</span>
    <button id="btnCmdStart" class="btn-ember" onclick="sendCmd(1)" title="清空旧缓冲并从当前冷机温度重新启动全自动往返扫温">重新自动扫温</button>
    <button id="btnCmdStop" onclick="sendCmd(2)" title="提前冻结当前录制到 DONE（触发自动拉取与拟合）">提前冻结</button>
    <button class="btn-ok" id="btnPull" onclick="pullLog()" title="手动立即无线切片拉取 imu_thermal_id_log">拉取</button>
    <span class="sep"></span>
    <button class="btn-ghost" onclick="addEmberWatches()" title="挂载温漂实时变量到 EmberProbe 曲线">挂载曲线</button>
    <button class="btn-ghost" onclick="exportHtmlReport()" title="保存离线报告并刷新 DASHBOARD.md">保存报告</button>
    <button class="btn-ghost" id="btnClearView" onclick="openClearModal()" title="清空上一次标定的画布残留或清理历史录包">清空历史</button>
  </div>
</header>

<!-- 2. 单行 6 节链路遥测条 -->
<div class="pipeline" id="pipelineBar">
  <div class="stage" id="st1" title="陀螺静止判据（gyr_std_max ≤ 0.0175 rad/s）与加速度冲击"><span class="led led-idle"></span><span class="stage-k">静止判据</span><span class="stage-v">--</span></div>
  <div class="stage" id="st2" title="片上温度、目标温度与加热器输出"><span class="led led-idle"></span><span class="stage-k">温度/加热</span><span class="stage-v">--</span></div>
  <div class="stage" id="st3" title="CCMRAM 录包状态与容量进度（上限 1400 窗）"><span class="led led-idle"></span><span class="stage-k">CCMRAM</span><span class="stage-v">--</span></div>
  <div class="stage clickable" id="st4" onclick="manualReconnect()" title="EmberProbe MCP / DAPLink 连接状态（点击立即重连）"><span class="led led-idle"></span><span class="stage-k">DAPLink</span><span class="stage-v">检测中...</span></div>
  <div class="stage clickable" id="st5" onclick="soloOrFocus('scatter')" title="点击聚焦温漂散点与回滞窗口"><span class="led led-idle"></span><span class="stage-k">温跨/对齐</span><span class="stage-v">--</span></div>
  <div class="stage clickable" id="st6" onclick="soloOrFocus('ci')" title="点击聚焦三轴 95% CI 门控窗口"><span class="led led-idle"></span><span class="stage-k">门控结论</span><span class="stage-v">--</span></div>
</div>

<!-- 2.5 连接故障诊断与自动重连横幅 -->
<div class="conn-banner hidden" id="connBanner" role="alert">
  <div class="conn-main">
    <span class="tag b-err" id="connCode">DISCONNECTED</span>
    <span class="conn-title" id="connTitle">板端连接失败</span>
    <span class="conn-reason" id="connReason">--</span>
    <span class="conn-hint" id="connHint"></span>
  </div>
  <div class="conn-actions">
    <span class="conn-retry" id="connRetryInfo"></span>
    <button class="btn-ember btn-mini" id="btnReconnectNow" onclick="manualReconnect()">立即重连</button>
    <button class="btn-ghost btn-mini" id="btnToggleAutoRetry" onclick="toggleAutoRetry()">暂停自动重连</button>
  </div>
</div>

<!-- 3. 主工作台 -->
<div class="workbench">
  <main class="chart-stage">
    <div class="scope-bar">
      <div class="row" style="gap:5px;flex-wrap:nowrap">
        <div class="seg-group" title="快捷布局预设（快捷键 1-5）">
          <button class="seg-btn active" data-preset="all" onclick="applyPreset('all')">总览</button>
          <button class="seg-btn" data-preset="bias" onclick="applyPreset('bias')">零偏</button>
          <button class="seg-btn" data-preset="wave" onclick="applyPreset('wave')">时序</button>
          <button class="seg-btn" data-preset="scatter" onclick="applyPreset('scatter')">回滞</button>
          <button class="seg-btn" data-preset="ci" onclick="applyPreset('ci')">门控</button>
        </div>

        <div class="seg-group" title="自由勾选窗口组合（支持拖拽标题栏排序、拖拽底边调高）">
          <button class="win-chip on" data-win="bias" onclick="toggleWindow('bias')"><span class="wdot"></span>零偏</button>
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
        <!-- 窗口 0：恒温点静止零偏校准（CAL_ON_STARTUP） -->
        <section class="plot-panel span-2" id="panelBias" data-win="bias">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>静止零偏校准 · CAL_ON_STARTUP</span>
            <div class="plot-actions">
              <span id="biasStageBadge" class="tag">未启用</span>
              <span id="biasStatusBadge" class="tag">--</span>
              <button class="btn-ghost btn-mini" onclick="copyBiasMacros()" title="复制 GYR_BIAS_X/Y/Z C 宏">复制宏</button>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('bias')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('bias')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('bias')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="step-strip" id="biasSteps">
              <div class="step-pill" id="bsSelf"><span>1. 静态自检</span><span id="bsSelfVal">--</span></div>
              <div class="step-pill" id="bsWarm"><span>2. 恒温预热</span><span id="bsWarmVal">--</span></div>
              <div class="step-pill" id="bsSamp"><span>3. 10s 采样</span><span id="bsSampVal">--</span></div>
              <div class="step-pill" id="bsDone"><span>4. 交接正式</span><span id="bsDoneVal">--</span></div>
            </div>
            <div class="gauge-box" style="margin:0 0 4px">
              <div class="gauge-hd"><span id="biasGaugeLabel">静止零偏进度（开启 CAL_ON_STARTUP 后自动监测）</span><span id="biasGaugePct">0%</span></div>
              <div class="wf-prog-wrap"><div class="wf-prog-bar" id="biasProgress"></div></div>
            </div>
            <div class="bias-grid">
              <div style="display:flex;flex-direction:column;gap:4px">
                <div class="canvas-well"><canvas id="cvBias"></canvas></div>
                <div class="sub-bar">
                  <span id="biasLiveMeta">T -- °C · σ_g -- · σ_a --</span>
                  <span id="biasHistCnt">实时轨迹 0 点</span>
                </div>
              </div>
              <div style="display:flex;flex-direction:column;gap:5px;justify-content:space-between">
                <div class="param-grid">
                  <div class="param-cell"><span class="pl">BIAS_X</span><span class="pv" id="biasOutX">--</span><span class="pu">rad/s</span></div>
                  <div class="param-cell"><span class="pl">BIAS_Y</span><span class="pv" id="biasOutY">--</span><span class="pu">rad/s</span></div>
                  <div class="param-cell"><span class="pl">BIAS_Z</span><span class="pv" id="biasOutZ">--</span><span class="pu">rad/s</span></div>
                </div>
                <pre class="code" id="biasMacroBox" style="margin:0;min-height:66px"><span class="tok-cmt">// 开启 user/calib/calib_config.h 中 CAL_ON_STARTUP=1U 并轮询查看</span></pre>
                <div class="toast" id="biasToast" style="margin:0"></div>
              </div>
            </div>
          </div>
          <div class="h-resize" data-resize="bias" title="上下拖拽调整零偏轨迹高度"></div>
        </section>

        <!-- 窗口 1：扫温与三轴陀螺时序示波 -->
        <section class="plot-panel span-2" id="panelWave" data-win="wave">
          <div class="plot-hd" draggable="true">
            <span class="plot-title"><span class="plot-grip">⋮⋮</span>扫温与陀螺时序</span>
            <div class="plot-actions">
              <div class="seg-group" title="切换实时流波形与已拉取拟合波形">
                <button class="seg-btn active" data-wsrc="auto" onclick="setWaveSource('auto')">自动</button>
                <button class="seg-btn" data-wsrc="live" onclick="setWaveSource('live')">实时</button>
                <button class="seg-btn" data-wsrc="fit" onclick="setWaveSource('fit')">拟合</button>
              </div>
              <span id="waveAutoBadge" class="tag">待机</span>
              <span id="cursorTimeBadge" class="tag">t=--</span>
              <button class="icon-btn" data-act="span" onclick="togglePanelSpan('wave')" title="切换跨列 / 半宽">⇄</button>
              <button class="icon-btn" data-act="solo" onclick="togglePanelSolo('wave')" title="独显 / 还原">⤢</button>
              <button class="icon-btn" onclick="toggleWindow('wave')" title="隐藏窗口">×</button>
            </div>
          </div>
          <div class="plot-bd">
            <div class="step-strip" id="thermalAutoSteps">
              <div class="step-pill" id="tsColdHold"><span>1. 冷机基线 0%PWM</span><span id="tsColdHoldVal">20 s</span></div>
              <div class="step-pill" id="tsRampUp"><span>2. 低温加密升温 ↗52°C</span><span id="tsRampUpVal">+0.08/0.14</span></div>
              <div class="step-pill" id="tsSoak"><span>3. 顶部保温 52°C</span><span id="tsSoakVal">30 s</span></div>
              <div class="step-pill" id="tsRampDown"><span>4. 慢降温回低温区 ↘</span><span id="tsRampDownVal">至 T0+3°C</span></div>
              <div class="step-pill" id="tsAutoDone"><span>5. 自动冻结拟合</span><span id="tsAutoDoneVal">恢复 40°C</span></div>
            </div>
            <div class="gauge-box" id="thermalAutoGauge" style="margin:0 0 4px">
              <div class="gauge-hd">
                <span id="thermalAutoLabel">全自动扫温进度（先记录加热前冷机温度，再扫至 52°C 并回落低温区）</span>
                <span id="thermalAutoPct">0% · --</span>
              </div>
              <div class="wf-prog-wrap" title="0-6% 加热前冷机静置 | 6-44% 低温加密升温至52°C | 44-50% 顶部保温 | 50-96% 慢降温回低温区 | 96-100% 自动拟合">
                <div class="wf-prog-bar" id="thermalAutoBar"></div>
                <span class="wf-prog-tick" style="left:6%"></span>
                <span class="wf-prog-tick" style="left:44%"></span>
                <span class="wf-prog-tick" style="left:50%"></span>
                <span class="wf-prog-tick" style="left:96%"></span>
              </div>
            </div>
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
                <span style="color:var(--info)">■ 降温段(PID慢降)</span>
              </div>
            </div>

            <div class="canvas-well" id="wellGyr">
              <canvas id="cvGyr" class="scope-interactive"></canvas>
              <div class="scope-hud" id="scopeHud"></div>
            </div>

            <div id="tempBlock">
              <div class="inner-sash" id="tempSash" title="上下拖拽调整陀螺与温度高度比例"></div>
              <div class="sub-bar" style="margin:2px 0 3px">
                <span>温度 <span style="color:var(--ember-hi)">T(°C)</span> · 期望 <span style="color:var(--ok)">--T_ref</span> · 加热 <span style="color:var(--ch-k2)">PWM(%)</span></span>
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
          <div class="plot-bd ci-grid">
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
            <input type="checkbox" id="chkPoll" checked onchange="togglePoll()">轮询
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
        <div class="row" style="justify-content:space-between;margin-bottom:5px;padding-bottom:4px;border-bottom:1px solid var(--border-subtle)">
          <label class="row" style="gap:4px;font-size:10.5px;color:var(--ok);cursor:pointer" title="板端自动扫温冻结 (DONE) 后自动拉取并拟合全部温漂曲线">
            <input type="checkbox" id="chkAutoFit" checked>扫完自动拉取并拟合
          </label>
          <input id="inpTag" value="sweep" style="width:62px;height:20px;font-size:10.5px" title="手动拉取录包文件名前缀">
        </div>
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
        <details class="manual-box">
          <summary>手动温度覆盖 / 退出任务（点击将退出自动斜坡）</summary>
          <div class="row" style="gap:4px">
            <input id="inpTargetC" type="number" step="1" min="-1" max="55" value="52" style="width:52px" title="目标温度 °C（0=自然降温，<0=恢复默认，15..55=恒温）">
            <button class="btn-mini" onclick="setTargetTemp(Number(document.getElementById('inpTargetC').value))">设温</button>
            <button class="btn-mini" onclick="setTargetTemp(0)">自然降温</button>
            <button class="btn-mini" onclick="setTargetTemp(-1)">恢复40°C</button>
            <button class="btn-ghost btn-mini" onclick="sendCmd(3)">退出</button>
          </div>
        </details>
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
            <select id="optFitMaxTemp" style="flex:1" onchange="markOptionsDirty()" title="优先聚焦正式工况低温升温段拟合，同时保留 42~52°C 全温区散点与斜率对照">
              <option value="42" selected>拟合段: 低温工作区 ≤42°C (推荐)</option>
              <option value="40">拟合段: 严格工作区 ≤40°C</option>
              <option value="">拟合段: 全温区 (含 42~52°C)</option>
            </select>
          </div>
          <div class="row" style="margin-bottom:5px">
            <select id="optAlign" style="flex:1" onchange="markOptionsDirty()" title="0.78 Hz 温度与 1 kHz 陀螺对齐方式">
              <option value="shift" selected>对齐: shift (-0.76s ZOH)</option>
              <option value="edge">对齐: edge (1.28s 跳变沿)</option>
            </select>
            <input id="optRefTemp" type="number" step="0.5" placeholder="T_ref °C" style="width:78px" oninput="markOptionsDirty()" title="参考温度（留空取文件头 TEMP_TARGET_C=40°C）">
          </div>
        </div>
        <div class="run-meta" id="coldBaselineInfo" style="margin-bottom:5px">冷机起点基线：待拟合</div>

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
    <span style="color:var(--dim)">1-5 预设 · B 侧栏 · 滚轮缩放 · 点击冻结</span>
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

<div class="modal-bg" id="clearModal" onclick="if(event.target===this) closeClearModal()">
  <div class="modal" role="dialog" aria-modal="true" style="max-width:440px">
    <div class="modal-hd">
      <span style="font-size:12px;font-weight:600;color:var(--text-bright)">清空标定画面与历史残留</span>
      <button class="btn-ghost btn-mini" onclick="closeClearModal()">✕</button>
    </div>
    <div class="modal-bd" style="font-size:11.5px;line-height:1.6;color:var(--text)">
      <p style="margin:0 0 8px">当前 <code style="color:var(--ember-hi)">thermal_id_logs/</code> 中有 <b id="clearBinCount">0</b> 个历史录包。</p>
      <ul style="margin:0;padding-left:16px;color:var(--muted)">
        <li><b>仅清空画面</b>：清除当前全部曲线、散点、实时轨迹与拟合结果，<b>保留</b>磁盘 <code>.bin</code> 录包。</li>
        <li><b>彻底清理目录</b>：删除历史 <code>.bin</code>、<code>DASHBOARD.md</code> 与 <code>_charts/*.svg</code>（保留已归档离线 HTML 报告），从零开始新一轮标定。</li>
      </ul>
    </div>
    <div class="modal-ft">
      <button onclick="closeClearModal()">取消</button>
      <button class="btn-ember" onclick="executeClear(false)">仅清空画面</button>
      <button class="btn-danger" onclick="executeClear(true)">彻底清理录包与画面</button>
    </div>
  </div>
</div>

<script>
const EMBEDDED_REPORT = __EMBEDDED_JSON__;
const IS_STATIC = EMBEDDED_REPORT !== null;
const LAYOUT_KEY = "emberprobe_thermal_id_layout_v3";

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
  visible: { wave: true, scatter: true, grad: true, ci: true, bias: true },
  showTemp: true,
  spans: { wave: true, scatter: false, grad: false, ci: true, bias: true },
  order: ["wave", "scatter", "grad", "ci", "bias"],
  heights: { wave: 210, temp: 96, scatter: 195, grad: 195, ci: 185, bias: 130 },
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
      order: Array.isArray(saved.order) && saved.order.length === 5 ? saved.order : base.order
    };
  } catch (_) { return base; }
}

const state = {
  live: null,
  calibHistory: [],
  liveSeries: { runId: -1, t0Tick: null, lastTick: -1, t_s: [], gyr_x: [], gyr_y: [], gyr_z: [], temp: [], target: [], heater_pct: [], cool: [] },
  waveSource: "auto",
  thermalTracker: { runId: -1, coldHoldStartMs: null, coldStartC: null, soakStartMs: null, coolStartC: null, lastAst: -1 },
  sawThermalRecording: false,
  autoPullInFlight: false,
  autoPulledKey: (() => { try { return sessionStorage.getItem("thermal_auto_pulled_key") || ""; } catch (_) { return ""; } })(),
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
  conn: {
    status: "idle", code: "", message: "", suggestedAction: "",
    attempts: 0, autoRetry: true, inFlight: false,
    retryAtMs: 0, retryTimer: null, countdownTimer: null, studioOffline: false
  },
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

  const ids = { bias: "panelBias", wave: "panelWave", scatter: "panelScatter", grad: "panelGrad", ci: "panelCi" };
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
  if (preset === "all") { L.visible = { bias: true, wave: true, scatter: true, grad: true, ci: true }; L.spans = { bias: true, wave: true, scatter: false, grad: false, ci: true }; }
  else if (preset === "bias") { L.visible = { bias: true, wave: false, scatter: false, grad: false, ci: false }; L.spans.bias = true; }
  else if (preset === "wave") { L.visible = { bias: false, wave: true, scatter: false, grad: false, ci: false }; L.spans.wave = true; }
  else if (preset === "scatter") { L.visible = { bias: false, wave: false, scatter: true, grad: true, ci: false }; L.spans.scatter = false; L.spans.grad = false; }
  else if (preset === "ci") { L.visible = { bias: false, wave: false, scatter: false, grad: false, ci: true }; L.spans.ci = true; }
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
  const map = { bias: "panelBias", wave: "panelWave", scatter: "panelScatter", grad: "panelGrad", ci: "panelCi" };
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
  let r;
  try {
    r = await fetch(path, { headers: { "Content-Type": "application/json" }, ...opts });
  } catch (netErr) {
    const err = new Error("无法连接本地 Thermal ID 工作台服务（网络中断或后台服务已停止）");
    err.code = "STUDIO_UNREACHABLE";
    err.likelyCause = "本地 Python 工作台 HTTP 服务未响应。";
    err.suggestedActions = ["确认 imu_thermal_id_studio.py 正在运行，页面将自动重连。"];
    err.isNetworkError = true;
    throw err;
  }
  let data = {};
  try { data = await r.json(); } catch (_) { data = { error: r.statusText || `HTTP ${r.status}` }; }
  if (!r.ok && !data.confirmationRequired) {
    const err = new Error(data.error || r.statusText || `HTTP ${r.status}`);
    err.code = data.code || data.diagnostic?.error?.code || `HTTP_${r.status}`;
    err.likelyCause = data.likelyCause || data.diagnostic?.error?.likelyCause || "";
    err.suggestedActions = Array.isArray(data.suggestedActions)
      ? data.suggestedActions
      : (Array.isArray(data.diagnostic?.error?.suggestedActions) ? data.diagnostic.error.suggestedActions : []);
    throw err;
  }
  return data;
}
function setStage(id, level, text, title = null) {
  const el = document.getElementById(id);
  if (!el) return;
  el.querySelector(".led").className = "led led-" + level;
  el.querySelector(".stage-v").textContent = text;
  if (title !== null) el.title = title;
}
function clearReconnectTimers() {
  if (state.conn.retryTimer) { clearTimeout(state.conn.retryTimer); state.conn.retryTimer = null; }
  if (state.conn.countdownTimer) { clearInterval(state.conn.countdownTimer); state.conn.countdownTimer = null; }
  state.conn.retryAtMs = 0;
}
function formatErrorHint(e) {
  const code = e?.code || "CONNECT_ERROR";
  const msg = e?.message || String(e || "未知错误");
  const cause = e?.likelyCause || "";
  const action = Array.isArray(e?.suggestedActions) && e.suggestedActions.length ? e.suggestedActions[0] : "";
  const parts = [];
  if (cause && cause !== msg) parts.push(cause);
  if (action) parts.push("建议: " + action);
  return { code, msg, hint: parts.join(" · ") };
}
function updateConnBanner() {
  const banner = document.getElementById("connBanner");
  if (!banner || IS_STATIC) return;
  const C = state.conn;
  const show = C.studioOffline || C.status === "error" || (C.status === "connecting" && C.attempts > 0);
  banner.classList.toggle("hidden", !show);
  if (!show) return;
  const isReconnecting = C.status === "connecting";
  banner.classList.toggle("reconnecting", isReconnecting);
  const codeEl = document.getElementById("connCode");
  codeEl.textContent = C.code || "DISCONNECTED";
  codeEl.className = "tag " + (isReconnecting ? "b-ember" : "b-err");
  document.getElementById("connTitle").textContent = C.studioOffline
    ? (isReconnecting ? "正在重连工作台服务..." : "工作台服务断开")
    : (isReconnecting ? `正在重连 EmberProbe (第 ${C.attempts + 1} 次)...` : "Thermal ID 连接失败");
  document.getElementById("connReason").textContent = C.message || "未获取到板端遥测";
  document.getElementById("connHint").textContent = C.suggestedAction || "";
  const retryEl = document.getElementById("connRetryInfo");
  if (isReconnecting) retryEl.textContent = "正在尝试连接...";
  else if (!C.autoRetry) retryEl.textContent = `已失败 ${C.attempts} 次 · 自动重连已暂停`;
  else if (C.retryAtMs > Date.now()) retryEl.textContent = `已失败 ${C.attempts} 次 · ${Math.max(1, Math.ceil((C.retryAtMs - Date.now()) / 1000))}s 后自动重连`;
  else retryEl.textContent = `已失败 ${C.attempts} 次`;
  document.getElementById("btnReconnectNow").disabled = isReconnecting;
  document.getElementById("btnToggleAutoRetry").textContent = C.autoRetry ? "暂停自动重连" : "开启自动重连";
}
function scheduleAutoReconnect() {
  clearReconnectTimers();
  const C = state.conn;
  if (IS_STATIC || !C.autoRetry || state.pollTimer) { updateConnBanner(); return; }
  const sec = [2, 3, 5, 8, 10][Math.min(Math.max(0, C.attempts - 1), 4)];
  C.retryAtMs = Date.now() + sec * 1000;
  updateConnBanner();
  C.countdownTimer = setInterval(() => { if (C.status !== "connected" && C.status !== "connecting") updateConnBanner(); }, 500);
  C.retryTimer = setTimeout(() => { clearReconnectTimers(); pollLive({ resetSession: C.attempts >= 2 && (C.attempts % 3 === 0) }); }, sec * 1000);
}
function toggleAutoRetry() {
  state.conn.autoRetry = !state.conn.autoRetry;
  if (state.conn.autoRetry && state.conn.status === "error") scheduleAutoReconnect();
  else { clearReconnectTimers(); updateConnBanner(); }
}
function manualReconnect() {
  if (IS_STATIC) return;
  clearReconnectTimers();
  state.conn.autoRetry = true;
  pollLive({ manual: true, resetSession: true });
}
function updatePipeline() {
  const L = state.live?.live, C = state.live?.ctrl, B = state.live?.calib;
  const hasThermal = Boolean(state.live?.hasThermal && L && Object.keys(L).length);
  const hasCalib = Boolean(state.live?.hasCalib && B && Object.keys(B).length);
  if (hasThermal) {
    const f = Number(L.flags || 0);
    const stdOk = Number(L.gyr_std_max || 0) <= 0.0175 && (f & 16) === 0;
    const tempOk = (f & 1) !== 0 && (f & 4) === 0;
    const ast = Number(L.auto_stage ?? 0);
    const arrow = ast === 1 ? "↗" : (ast === 2 ? "═" : (ast === 3 ? "↘" : "→"));
    const autoShort = ["手动", "升温↗", "保温═", "慢降↘", "完成"];
    setStage("st1", stdOk ? "ok" : "warn", `σ=${Number(L.gyr_std_max || 0).toFixed(4)}`);
    setStage("st2", tempOk ? "ok" : "err", `${Number(L.temp_c || 0).toFixed(1)}${arrow}${Number(L.target_temp_c || 0).toFixed(1)}°C`);
    const st = Number(L.state ?? C?.state ?? 0);
    setStage("st3", st === 1 ? "ember led-pulse" : (st === 2 ? "ok" : "idle"), `${autoShort[ast] || "REC"} ${L.progress_pct || 0}%`);
    const cons = state.live.firmwareConsistency || "unknown";
    setStage("st4", cons === "mismatch" ? "err" : "ok", cons === "mismatch" ? "ELF 失配!" : cons);
  } else if (hasCalib) {
    const st = Number(B.stage || 0);
    const stNames = ["IDLE", "自检", "预热", "采样", "完成", "失败"];
    const stdOk = Number(B.gyr_std_max || 0) <= 0.0175 && Number(B.acc_std_max || 0) <= 0.15;
    setStage("st1", st === 5 ? "err" : (stdOk ? "ok" : "warn"), `σ=${Number(B.gyr_std_max || 0).toFixed(4)}`);
    setStage("st2", st === 5 ? "err" : "ok", `${Number(B.temp_c || 0).toFixed(1)}→${Number(B.target_temp_c || 40).toFixed(0)}°C`);
    setStage("st3", (st === 1 || st === 2 || st === 3) ? "ember led-pulse" : (st === 4 ? "ok" : (st === 5 ? "err" : "idle")), `零偏 ${stNames[st] || st} ${B.progress_pct || 0}%`);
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

const CALIB_STAGE_NAMES = ["IDLE", "自检中", "恒温预热", "静止采样", "已完成(正式工况)", "失败(已回退)"];
const CALIB_STATUS_NAMES = {
  0: "CAL_OK 通过",
  1: "CAL_BUSY 进行中",
  2: "CAL_GYR_MOTION 陀螺晃动",
  3: "CAL_GYR_NOISE 振动超限",
  4: "CAL_ACC_MOTION 加速度冲击",
  5: "CAL_TEMP 温度超时/漂移",
  6: "CAL_GAP DRDY中断超时",
  7: "CAL_INVALID 自检/初始化失败"
};

function buildBiasMacrosText(B) {
  const bx = Number(B.bias_x || 0), by = Number(B.bias_y || 0), bz = Number(B.bias_z || 0);
  const rt = Number(B.ref_temp_c || B.temp_c || 0);
  const gs = Number(B.gyr_std_max || 0), as = Number(B.acc_std_max || 0);
  return [
    `/* 恒温点 ${rt.toFixed(2)}°C 静止零偏校准 (gyr_std=${gs.toFixed(4)} rad/s, acc_std=${as.toFixed(3)} m/s²) */`,
    `#define GYR_BIAS_X     ${bx.toFixed(6)}f`,
    `#define GYR_BIAS_Y     ${by.toFixed(6)}f`,
    `#define GYR_BIAS_Z     ${bz.toFixed(6)}f`
  ].join("\n");
}

function copyBiasMacros() {
  const B = state.live?.calib;
  if (!B || !Object.keys(B).length) { setToast("biasToast", "当前固件未启用 CAL_ON_STARTUP 或暂无数据", "warn"); return; }
  const txt = buildBiasMacrosText(B);
  if (navigator.clipboard?.writeText) navigator.clipboard.writeText(txt).then(() => setToast("biasToast", "已复制 GYR_BIAS_X/Y/Z 宏", "ok"));
}

function renderCalibLive() {
  const B = state.live?.calib;
  const hasCalib = Boolean(state.live?.hasCalib && B && Object.keys(B).length);
  const stageBadge = document.getElementById("biasStageBadge");
  const statusBadge = document.getElementById("biasStatusBadge");
  if (!hasCalib) {
    stageBadge.className = "tag"; stageBadge.textContent = "未启用";
    statusBadge.className = "tag"; statusBadge.textContent = "CAL_ON_STARTUP=0";
    document.getElementById("biasGaugeLabel").textContent = "当前固件未开启 CAL_ON_STARTUP（仅温漂模式）";
    document.getElementById("biasGaugePct").textContent = "--";
    document.getElementById("biasProgress").style.width = "0%";
    drawBias();
    return;
  }

  const st = Number(B.stage || 0);
  const lastSt = Number(B.last_status ?? 1);
  const pct = Math.max(0, Math.min(100, Number(B.progress_pct || 0)));
  const tempC = Number(B.temp_c || 0), targetC = Number(B.target_temp_c || 40);
  const stableN = Number(B.stable_n || 0), stableT = Number(B.stable_target || 10);
  const sampN = Number(B.sample_count || 0), sampT = Number(B.sample_target || 10000);
  const gStd = Number(B.gyr_std_max || 0), aStd = Number(B.acc_std_max || 0);
  const bx = Number(B.bias_x || 0), by = Number(B.bias_y || 0), bz = Number(B.bias_z || 0);

  stageBadge.className = "tag " + (st === 4 ? "b-ok" : (st === 5 ? "b-err" : (st >= 1 ? "b-ember" : "")));
  stageBadge.textContent = CALIB_STAGE_NAMES[st] || `STAGE ${st}`;
  statusBadge.className = "tag " + (lastSt === 0 ? "b-ok" : (lastSt >= 2 ? "b-err" : "b-info"));
  statusBadge.textContent = CALIB_STATUS_NAMES[lastSt] || `status=${lastSt}`;

  const setStep = (id, cls, val) => {
    const el = document.getElementById(id);
    el.className = "step-pill" + (cls ? " " + cls : "");
    document.getElementById(id + "Val").textContent = val;
  };
  setStep("bsSelf", st === 1 ? "active" : (Number(B.selftest_ok) ? "done" : (st === 5 ? "fail" : "")), Number(B.selftest_ok) ? "OK" : (st === 1 ? "运行" : "--"));
  setStep("bsWarm", st === 2 ? "active" : (st >= 3 && st !== 5 ? "done" : (st === 5 && sampN === 0 ? "fail" : "")), `${stableN}/${stableT}`);
  setStep("bsSamp", st === 3 ? "active" : (st === 4 ? "done" : (st === 5 && sampN > 0 ? "fail" : "")), `${sampN}/${sampT}`);
  setStep("bsDone", st === 4 ? "done" : (st === 5 ? "fail" : ""), st === 4 ? "正式运行" : (st === 5 ? "回退固定" : "待交接"));

  const bar = document.getElementById("biasProgress");
  bar.style.width = `${pct}%`;
  bar.classList.toggle("ok", st === 4);
  document.getElementById("biasGaugeLabel").textContent = st === 4
    ? `校准完成 @ ${Number(B.ref_temp_c || tempC).toFixed(2)}°C（已交接 INS_Task）`
    : (st === 5 ? `校准失败：${CALIB_STATUS_NAMES[lastSt] || lastSt}` : `T=${tempC.toFixed(2)}/${targetC.toFixed(1)}°C · 稳定 ${stableN}/${stableT} · 采样 ${sampN}/${sampT}`);
  document.getElementById("biasGaugePct").textContent = `${pct}%`;

  document.getElementById("biasOutX").textContent = bx.toFixed(5);
  document.getElementById("biasOutY").textContent = by.toFixed(5);
  document.getElementById("biasOutZ").textContent = bz.toFixed(5);
  document.getElementById("biasLiveMeta").textContent = `T ${tempC.toFixed(2)}°C · σ_g ${gStd.toFixed(4)} (≤0.0175) · σ_a ${aStd.toFixed(3)} (≤0.15)`;
  document.getElementById("biasMacroBox").textContent = buildBiasMacrosText(B);

  const tick = Number(B.tick_ms || 0);
  const lastPt = state.calibHistory[state.calibHistory.length - 1];
  if (!lastPt || tick !== lastPt.tick || st !== lastPt.stage || sampN !== lastPt.sampN) {
    if (lastPt && tick > 0 && tick < lastPt.tick) state.calibHistory = [];
    state.calibHistory.push({ tick, t: state.calibHistory.length, temp: tempC, bx, by, bz, stage: st, sampN });
    if (state.calibHistory.length > 240) state.calibHistory.shift();
  }
  document.getElementById("biasHistCnt").textContent = `实时轨迹 ${state.calibHistory.length} 点`;
  drawBias();
}

function renderLive() {
  const L = state.live?.live, C = state.live?.ctrl;
  const hasThermal = Boolean(state.live?.hasThermal && L && Object.keys(L).length);
  const cons = state.live?.firmwareConsistency || "unknown";
  const badge = document.getElementById("elfBadge");
  badge.className = "tag " + (cons === "mismatch" ? "b-err" : "b-ok");
  badge.innerHTML = `<span class="led ${cons === "mismatch" ? "led-err" : "led-ok"}"></span>${cons === "mismatch" ? "ELF 失配" : escapeHtml(cons)}`;
  document.getElementById("pollLed").className = "led led-ok" + (state.pollTimer ? " led-pulse" : "");

  renderCalibLive();

  if (hasThermal) {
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
    const ast = Number(L.auto_stage ?? 0);
    const autoLong = {
      0: "手动控制",
      5: "自动 · 冷机基线 0%PWM",
      1: "自动 · 低温加密升温 ↗",
      2: "自动 · 52°C 保温 30s",
      3: "自动 · 慢降温回低温区 ↘",
      4: "自动 · 扫温完成"
    };
    const autoCls = ast === 4 ? "b-ok" : (ast === 5 ? "b-info" : (ast >= 1 ? "b-ember" : "b-info"));
    const ab = document.getElementById("autoStageBadge");
    if (ab) { ab.className = "tag " + autoCls; ab.textContent = autoLong[ast] || stNames[st] || "--"; }
    const wb = document.getElementById("waveAutoBadge");
    if (wb) { wb.className = "tag " + autoCls; wb.textContent = autoLong[ast] || "--"; }
    const setTS = (id, cls, val) => {
      const el = document.getElementById(id);
      if (!el) return;
      el.className = "step-pill" + (cls ? " " + cls : "");
      const vEl = document.getElementById(id + "Val");
      if (vEl && val !== undefined) vEl.textContent = val;
    };
    const runId = Number(C?.run_id ?? 0);
    const curTemp = Number(L.temp_c || 0);
    const curTarget = Number(L.target_temp_c || 0);
    const pwmPct = Math.round(Math.max(0, Math.min(100, Number(L.heater_out || 0) / 10)));
    const tr = state.thermalTracker;
    if (tr.runId !== runId || (ast === 5 && tr.lastAst !== 5 && tr.lastAst !== -1)) {
      tr.runId = runId; tr.coldHoldStartMs = null; tr.coldStartC = null; tr.soakStartMs = null; tr.coolStartC = null;
    }
    if (ast === 5) {
      if (tr.coldHoldStartMs === null) tr.coldHoldStartMs = Date.now();
      if (curTemp > 5) tr.coldStartC = curTemp;
    }
    if (ast === 1 && tr.coldStartC === null && curTemp > 5) tr.coldStartC = curTemp;
    if (ast === 2 && tr.soakStartMs === null) tr.soakStartMs = Date.now();
    if (ast === 3 && tr.coolStartC === null && curTemp > 10) tr.coolStartC = curTemp;
    tr.lastAst = ast;

    const fmtEta = (sec) => {
      const s = Math.max(0, Math.round(sec));
      if (s < 60) return `剩余 ~${s}s`;
      return `剩余 ~${Math.floor(s / 60)}分${String(s % 60).padStart(2, "0")}秒`;
    };
    let autoPct = pct;
    let autoLabel = `手动扫温模式 · CCMRAM ${pct}% (${cnt}/1400)`;
    let autoRight = `${pct}%`;
    let barCls = "wf-prog-bar";
    const coldHoldElapsedS = tr.coldHoldStartMs ? Math.min(20, (Date.now() - tr.coldHoldStartMs) / 1000) : 0;
    const soakElapsedS = tr.soakStartMs ? Math.min(30, (Date.now() - tr.soakStartMs) / 1000) : 0;

    if (ast === 0) {
      setTS("tsColdHold", "", "--"); setTS("tsRampUp", "", "手动接管"); setTS("tsSoak", "", "--"); setTS("tsRampDown", "", "--");
      setTS("tsAutoDone", st === 2 ? "done" : "", st === 2 ? "已冻结" : "待冻结");
      if (st === 2) barCls += " ok";
    } else {
      const coldC = tr.coldStartC ?? Math.min(curTemp, 26);
      const coolStart = tr.coolStartC ?? Math.max(curTemp, 52);
      const coolFloor = Math.max(15, Math.min(coolStart - 10, coldC + 3));
      const coolSpan = Math.max(10, coolStart - coolFloor);
      const dropC = Math.max(0, coolStart - curTemp);
      const estUpFrom = (t) => {
        const lowD = Math.max(0, Math.min(42, 52) - Math.min(t, 42));
        const hiD = Math.max(0, 52 - Math.max(t, 42));
        return lowD / 0.08 + hiD / 0.14;
      };
      const estDnFrom = (t) => {
        const hiD = Math.max(0, Math.max(t, 42) - 42);
        const lowD = Math.max(0, Math.min(t, 42) - coolFloor);
        return hiD / 0.12 + lowD / 0.08;
      };

      if (ast === 5) {
        autoPct = Math.round((coldHoldElapsedS / 20) * 6);
        const etaS = Math.max(0, 20 - coldHoldElapsedS) + estUpFrom(curTemp) + 30 + estDnFrom(52);
        autoLabel = `1/5 加热前冷机基线静置 ${Math.round(coldHoldElapsedS)}/20 s（0% PWM · 记录起点 ${curTemp.toFixed(1)}°C）`;
        autoRight = `${autoPct}% · ${fmtEta(etaS)}`;
      } else if (ast === 1) {
        const upSpan = Math.max(4, 52 - coldC);
        const upFrac = Math.max(0, Math.min(1, (curTemp - coldC) / upSpan));
        autoPct = Math.round(6 + upFrac * 38);
        const etaS = estUpFrom(curTemp) + 30 + estDnFrom(52);
        const zoneTag = curTemp <= 42 ? "低温工作区加密" : "高温段上探";
        autoLabel = `2/5 ${zoneTag} ${curTemp.toFixed(1)} → 52.0°C（起点 ${coldC.toFixed(1)}°C · 期望 ${curTarget.toFixed(1)}°C · PWM ${pwmPct}%）`;
        autoRight = `${autoPct}% · ${fmtEta(etaS)}`;
      } else if (ast === 2) {
        autoPct = Math.round(44 + (soakElapsedS / 30) * 6);
        const etaS = Math.max(0, 30 - soakElapsedS) + estDnFrom(52);
        autoLabel = `3/5 顶部 52°C 保温 ${Math.round(soakElapsedS)}/30 s（等待热平衡）`;
        autoRight = `${autoPct}% · ${fmtEta(etaS)}`;
      } else if (ast === 3) {
        const dnFrac = Math.max(0, Math.min(1, dropC / coolSpan));
        autoPct = Math.round(50 + dnFrac * 46);
        const etaS = estDnFrom(curTemp);
        autoLabel = `4/5 慢降温回低温区 ${curTemp.toFixed(1)} ↘ ${coolFloor.toFixed(1)}°C（已降 ${dropC.toFixed(1)}/${coolSpan.toFixed(0)}°C · PWM ${pwmPct}%）`;
        autoRight = `${autoPct}% · ${fmtEta(etaS)}`;
        barCls += " cooling";
      } else {
        autoPct = state.autoPullInFlight ? 98 : 100;
        autoLabel = state.autoPullInFlight ? "5/5 正在自动无线拉取并拟合低温工作区曲线..." : "5/5 自动扫温已完成（已冻结并恢复 40°C 恒温）";
        autoRight = `${autoPct}% · 完成`;
        barCls += " ok";
      }

      const stageOrd = { 5: 1, 1: 2, 2: 3, 3: 4, 4: 5 }[ast] || 0;
      setTS("tsColdHold", stageOrd === 1 ? "active" : (stageOrd > 1 ? "done" : ""), stageOrd === 1 ? `${Math.round(coldHoldElapsedS)}/20 s` : `${coldC.toFixed(1)}°C`);
      setTS("tsRampUp", stageOrd === 2 ? "active" : (stageOrd > 2 ? "done" : ""), stageOrd === 2 ? `${curTemp.toFixed(1)}→${curTarget.toFixed(1)}°C` : (stageOrd > 2 ? "完成" : "+0.08/0.14"));
      setTS("tsSoak", stageOrd === 3 ? "active" : (stageOrd > 3 ? "done" : ""), stageOrd === 3 ? `${Math.round(soakElapsedS)}/30 s` : (stageOrd > 3 ? "完成" : "30 s"));
      setTS("tsRampDown", stageOrd === 4 ? "active" : (stageOrd > 4 ? "done" : ""), stageOrd === 4 ? `↘${coolFloor.toFixed(0)}°C` : (stageOrd > 4 ? "完成" : `至 ${coolFloor.toFixed(0)}°C`));
      setTS("tsAutoDone", stageOrd === 5 || st === 2 ? "done" : "", state.autoPullInFlight ? "自动拟合中..." : (stageOrd === 5 || st === 2 ? "已恢复 40°C" : "待完成"));
    }

    const tBar = document.getElementById("thermalAutoBar");
    if (tBar) { tBar.style.width = `${Math.max(0, Math.min(100, autoPct))}%`; tBar.className = barCls; }
    const tLbl = document.getElementById("thermalAutoLabel");
    if (tLbl) tLbl.textContent = autoLabel;
    const tPct = document.getElementById("thermalAutoPct");
    if (tPct) tPct.textContent = autoRight;
    document.getElementById("kpiState").innerHTML = `<span style="color:${st === 1 ? "var(--ember-hi)" : (st === 2 ? "var(--ok)" : "var(--muted)")};font-weight:600">${autoLong[ast] || stNames[st] || st}</span>`;

    // 追加实时流波形点（用于扫温过程中实时绘制时序曲线、PID 斜坡目标与散点）
    const tick = Number(L.tick_ms || 0);
    const ls = state.liveSeries;
    if (ls.runId !== runId || (tick > 0 && ls.lastTick > 0 && tick < ls.lastTick)) {
      ls.runId = runId; ls.t0Tick = null; ls.lastTick = -1;
      ls.t_s = []; ls.gyr_x = []; ls.gyr_y = []; ls.gyr_z = [];
      ls.temp = []; ls.target = []; ls.heater_pct = []; ls.cool = [];
    }
    if ((tick !== ls.lastTick || ls.t_s.length === 0) && Number.isFinite(curTemp)) {
      if (ls.t0Tick === null) ls.t0Tick = tick;
      ls.lastTick = tick;
      const tSec = ls.t_s.length === 0 ? 0 : Math.max(ls.t_s[ls.t_s.length - 1] + 0.1, (tick - ls.t0Tick) / 1000);
      const isCoolPt = ast !== 5 && (((Number(L.flags || 0) & 32) !== 0) || ast === 3 || curTarget === 0);
      ls.t_s.push(tSec);
      ls.gyr_x.push(Number(L.gyr_mean_x || 0));
      ls.gyr_y.push(Number(L.gyr_mean_y || 0));
      ls.gyr_z.push(Number(L.gyr_mean_z || 0));
      ls.temp.push(curTemp);
      ls.target.push(curTarget > 0 ? curTarget : curTemp);
      ls.heater_pct.push(Math.max(0, Math.min(100, Number(L.heater_out || 0) / 10)));
      ls.cool.push(isCoolPt);
      if (ls.t_s.length > 1600) {
        ["t_s", "gyr_x", "gyr_y", "gyr_z", "temp", "target", "heater_pct", "cool"].forEach(k => ls[k].shift());
      }
    }
    if (getActiveSeries().isLive) {
      drawSeries();
      drawScatter();
    }
    const bar = document.getElementById("recProgress");
    bar.style.width = `${pct}%`; bar.classList.toggle("ok", st === 2 && cnt > 0);
    document.getElementById("gaugeLabel").textContent = `CCMRAM · #${C?.run_id ?? 0}`;
    document.getElementById("gaugePct").textContent = `${pct}% (${cnt}/1400)`;
    document.getElementById("btnPull")?.classList.toggle("btn-pulse", st === 2 && cnt > 0);
    document.getElementById("btnCmdStop")?.classList.toggle("btn-danger", st === 1);
    document.getElementById("liveSub").textContent = `跳变沿 ${L.temp_edge_count || 0} · acc偏差 ${(Number(L.acc_dev_cmps2 || 0) / 100).toFixed(2)} m/s²`;

    if (st === 1) {
      state.sawThermalRecording = true;
    } else if (st === 2 && cnt >= 20) {
      const runKey = `${C?.run_id ?? 0}:${cnt}`;
      const autoOn = Boolean(document.getElementById("chkAutoFit")?.checked);
      if (autoOn && !state.autoPullInFlight && runKey !== state.autoPulledKey
          && (state.sawThermalRecording || state.runs.length === 0)) {
        triggerAutoPullAndFit(runKey);
      }
    }
  } else if (state.live?.hasCalib) {
    const B = state.live.calib;
    document.getElementById("kpiTemp").innerHTML = `${Number(B.temp_c || 0).toFixed(2)}<span class="wunit">°C</span>`;
    document.getElementById("kpiGz").innerHTML = `${Number(B.bias_z || 0).toFixed(5)}<span class="wunit">rad/s</span>`;
    const std = Number(B.gyr_std_max || 0);
    const stdEl = document.getElementById("kpiStd");
    stdEl.innerHTML = `${std.toFixed(4)}<span class="wunit">rad/s</span>`;
    stdEl.style.color = std <= 0.0175 ? "var(--ok)" : "var(--warn)";
    document.getElementById("kpiHeater").textContent = "--";
    document.getElementById("kpiTarget").innerHTML = `${Number(B.target_temp_c || 40).toFixed(1)}<span class="wunit">°C</span>`;
    document.getElementById("kpiState").innerHTML = `<span style="color:var(--ok);font-weight:600">CAL_ON_STARTUP</span>`;
    document.getElementById("liveSub").textContent = "仅静止零偏模式（IMU_THERMAL_ID_ENABLE=0）";
  }
  updatePipeline();
}

async function pollLive(opts = {}) {
  if (IS_STATIC || state.conn.inFlight) return;
  const wasError = state.conn.status === "error" || state.conn.studioOffline;
  clearReconnectTimers();
  state.conn.inFlight = true;
  state.conn.status = "connecting";
  const badge = document.getElementById("elfBadge");
  if (opts.manual || wasError || !state.live) {
    badge.className = "tag b-ember";
    badge.innerHTML = `<span class="led led-ember led-pulse"></span>${wasError ? "重连中..." : "连接中..."}`;
    setStage("st4", "ember led-pulse", wasError ? "重连中..." : "连接中...");
    updateConnBanner();
  }
  try {
    state.live = opts.resetSession
      ? await api("/api/reconnect", { method: "POST", body: "{}" })
      : await api("/api/live");
    state.conn.status = "connected";
    state.conn.studioOffline = false;
    state.conn.attempts = 0;
    renderLive();
    updateConnBanner();
    setToast("liveToast", wasError ? `已恢复连接 (${new Date().toLocaleTimeString()})` : `已刷新 ${new Date().toLocaleTimeString()}`, "ok");
  } catch (e) {
    const info = formatErrorHint(e);
    state.conn.status = "error";
    state.conn.studioOffline = Boolean(e.isNetworkError);
    state.conn.code = info.code;
    state.conn.message = info.msg;
    state.conn.suggestedAction = info.hint;
    state.conn.attempts += 1;
    badge.className = "tag b-err"; badge.innerHTML = `<span class="led led-err"></span>${e.isNetworkError ? "服务离线" : "连接失败"}`;
    badge.title = `${info.code}: ${info.msg}${info.hint ? "\n" + info.hint : ""}`;
    setStage("st4", "err", e.isNetworkError ? "服务离线" : "未连接", `${info.code}: ${info.msg}`);
    setToast("liveToast", `[${info.code}] ${info.msg}${info.hint ? " · " + info.hint : ""}`, "err");
    setStatusBar(`连接失败 [${info.code}]: ${info.msg}`);
    scheduleAutoReconnect();
  } finally {
    state.conn.inFlight = false;
    updateConnBanner();
  }
}
function togglePoll() {
  if (state.pollTimer) { clearInterval(state.pollTimer); state.pollTimer = null; }
  if (document.getElementById("chkPoll").checked) {
    clearReconnectTimers();
    pollLive();
    state.pollTimer = setInterval(() => pollLive(), Number(document.getElementById("selPollMs").value || 1200));
  } else if (state.conn.status === "error" && state.conn.autoRetry) {
    scheduleAutoReconnect();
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
    if (r) {
      if (cmd === 1) {
        resetLocalTraces();
        state.autoPulledKey = "";
        try { sessionStorage.removeItem("thermal_auto_pulled_key"); } catch (_) {}
        await api("/api/clear", { method: "POST", body: JSON.stringify({ delete_files: false, actor: "UI" }) }).catch(() => {});
        setWaveSource("auto");
      }
      setToast("liveToast", `已下发 ${names[cmd] || cmd}`, "ok");
      setTimeout(pollLive, 250);
    }
  } catch (e) { setToast("liveToast", e.message, "err"); }
}
function resetLocalTraces() {
  state.calibHistory = [];
  state.liveSeries = { runId: -1, t0Tick: null, lastTick: -1, t_s: [], gyr_x: [], gyr_y: [], gyr_z: [], temp: [], target: [], heater_pct: [], cool: [] };
  state.thermalTracker = { runId: -1, coldHoldStartMs: null, coldStartC: null, soakStartMs: null, coolStartC: null, lastAst: -1 };
  state.sawThermalRecording = false;
  state.scope.viewMin = null; state.scope.viewMax = null;
  state.scope.yViewMin = null; state.scope.yViewMax = null;
  state.scope.hoverIdx = -1;
}
function clearFitUI() {
  state.fit = null;
  ["outKx", "outKy", "outKz"].forEach(id => { const el = document.getElementById(id); if (el) { el.textContent = "--"; el.style.color = ""; } });
  const mb = document.getElementById("macroBox");
  if (mb) mb.innerHTML = '<span class="tok-cmt">// 已清空，等待新一轮扫温拟合</span>';
  const ts = document.getElementById("tempSummary");
  if (ts) ts.textContent = "温跨 --";
  const cbi = document.getElementById("coldBaselineInfo");
  if (cbi) cbi.textContent = "冷机起点基线：待拟合";
  const cb = document.getElementById("ciSummaryBadge");
  if (cb) { cb.textContent = "--"; cb.className = "tag"; }
  const sb = document.getElementById("scatterBadge");
  if (sb) { sb.textContent = "--"; sb.className = "tag"; }
  const gb = document.getElementById("gradBadge");
  if (gb) { gb.textContent = "--"; gb.className = "tag"; }
  const hd = document.getElementById("hystDetail");
  if (hd) hd.textContent = "--";
  const gd = document.getElementById("gradDetail");
  if (gd) gd.textContent = "--";
  const tb = document.querySelector("#metricsTable tbody");
  if (tb) tb.innerHTML = '<tr><td colspan="8" style="text-align:center;color:var(--dim);padding:12px">待拟合</td></tr>';
  setStage("st5", "idle", "--");
  setStage("st6", "idle", "--");
  drawAll();
}
function openClearModal() {
  if (IS_STATIC) return;
  const el = document.getElementById("clearBinCount");
  if (el) el.textContent = String(state.runs.length);
  document.getElementById("clearModal").style.display = "flex";
}
function closeClearModal() {
  const m = document.getElementById("clearModal");
  if (m) m.style.display = "none";
}
async function executeClear(deleteFiles) {
  closeClearModal();
  try {
    const res = await api("/api/clear", { method: "POST", body: JSON.stringify({ delete_files: Boolean(deleteFiles), actor: "UI" }) });
    resetLocalTraces();
    if (deleteFiles) {
      state.enabled = {};
      state.autoPulledKey = "";
      try { sessionStorage.removeItem("thermal_auto_pulled_key"); } catch (_) {}
    }
    clearFitUI();
    await syncFromServer(true);
    const msg = deleteFiles ? `已彻底清理 ${res.deletedBins || 0} 个历史录包并重置画面` : "已清空当前画布与轨迹残留（磁盘录包保留）";
    setToast("liveToast", msg, "ok");
    setStatusBar(msg);
  } catch (e) { setToast("liveToast", "清理失败: " + e.message, "err"); }
}
async function addEmberWatches() {
  if (IS_STATIC) return;
  try {
    await api("/api/watches", { method: "POST", body: "{}" });
    setToast("liveToast", "已挂载 5 路温漂变量至 EmberProbe", "ok");
  } catch (e) { setToast("liveToast", "挂载失败: " + e.message, "err"); }
}
async function triggerAutoPullAndFit(runKey) {
  if (IS_STATIC || state.autoPullInFlight) return;
  state.autoPullInFlight = true;
  state.autoPulledKey = runKey;
  try { sessionStorage.setItem("thermal_auto_pulled_key", runKey); } catch (_) {}
  setStatusBar("检测到自动扫温完成 (DONE)，正在全自动无线拉取并拟合温漂曲线...");
  const ok = await pullLog("auto_sweep", true);
  if (ok) {
    state.sawThermalRecording = false;
    setStatusBar("全自动温漂拉取与曲线拟合完成");
  } else {
    state.autoPulledKey = "";
    try { sessionStorage.removeItem("thermal_auto_pulled_key"); } catch (_) {}
  }
  state.autoPullInFlight = false;
}

async function pullLog(tagOverride = null, isAuto = false) {
  const tag = (tagOverride || document.getElementById("inpTag").value || "sweep").trim();
  const btn = document.getElementById("btnPull");
  const wrap = document.getElementById("pullProgWrap"), bar = document.getElementById("pullProgBar");
  btn.disabled = true; wrap.classList.remove("hidden"); bar.style.width = "6%";
  try {
    const fitMaxV = document.getElementById("optFitMaxTemp")?.value ?? "42";
    const start = await api("/api/pull", {
      method: "POST",
      body: JSON.stringify({
        tag,
        auto_fit: true,
        fit_temp_max: fitMaxV === "" ? null : Number(fitMaxV),
        actor: isAuto ? "AUTO" : "UI"
      })
    });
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
        setToast("liveToast", `${isAuto ? "全自动入库并拟合" : "已入库"}: ${st.file || tag}`, "ok");
        return true;
      }
    }
  } catch (e) { setToast("liveToast", "拉取失败: " + e.message, "err"); return false; }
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
  const fitMaxV = document.getElementById("optFitMaxTemp")?.value ?? "42";
  const payload = {
    files,
    align: document.getElementById("optAlign").value,
    ref_temp: refV === "" ? null : Number(refV),
    fit_temp_max: fitMaxV === "" ? null : Number(fitMaxV),
    actor: "UI"
  };
  try {
    setToast("fitToast", "辨识中...", "info");
    state.fit = await api("/api/fit", { method: "POST", body: JSON.stringify(payload) });
    clearOptionsDirty(); resetZoom(); renderFit();
    const bandTag = state.fit.fit_temp_max_c !== null && state.fit.fit_temp_max_c !== undefined
      ? `≤${Number(state.fit.fit_temp_max_c).toFixed(0)}°C` : "全温区";
    const warnMsg = state.fit.fit_band_fallback || state.fit.cold_baseline?.warm_warning || "";
    setToast("fitToast", warnMsg || `完成 (${bandTag}) · 拟合温跨 ${state.fit.temp_span_c.toFixed(1)}°C`, warnMsg ? "warn" : "ok");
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
    if (state.conn.studioOffline) {
      state.conn.studioOffline = false;
      pollLive({ resetSession: true });
    }
    if (force || st.rev !== state.rev) {
      state.rev = st.rev;
      state.runs = st.runs || [];
      state.events = st.events || [];
      renderRuns(); renderActivity();
      if (st.fit) { state.fit = st.fit; renderFit(); } else clearFitUI();
    }
  } catch (e) {
    if (e?.isNetworkError) {
      const info = formatErrorHint(e);
      state.conn.studioOffline = true;
      state.conn.status = "error";
      state.conn.code = info.code;
      state.conn.message = info.msg;
      state.conn.suggestedAction = info.hint;
      setStage("st4", "err", "服务离线", info.msg);
      updateConnBanner();
    }
  }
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
  const fullMin = F.full_temp_min_c ?? F.temp_min_c;
  const fullMax = F.full_temp_max_c ?? F.temp_max_c;
  const bandTxt = (F.fit_temp_max_c !== null && F.fit_temp_max_c !== undefined)
    ? ` · 拟合≤${Number(F.fit_temp_max_c).toFixed(0)}°C (${F.temp_min_c.toFixed(1)}~${F.temp_max_c.toFixed(1)}°C)`
    : "";
  document.getElementById("tempSummary").textContent = `全段 ${fullMin.toFixed(1)}~${fullMax.toFixed(1)}°C${bandTxt}`;
  const cb = F.cold_baseline;
  const cbi = document.getElementById("coldBaselineInfo");
  if (cbi) {
    if (cb) {
      const srcTag = cb.tagged ? "0%PWM静置" : "首段推断";
      cbi.textContent = `冷机起点 ${Number(cb.temp_c).toFixed(2)}°C (${srcTag} ${cb.n_windows}窗, ΔT=${Number(cb.delta_from_ref_c).toFixed(1)}°C)${cb.warm_warning ? " · ⚠偏暖" : ""}`;
      cbi.style.color = cb.warm_warning ? "var(--warn)" : "var(--muted)";
    } else {
      cbi.textContent = "冷机起点基线：--";
      cbi.style.color = "var(--muted)";
    }
  }

  const passN = F.axes.filter(a => a.recommend_write).length;
  const ciBadge = document.getElementById("ciSummaryBadge");
  const fitBandLabel = (F.fit_temp_max_c !== null && F.fit_temp_max_c !== undefined)
    ? `≤${Number(F.fit_temp_max_c).toFixed(0)}°C · ` : "";
  ciBadge.textContent = fitBandLabel + (passN > 0 ? `${passN}/3 轴通过门控` : "全轴保持 0.0f");
  ciBadge.className = "tag " + (passN > 0 ? "b-ok" : "b-warn");

  document.querySelector("#metricsTable tbody").innerHTML = F.axes.map(a => {
    const col = a.recommend_write ? "var(--ok)" : "var(--warn)";
    const ciTxt = (a.ci95_lo !== null && a.ci95_hi !== null) ? `[${a.ci95_lo.toExponential(1)}, ${a.ci95_hi.toExponential(1)}]` : "n/a";
    const fullCmp = (F.fit_temp_max_c !== null && F.fit_temp_max_c !== undefined && a.k_t_full !== null && a.k_t_full !== undefined)
      ? `<div style="font-size:9.5px;color:var(--dim)">全段 ${a.k_t_full >= 0 ? "+" : ""}${a.k_t_full.toExponential(1)}</div>` : "";
    return `<tr>
      <td style="font-weight:600;color:${col}">${a.axis}</td>
      <td>${a.b0_at_ref >= 0 ? "+" : ""}${a.b0_at_ref.toFixed(5)}</td>
      <td style="color:${col};font-weight:600">${a.k_t >= 0 ? "+" : ""}${a.k_t.toExponential(2)}${fullCmp}</td>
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

function setWaveSource(src) {
  state.waveSource = src;
  document.querySelectorAll("[data-wsrc]").forEach(b => b.classList.toggle("active", b.dataset.wsrc === src));
  state.scope.viewMin = null; state.scope.viewMax = null;
  state.scope.hoverIdx = -1;
  drawSeries();
  drawScatter();
}

function getActiveSeries() {
  const hasFit = Boolean(state.fit?.series?.t_s?.length);
  const hasLive = Boolean(state.liveSeries.t_s.length);
  const isRec = Number(state.live?.live?.state ?? state.live?.ctrl?.state ?? 0) === 1;
  if (state.waveSource === "live") {
    return hasLive ? { series: state.liveSeries, isLive: true } : { series: null, isLive: true };
  }
  if (state.waveSource === "fit") {
    return hasFit ? { series: state.fit.series, isLive: false } : { series: null, isLive: false };
  }
  // auto 模式：扫温录制期间优先实时流，录制完成并有拟合结果后自动切回完整拟合曲线
  if (isRec && hasLive) return { series: state.liveSeries, isLive: true };
  if (hasFit) return { series: state.fit.series, isLive: false };
  if (hasLive) return { series: state.liveSeries, isLive: true };
  return { series: null, isLive: false };
}

function updateHud(idx, cursorPx, canvasW) {
  const { series: S, isLive } = getActiveSeries();
  const hud = document.getElementById("scopeHud");
  if (!S || !S.t_s.length) {
    document.getElementById("cursorTimeBadge").textContent = "t=--";
    ["cvValX", "cvValY", "cvValZ", "cvValT", "cvValPwm"].forEach(id => document.getElementById(id).textContent = "--");
    if (hud) hud.style.display = "none";
    return;
  }
  const showIdx = (idx >= 0 && idx < S.t_s.length) ? idx : (isLive ? S.t_s.length - 1 : -1);
  if (showIdx < 0) {
    document.getElementById("cursorTimeBadge").textContent = "t=--";
    ["cvValX", "cvValY", "cvValZ", "cvValT", "cvValPwm"].forEach(id => document.getElementById(id).textContent = "--");
    if (hud) hud.style.display = "none";
    return;
  }
  const tb = document.getElementById("cursorTimeBadge");
  tb.textContent = (idx < 0 && isLive)
    ? `LIVE ${S.t_s[showIdx].toFixed(0)}s`
    : `${state.scope.frozen ? "❄ " : ""}t=${S.t_s[showIdx].toFixed(1)}s`;
  tb.className = "tag " + ((idx < 0 && isLive) ? "b-ember" : (state.scope.frozen ? "b-ember" : "b-ok"));
  document.getElementById("cvValX").textContent = S.gyr_x[showIdx].toFixed(4);
  document.getElementById("cvValY").textContent = S.gyr_y[showIdx].toFixed(4);
  document.getElementById("cvValZ").textContent = S.gyr_z[showIdx].toFixed(4);
  document.getElementById("cvValT").textContent = S.temp[showIdx].toFixed(2) + "°C";
  document.getElementById("cvValPwm").textContent = S.heater_pct[showIdx].toFixed(0) + "%";
  if (hud && cursorPx !== null && idx >= 0) {
    const tgtRow = isLive && S.target?.length
      ? `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:var(--ok)"></span>T_ref</span><span class="hud-v">${S.target[showIdx].toFixed(2)} °C</span></div>`
      : "";
    hud.innerHTML = `<div class="hud-hd"><span>${isLive ? "LIVE " : ""}t = ${S.t_s[showIdx].toFixed(1)}s</span><span style="color:${S.cool[showIdx] ? "var(--info)" : "var(--ok)"}">${S.cool[showIdx] ? "COOL" : "HEAT"}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.temp}"></span>T</span><span class="hud-v">${S.temp[showIdx].toFixed(2)} °C</span></div>` +
      tgtRow +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gx}"></span>X</span><span class="hud-v">${S.gyr_x[showIdx].toFixed(5)}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gy}"></span>Y</span><span class="hud-v">${S.gyr_y[showIdx].toFixed(5)}</span></div>` +
      `<div class="hud-row"><span class="hud-k"><span class="hud-sw" style="background:${CH_COLORS.gz}"></span>Z</span><span class="hud-v">${S.gyr_z[showIdx].toFixed(5)}</span></div>`;
    hud.classList.toggle("frozen", state.scope.frozen);
    hud.style.display = "block";
    const hw = hud.offsetWidth || 138;
    hud.style.left = Math.max(8, (cursorPx + 14 + hw > canvasW - 10) ? (cursorPx - hw - 12) : (cursorPx + 12)) + "px";
  } else if (hud) {
    hud.style.display = "none";
  }
}

function drawSeries() {
  if (document.getElementById("panelWave").classList.contains("hidden")) return;
  const gH = state.layout.solo === "wave" ? Math.max(state.layout.heights.wave, window.innerHeight - (state.layout.showTemp ? 300 : 185)) : state.layout.heights.wave;
  const G = prepCanvas("cvGyr", gH);
  const T = state.layout.showTemp ? prepCanvas("cvTemp", state.layout.heights.temp) : null;
  const { series: S, isLive } = getActiveSeries();
  if (!S || !S.t_s.length) {
    drawEmptyState(G.ctx, G.w, G.h, "NO SIGNAL", isLive ? "等待板端实时遥测点..." : "拉取或放入温漂 .bin 至 thermal_id_logs/");
    if (T) drawEmptyState(T.ctx, T.w, T.h, "NO TEMPERATURE", "");
    updateHud(-1, null, G.w);
    return;
  }
  const fullMin = S.t_s[0], fullMax = Math.max(S.t_s[S.t_s.length - 1], fullMin + 5);
  state.scope.tMin = fullMin; state.scope.tMax = fullMax; state.scope.width = G.w; state.scope.height = G.h;
  const tMin = state.scope.viewMin ?? fullMin, tMax = state.scope.viewMax ?? fullMax;

  if (isLive) {
    const tMn = Math.min(...S.temp), tMx = Math.max(...S.temp);
    document.getElementById("tempSummary").textContent = `实时 ${tMn.toFixed(1)}~${tMx.toFixed(1)}°C (ΔT ${(tMx - tMn).toFixed(1)}°C) · ${S.t_s.length}点`;
  }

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
    if (isLive && S.t_s.length) {
      const li = S.t_s.length - 1;
      G.ctx.fillStyle = col;
      G.ctx.beginPath(); G.ctx.arc(g.sx(S.t_s[li]), g.sy(arr[li]), 2.6, 0, Math.PI * 2); G.ctx.fill();
    }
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
    const tVals = isLive && S.target?.length ? S.temp.concat(S.target) : S.temp;
    const tLo = Math.min(...tVals) - 1, tHi = Math.max(...tVals) + 1;
    const tg = drawGrid(T.ctx, tPad, T.w, T.h, tMin, tMax, tLo, tHi, "s", "°C", 2, 6, 1);
    T.ctx.save(); T.ctx.beginPath(); T.ctx.rect(tPad.l, tPad.t, tg.pw, tg.ph); T.ctx.clip();
    // 加热 PWM 归一化背景曲线
    T.ctx.strokeStyle = "rgba(197, 134, 192, 0.55)"; T.ctx.lineWidth = 1; T.ctx.beginPath();
    S.t_s.forEach((tv, i) => {
      const y = tPad.t + (1 - S.heater_pct[i] / 100) * tg.ph;
      if (i === 0) T.ctx.moveTo(tg.sx(tv), y); else T.ctx.lineTo(tg.sx(tv), y);
    });
    T.ctx.stroke();
    // 实时 PID 斜坡期望虚线
    if (isLive && S.target?.length) {
      T.ctx.strokeStyle = "rgba(78, 201, 176, 0.85)"; T.ctx.lineWidth = 1.25; T.ctx.setLineDash([4, 3]); T.ctx.beginPath();
      S.t_s.forEach((tv, i) => { if (i === 0) T.ctx.moveTo(tg.sx(tv), tg.sy(S.target[i])); else T.ctx.lineTo(tg.sx(tv), tg.sy(S.target[i])); });
      T.ctx.stroke(); T.ctx.setLineDash([]);
    }
    // 温度主线
    T.ctx.strokeStyle = CH_COLORS.temp; T.ctx.lineWidth = 1.75; T.ctx.beginPath();
    S.t_s.forEach((tv, i) => { if (i === 0) T.ctx.moveTo(tg.sx(tv), tg.sy(S.temp[i])); else T.ctx.lineTo(tg.sx(tv), tg.sy(S.temp[i])); });
    T.ctx.stroke();
    if (isLive && S.t_s.length) {
      const li = S.t_s.length - 1;
      T.ctx.fillStyle = CH_COLORS.temp;
      T.ctx.beginPath(); T.ctx.arc(tg.sx(S.t_s[li]), tg.sy(S.temp[li]), 2.8, 0, Math.PI * 2); T.ctx.fill();
    }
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
  const { series: S, isLive } = getActiveSeries();
  if (!S || !S.temp?.length) { drawEmptyState(C.ctx, C.w, C.h, "NO SCATTER", ""); return; }
  const arrKey = { X: "gyr_x", Y: "gyr_y", Z: "gyr_z" }[state.scatterAxis];
  const arr = S[arrKey];
  const T = S.temp, cool = S.cool;
  const t0 = Math.min(...T) - 0.5, t1 = Math.max(...T) + 0.5;
  const yLo = Math.min(...arr), yHi = Math.max(...arr), ym = Math.max(1e-4, (yHi - yLo) * 0.14);
  const pad = { l: 64, r: 12, t: 16, b: 20 };
  const g = drawGrid(C.ctx, pad, C.w, C.h, t0, t1, yLo - ym, yHi + ym, "°C", "", 4, 5, 4);

  const inBand = !isLive ? S.in_fit_band : null;
  const coldFlags = !isLive ? S.cold_baseline : null;
  for (let i = 0; i < T.length; i++) {
    const active = !inBand || !!inBand[i];
    C.ctx.fillStyle = (coldFlags && coldFlags[i]) ? "#ececec" : (cool[i] ? CH_COLORS.cool : CH_COLORS.heat);
    C.ctx.globalAlpha = active ? 0.78 : 0.20;
    C.ctx.beginPath(); C.ctx.arc(g.sx(T[i]), g.sy(arr[i]), (coldFlags && coldFlags[i]) ? 2.6 : 2.1, 0, Math.PI * 2); C.ctx.fill();
  }
  C.ctx.globalAlpha = 1;
  const b = document.getElementById("scatterBadge");
  if (isLive) {
    const li = T.length - 1;
    C.ctx.strokeStyle = "#ffffff"; C.ctx.lineWidth = 1.4;
    C.ctx.beginPath(); C.ctx.arc(g.sx(T[li]), g.sy(arr[li]), 4.2, 0, Math.PI * 2); C.ctx.stroke();
    b.textContent = `LIVE · ${T.length}点`;
    b.className = "tag b-ember";
    document.getElementById("hystDetail").textContent = `实时 ΔT=${(Math.max(...T) - Math.min(...T)).toFixed(1)}°C（扫完自动拟合）`;
    return;
  }
  const F = state.fit;
  const axIdx = { X: 0, Y: 1, Z: 2 }[state.scatterAxis];
  const ax = F.axes[axIdx];
  const drawVMark = (tempV, col, lbl) => {
    if (tempV === null || tempV === undefined || tempV < t0 || tempV > t1) return;
    const vx = Math.round(g.sx(tempV)) + 0.5;
    C.ctx.save();
    C.ctx.strokeStyle = col; C.ctx.lineWidth = 1; C.ctx.setLineDash([3, 3]);
    C.ctx.beginPath(); C.ctx.moveTo(vx, pad.t); C.ctx.lineTo(vx, pad.t + g.ph); C.ctx.stroke();
    C.ctx.setLineDash([]);
    C.ctx.fillStyle = col; C.ctx.font = "9.5px Consolas, monospace";
    C.ctx.fillText(lbl, Math.min(C.w - pad.r - 36, vx + 3), pad.t + 10);
    C.ctx.restore();
  };
  if (F.cold_baseline?.temp_c !== undefined) drawVMark(F.cold_baseline.temp_c, "rgba(236,236,236,0.55)", `T0=${F.cold_baseline.temp_c.toFixed(0)}°C`);
  drawVMark(F.ref_temp_c, "rgba(78,201,176,0.55)", `${F.ref_temp_c.toFixed(0)}°C`);
  if (F.fit_temp_max_c !== null && F.fit_temp_max_c !== undefined && Math.abs(F.fit_temp_max_c - F.ref_temp_c) > 0.5) {
    drawVMark(F.fit_temp_max_c, "rgba(215,186,125,0.7)", `≤${F.fit_temp_max_c.toFixed(0)}°C`);
  }

  const x0 = F.temp_min_c, x1 = F.temp_max_c, xFullMax = Math.max(...T);
  const ly0 = ax.b0_at_ref + ax.k_t * (x0 - F.ref_temp_c), ly1 = ax.b0_at_ref + ax.k_t * (x1 - F.ref_temp_c);
  C.ctx.strokeStyle = CH_COLORS.temp; C.ctx.lineWidth = 1.9;
  C.ctx.beginPath(); C.ctx.moveTo(g.sx(x0), g.sy(ly0)); C.ctx.lineTo(g.sx(x1), g.sy(ly1)); C.ctx.stroke();
  if (xFullMax > x1 + 0.3) {
    const lyExt = ax.b0_at_ref + ax.k_t * (xFullMax - F.ref_temp_c);
    C.ctx.strokeStyle = "rgba(224,122,47,0.45)"; C.ctx.lineWidth = 1.2; C.ctx.setLineDash([4, 3]);
    C.ctx.beginPath(); C.ctx.moveTo(g.sx(x1), g.sy(ly1)); C.ctx.lineTo(g.sx(xFullMax), g.sy(lyExt)); C.ctx.stroke();
    C.ctx.setLineDash([]);
  }

  b.textContent = `kT=${ax.k_t >= 0 ? "+" : ""}${ax.k_t.toExponential(2)}`;
  b.className = "tag " + (ax.recommend_write ? "b-ok" : "b-warn");
  const fullNote = (F.fit_temp_max_c !== null && F.fit_temp_max_c !== undefined && ax.k_t_full !== null && ax.k_t_full !== undefined)
    ? ` · 全段 ${ax.k_t_full.toExponential(1)}` : "";
  document.getElementById("hystDetail").textContent = (ax.k_t_heat !== null && ax.k_t_cool !== null)
    ? `升 ${ax.k_t_heat.toExponential(1)} / 降 ${ax.k_t_cool.toExponential(1)} (${ax.hysteresis_ok ? "一致" : "回滞"})${fullNote}`
    : `单向扫温${fullNote}`;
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

function drawBias() {
  const panel = document.getElementById("panelBias");
  if (!panel || panel.classList.contains("hidden")) return;
  const C = prepCanvas("cvBias", state.layout.heights.bias || 130);
  const H = state.calibHistory;
  if (!H.length) {
    drawEmptyState(C.ctx, C.w, C.h, "STATIC BIAS", state.live?.hasCalib ? "等待采样轨迹..." : "开启 CAL_ON_STARTUP 并勾选轮询查看实时收敛");
    return;
  }
  const xMax = Math.max(1, H.length - 1);
  const temps = H.map(p => p.temp);
  const tLo = Math.min(...temps) - 1, tHi = Math.max(...temps) + 1;
  const pad = { l: 48, r: 12, t: 14, b: 18 };
  const g = drawGrid(C.ctx, pad, C.w, C.h, 0, xMax, tLo, tHi, "", "°C", 3, 4, 1);

  const B = state.live?.calib;
  if (B && Number.isFinite(Number(B.target_temp_c))) {
    const ty = g.sy(Number(B.target_temp_c));
    if (ty >= pad.t && ty <= pad.t + g.ph) {
      C.ctx.strokeStyle = "rgba(78, 201, 176, 0.45)";
      C.ctx.setLineDash([4, 3]);
      C.ctx.beginPath(); C.ctx.moveTo(pad.l, ty); C.ctx.lineTo(pad.l + g.pw, ty); C.ctx.stroke();
      C.ctx.setLineDash([]);
    }
  }
  // 采样阶段高亮背景
  C.ctx.fillStyle = "rgba(78, 201, 176, 0.10)";
  for (let i = 0; i < H.length - 1; i++) {
    if (H[i].stage === 3) C.ctx.fillRect(g.sx(i), pad.t, Math.max(2, g.sx(i + 1) - g.sx(i)), g.ph);
  }
  // 温度轨迹
  C.ctx.strokeStyle = CH_COLORS.temp; C.ctx.lineWidth = 1.75; C.ctx.beginPath();
  H.forEach((p, i) => { const x = g.sx(i), y = g.sy(p.temp); if (i === 0) C.ctx.moveTo(x, y); else C.ctx.lineTo(x, y); });
  C.ctx.stroke();
}

function drawAll() { drawBias(); drawSeries(); drawScatter(); drawGrad(); drawCi(); }

function findNearestIdx(tGuess) {
  const ts = getActiveSeries().series?.t_s;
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
    if (!getActiveSeries().series?.t_s?.length) return;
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
    if ((ev.button !== 0 && ev.button !== 1) || !getActiveSeries().series?.t_s?.length) return;
    if (ev.button === 1) ev.preventDefault();
    const sc = state.scope;
    sc.dragging = true; sc.dragMode = ev.button === 1 ? "x" : "xy"; sc.dragMoved = false; sc.dragEl = cv;
    sc.dragStartX = ev.clientX; sc.dragStartY = ev.clientY;
    sc.dragStartMin = sc.viewMin ?? sc.tMin; sc.dragStartMax = sc.viewMax ?? sc.tMax;
    sc.dragStartYMin = sc.yViewMin ?? sc.yFullMin; sc.dragStartYMax = sc.yViewMax ?? sc.yFullMax;
  });
  cv.addEventListener("click", (ev) => {
    if (!getActiveSeries().series?.t_s?.length || state.scope.dragMoved) return;
    state.scope.hoverIdx = findNearestIdx(posOf(ev).t);
    toggleFreeze();
  });
  cv.addEventListener("dblclick", () => { if (getActiveSeries().series?.t_s?.length) resetZoom(); });
  cv.addEventListener("mousemove", (ev) => {
    if (!getActiveSeries().series?.t_s?.length || state.scope.dragging || state.scope.frozen) return;
    const idx = findNearestIdx(posOf(ev).t);
    if (idx !== state.scope.hoverIdx) { state.scope.hoverIdx = idx; drawSeries(); }
  });
  cv.addEventListener("mouseleave", () => { if (!state.scope.frozen && state.scope.hoverIdx !== -1) { state.scope.hoverIdx = -1; drawSeries(); } });
}

window.addEventListener("keydown", (ev) => {
  const tag = (ev.target?.tagName || "").toUpperCase();
  if (ev.key === "Escape") { if (document.getElementById("clearModal")?.style.display === "flex") closeClearModal(); else if (document.getElementById("confirmModal").style.display === "flex") closeConfirm(); else if (state.scope.frozen) toggleFreeze(false); return; }
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  if (ev.key === "1") applyPreset("all");
  else if (ev.key === "2") applyPreset("wave");
  else if (ev.key === "3") applyPreset("scatter");
  else if (ev.key === "4") applyPreset("ci");
  else if (ev.key === "5") applyPreset("bias");
  else if (ev.key === "b" || ev.key === "B") toggleInspector();
  else if (ev.key === "f" || ev.key === "F") toggleFitY();
  else if (ev.key === "r" || ev.key === "R") resetZoom();
  else if (ev.key === " " && getActiveSeries().series?.t_s?.length) { ev.preventDefault(); toggleFreeze(); }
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
    togglePoll();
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
        fit_temp_max = body.get("fit_temp_max", 42.0) if "fit_temp_max" not in body else body.get("fit_temp_max")
        res = tid.identify_thermal_drift(
            runs,
            ref_temp_c=ref_temp,
            align_mode=align,
            fit_temp_max_c=fit_temp_max,
        )
        vis = tid.build_thermal_visual_payload(runs, res)
        tid.write_thermal_dashboard(runs, res, self.log_dir)
        with self.lock:
            self.last_fit = vis
            pass_n = sum(1 for a in vis["axes"] if a["recommend_write"])
            band_tag = f"≤{vis['fit_temp_max_c']:.0f}°C" if vis.get("fit_temp_max_c") is not None else "全温区"
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": f"辨识({align},{band_tag}): ΔT={vis['temp_span_c']:.1f}°C, {pass_n}/3 轴通过"})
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

    def clear_history(self, delete_files: bool = False, actor: str = "UI") -> dict[str, Any]:
        deleted_bins = 0
        if delete_files:
            for p in list(self.log_dir.glob("*.bin")):
                try:
                    p.unlink()
                    deleted_bins += 1
                except OSError:
                    pass
            (self.log_dir / "DASHBOARD.md").unlink(missing_ok=True)
            charts_dir = self.log_dir / "_charts"
            if charts_dir.is_dir():
                for svg in charts_dir.glob("*.svg"):
                    svg.unlink(missing_ok=True)
        with self.lock:
            self.last_fit = None
            if delete_files:
                self.events = []
            msg = f"彻底清理历史录包 ({deleted_bins} 个 .bin)" if delete_files else "清空画布视图残留"
            self.events.append({"time": datetime.now().strftime("%H:%M:%S"), "actor": actor, "msg": msg})
            self.events = self.events[-30:]
            self.rev += 1
            rev = self.rev
        return {"ok": True, "deletedBins": deleted_bins, "rev": rev}

    def start_pull(
        self,
        tag: str,
        actor: str = "UI",
        auto_fit: bool = True,
        fit_temp_max: float | None = 42.0,
    ) -> str:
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
                        self.fit({"actor": actor, "fit_temp_max": fit_temp_max})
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
            except ep.EmberProbeError as exc:
                self._send_json(exc.to_payload(), HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"error": str(exc), "trace": traceback.format_exc(limit=3)}, HTTPStatus.BAD_REQUEST)

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            try:
                body = self._read_json()
                if path == "/api/fit":
                    self._send_json(ctx.fit(body))
                elif path == "/api/reconnect":
                    ep.reconnect()
                    self._send_json(read_thermal_live_status())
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
                    fit_max = body.get("fit_temp_max", 42.0) if "fit_temp_max" not in body else body.get("fit_temp_max")
                    job_id = ctx.start_pull(
                        str(body.get("tag", "sweep")),
                        actor=str(body.get("actor", "UI")),
                        auto_fit=bool(body.get("auto_fit", True)),
                        fit_temp_max=fit_max,
                    )
                    self._send_json({"jobId": job_id})
                elif path == "/api/save-report":
                    self._send_json(ctx.save_reports_to_workspace())
                elif path == "/api/clear":
                    self._send_json(ctx.clear_history(delete_files=bool(body.get("delete_files", False)), actor=str(body.get("actor", "UI"))))
                elif path == "/api/shutdown":
                    self._send_json({"ok": True})
                    threading.Thread(target=self.server.shutdown, daemon=True).start()
                else:
                    self._send_json({"error": "not found"}, HTTPStatus.NOT_FOUND)
            except ep.EmberProbeError as exc:
                self._send_json(exc.to_payload(), HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler


def export_standalone_report(
    out_html: Path,
    files: list[Path],
    align: str = "shift",
    ref_temp: float | None = None,
    fit_temp_max: float | None = 42.0,
) -> dict[str, Any]:
    runs = [tid.load_thermal_dump(p) for p in files]
    res = tid.identify_thermal_drift(runs, ref_temp_c=ref_temp, align_mode=align, fit_temp_max_c=fit_temp_max)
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
    parser.add_argument("--fit-max-temp", type=float, default=42.0, help="拟合温度上限 °C（默认 42.0 聚焦低温工作区；传 0 表示全温区）")
    args = parser.parse_args(argv)

    if args.export_html is not None:
        if not args.files:
            parser.error("--export-html 需要至少一个 --files .bin")
        fit_max = None if (args.fit_max_temp is not None and args.fit_max_temp <= 0) else args.fit_max_temp
        vis = export_standalone_report(args.export_html, args.files, align=args.align, ref_temp=args.ref_temp, fit_temp_max=fit_max)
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
