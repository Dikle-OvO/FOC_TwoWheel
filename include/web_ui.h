#pragma once
#include <Arduino.h>

// 内置 WebSocket 低延迟遥控 + 在线调参面板（存储在 Flash 中）
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <title>平衡车 WiFi Pro 控制台</title>
  <style>
    * { box-sizing: border-box; -webkit-user-select: none; user-select: none; }
    body {
      margin: 0;
      padding: 14px;
      min-height: 100vh;
      display: flex;
      justify-content: center;
      align-items: flex-start;
      background-color: #f1f5f9;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
      color: #0f172a;
      overscroll-behavior: none;
    }
    .container {
      width: 100%;
      max-width: 440px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 12px;
    }
    .header { font-size: 24px; font-weight: 700; margin-top: 2px; }
    .sub { font-size: 13px; color: #64748b; margin-top: -8px; }
    .card {
      width: 100%;
      background: #ffffff;
      border-radius: 14px;
      padding: 12px 14px;
      box-shadow: 0 2px 8px rgba(15, 23, 42, 0.06);
    }
    .status-row {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 14px;
    }
    .status-group { display: flex; align-items: center; gap: 7px; font-weight: 600; }
    .dot {
      width: 11px;
      height: 11px;
      border-radius: 50%;
      background-color: #94a3b8;
    }
    .dot.ok { background-color: #22c55e; }
    .dot.warn { background-color: #f59e0b; }
    .dot.err { background-color: #ef4444; }
    .metrics {
      margin-top: 8px;
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 6px;
      text-align: center;
      font-size: 12px;
      color: #475569;
      font-variant-numeric: tabular-nums;
    }
    .metric-box {
      background: #f8fafc;
      border-radius: 8px;
      padding: 6px 4px;
    }
    .metric-box strong { display: block; font-size: 14px; color: #0f172a; margin-top: 2px; }
    .joystick-container {
      margin-top: 4px;
      position: relative;
      width: 270px;
      height: 270px;
      background: radial-gradient(circle at center, #ffffff 0%, #e2e8f0 100%);
      border-radius: 50%;
      border: 2px solid #cbd5e1;
      touch-action: none;
      box-shadow: inset 0 2px 10px rgba(0, 0, 0, 0.06);
    }
    .cross-h, .cross-v {
      position: absolute;
      background: rgba(148, 163, 184, 0.35);
      pointer-events: none;
    }
    .cross-h { left: 10%; right: 10%; top: 50%; height: 1px; }
    .cross-v { top: 10%; bottom: 10%; left: 50%; width: 1px; }
    .joystick {
      position: absolute;
      width: 88px;
      height: 88px;
      left: 91px;
      top: 91px;
      background: linear-gradient(145deg, #22c55e, #16a34a);
      border-radius: 50%;
      box-shadow: 0 6px 14px rgba(22, 163, 74, 0.35);
      touch-action: none;
      cursor: grab;
    }
    .coords { font-size: 15px; font-variant-numeric: tabular-nums; color: #334155; }
    .btn-row { display: flex; gap: 10px; width: 100%; justify-content: center; }
    .btn {
      flex: 1;
      height: 42px;
      border: none;
      border-radius: 10px;
      font-size: 15px;
      font-weight: 600;
      cursor: pointer;
      color: #fff;
    }
    .btn-stop { background-color: #ef4444; }
    .btn-toggle { background-color: #3b82f6; }
    .btn-save { background-color: #10b981; }
    .btn-zero { background-color: #f59e0b; }
    details { width: 100%; }
    summary {
      cursor: pointer;
      font-weight: 600;
      font-size: 14px;
      color: #334155;
      padding: 4px 0;
    }
    .param-grid {
      margin-top: 10px;
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      font-size: 12px;
    }
    .param-item { display: flex; flex-direction: column; gap: 3px; }
    .param-item input {
      width: 100%;
      padding: 6px 8px;
      border: 1px solid #cbd5e1;
      border-radius: 6px;
      font-size: 13px;
      -webkit-user-select: text;
      user-select: text;
    }
    .hint { font-size: 12px; color: #64748b; text-align: center; }
    #scope {
      width: 100%;
      height: 170px;
      display: block;
      margin-top: 8px;
      border-radius: 8px;
      background: #0b1120;
    }
    .scope-legend {
      display: flex;
      flex-wrap: wrap;
      gap: 6px;
      margin-top: 8px;
    }
    .chip {
      display: flex;
      align-items: center;
      gap: 5px;
      font-size: 11px;
      padding: 3px 8px;
      border-radius: 999px;
      background: #f1f5f9;
      cursor: pointer;
      font-variant-numeric: tabular-nums;
    }
    .chip.off { opacity: 0.35; }
    .chip .sw { width: 10px; height: 10px; border-radius: 2px; }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">平衡车 WiFi Pro</div>
    <div class="sub">WebSocket 低延迟 · 400Hz 闭环控制</div>

    <div class="card">
      <div class="status-row">
        <div class="status-group">
          <div id="statusDot" class="dot"></div>
          <span id="statusText">正在连接...</span>
        </div>
        <span id="modeBadge" style="font-size:12px;color:#64748b;">--</span>
      </div>
      <div class="metrics">
        <div class="metric-box">电压<strong id="voltVal">--</strong></div>
        <div class="metric-box">倾角<strong id="pitchVal">--</strong></div>
        <div class="metric-box">轮速<strong id="velVal">--</strong></div>
        <div class="metric-box">FOC频率<strong id="hzVal">--</strong></div>
      </div>
    </div>

    <div class="card">
      <div class="status-row" style="font-size:13px;">
        <span style="font-weight:600;color:#334155;">实时波形 · 最近 ~20s</span>
        <span style="color:#94a3b8;font-size:11px;">点图例开关 · 电压=q轴输出</span>
      </div>
      <canvas id="scope"></canvas>
      <div class="scope-legend" id="scopeLegend"></div>
    </div>

    <div class="joystick-container" id="joystickContainer">
      <div class="cross-h"></div>
      <div class="cross-v"></div>
      <div class="joystick" id="joystick"></div>
    </div>

    <div class="coords">
      转向 X: <strong id="xValue">0</strong> &nbsp;&nbsp;
      油门 Y: <strong id="yValue">0</strong>
    </div>

    <div class="btn-row">
      <button class="btn btn-stop" id="stopBtn" type="button">急停归零</button>
      <button class="btn btn-toggle" id="enableBtn" type="button">电机: 开启</button>
    </div>

    <div class="card">
      <details id="tunePanel">
        <summary>在线 PID / 手感调参面板</summary>
        <div class="param-grid" id="paramGrid"></div>
        <div class="btn-row" style="margin-top:10px;">
          <button class="btn btn-toggle" id="applyBtn" type="button">应用参数</button>
          <button class="btn btn-zero" id="zeroBtn" type="button">当前设为零点</button>
          <button class="btn btn-save" id="saveBtn" type="button">保存到Flash</button>
        </div>
      </details>
    </div>

    <div class="hint">支持触屏摇杆与电脑 W/A/S/D/方向键，空格键急停</div>
  </div>

  <script>
    const container = document.getElementById("joystickContainer");
    const joystick = document.getElementById("joystick");
    const xValue = document.getElementById("xValue");
    const yValue = document.getElementById("yValue");
    const statusDot = document.getElementById("statusDot");
    const statusText = document.getElementById("statusText");
    const modeBadge = document.getElementById("modeBadge");
    const voltVal = document.getElementById("voltVal");
    const pitchVal = document.getElementById("pitchVal");
    const velVal = document.getElementById("velVal");
    const hzVal = document.getElementById("hzVal");
    const stopBtn = document.getElementById("stopBtn");
    const enableBtn = document.getElementById("enableBtn");

    const maxRadius = 91;
    let joystickX = 0;
    let joystickY = 0;
    let dragging = false;
    let sendTimer = null;
    let ws = null;
    let wsReady = false;
    let httpInFlight = false;
    let motorEnabled = true;
    const pressedKeys = new Set();

    const PARAM_DEFS = [
      ["kp_stb", "直立 Kp (V/°)"],
      ["kd_stb", "直立阻尼 Kd (V/°/s)"],
      ["ff_vel", "反电势补偿 (V·s/rad)"],
      ["kp_vel", "速度 Kp (°/rad/s)"],
      ["ki_vel", "速度 Ki (抗漂移)"],
      ["kp_pos", "定点锁止 Kp"],
      ["pitch_offset", "机械零点 (°)"],
      ["kp_turn", "转向闭环 Kp"],
      ["ff_turn", "转向前馈 FF"],
      ["max_vel", "最大前进轮速"],
      ["max_turn_vel", "最大转向差速"]
    ];

    const paramGrid = document.getElementById("paramGrid");
    PARAM_DEFS.forEach(([key, label]) => {
      const div = document.createElement("div");
      div.className = "param-item";
      div.innerHTML = `<label>${label}</label><input type="number" step="0.001" id="p_${key}" />`;
      paramGrid.appendChild(div);
    });

    // ==================== 实时波形示波器 ====================
    // 数据直接复用 120ms 一包的 WS 遥测 (HTTP 兜底轮询也会喂入), 固件零额外负担;
    // 每通道独立量程归一化到 ±scale 后绘制, 图例点击开关通道
    const WAVE_CH = [
      { key: "pitch",       label: "倾角°",  color: "#f87171", scale: 15, on: true },
      { key: "targetPitch", label: "目标°",  color: "#fbbf24", scale: 15, on: true },
      { key: "vel",         label: "轮速",   color: "#60a5fa", scale: 20, on: true },
      { key: "uStb",        label: "直立V",  color: "#34d399", scale: 10, on: true },
      { key: "uSteer",      label: "转向V",  color: "#a78bfa", scale: 5,  on: true },
      { key: "velI",        label: "积分°",  color: "#22d3ee", scale: 10, on: false }
    ];
    const WAVE_N = 180; // 180 点 * 120ms ≈ 21.6 秒
    const waveBuf = {};
    WAVE_CH.forEach(c => { waveBuf[c.key] = []; });

    const scopeCanvas = document.getElementById("scope");
    const scopeCtx = scopeCanvas.getContext("2d");
    const scopeLegend = document.getElementById("scopeLegend");

    function fitScopeDPR() {
      const dpr = window.devicePixelRatio || 1;
      const w = scopeCanvas.clientWidth, h = scopeCanvas.clientHeight;
      if (scopeCanvas.width !== Math.round(w * dpr)) {
        scopeCanvas.width = Math.round(w * dpr);
        scopeCanvas.height = Math.round(h * dpr);
      }
      scopeCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
      return [w, h];
    }

    function drawWave() {
      const [w, h] = fitScopeDPR();
      if (w === 0) return;
      scopeCtx.clearRect(0, 0, w, h);
      // 水平网格 + 零线
      scopeCtx.strokeStyle = "rgba(148,163,184,0.15)";
      scopeCtx.lineWidth = 1;
      for (let i = 1; i < 4; i++) {
        const y = (h * i) / 4;
        scopeCtx.beginPath(); scopeCtx.moveTo(0, y); scopeCtx.lineTo(w, y); scopeCtx.stroke();
      }
      scopeCtx.strokeStyle = "rgba(148,163,184,0.35)";
      scopeCtx.beginPath(); scopeCtx.moveTo(0, h / 2); scopeCtx.lineTo(w, h / 2); scopeCtx.stroke();
      // 各通道曲线
      WAVE_CH.forEach(c => {
        const arr = waveBuf[c.key];
        if (!c.on || arr.length < 2) return;
        scopeCtx.strokeStyle = c.color;
        scopeCtx.lineWidth = 1.5;
        scopeCtx.beginPath();
        const n = arr.length;
        for (let i = 0; i < n; i++) {
          const x = (i / (WAVE_N - 1)) * w;
          const nv = Math.max(-1, Math.min(1, arr[i] / c.scale));
          const y = h / 2 - nv * (h / 2 - 6);
          if (i === 0) scopeCtx.moveTo(x, y); else scopeCtx.lineTo(x, y);
        }
        scopeCtx.stroke();
      });
    }

    WAVE_CH.forEach((c, idx) => {
      const chip = document.createElement("div");
      chip.className = "chip" + (c.on ? "" : " off");
      chip.innerHTML = `<span class="sw" style="background:${c.color};"></span><span>${c.label}</span><span id="wv_${idx}" style="color:#0f172a;font-weight:600;">--</span>`;
      chip.addEventListener("click", () => {
        c.on = !c.on;
        chip.classList.toggle("off", !c.on);
        drawWave();
      });
      scopeLegend.appendChild(chip);
    });
    window.addEventListener("resize", drawWave);

    function pushWave(d) {
      let hasData = false;
      WAVE_CH.forEach((c, idx) => {
        const v = d[c.key];
        if (v === undefined) return;
        hasData = true;
        const arr = waveBuf[c.key];
        arr.push(Number(v));
        if (arr.length > WAVE_N) arr.shift();
        const el = document.getElementById("wv_" + idx);
        if (el) el.textContent = Number(v).toFixed(2);
      });
      if (hasData) drawWave();
    }

    function updateTelemetryUI(d) {
      pushWave(d);
      if (d.vin !== undefined) voltVal.textContent = Number(d.vin).toFixed(1) + "V";
      if (d.pitch !== undefined) pitchVal.textContent = Number(d.pitch).toFixed(1) + "°";
      if (d.vel !== undefined) velVal.textContent = Number(d.vel).toFixed(1);
      if (d.focHz !== undefined) hzVal.textContent = Math.round(d.focHz);
      if (d.enabled !== undefined) {
        motorEnabled = !!d.enabled;
        enableBtn.textContent = motorEnabled ? "电机: 开启" : "电机: 已关";
        enableBtn.style.backgroundColor = motorEnabled ? "#3b82f6" : "#64748b";
      }
      if (d.fallen) {
        statusDot.className = "dot warn";
        statusText.textContent = "倾倒保护中 (扶正恢复)";
      } else {
        statusDot.className = "dot ok";
        statusText.textContent = "运行正常";
      }
    }

    function connectWS() {
      if (!location.hostname) return;
      try {
        ws = new WebSocket(`ws://${location.hostname}:81/`);
        ws.onopen = () => {
          wsReady = true;
          modeBadge.textContent = "WS 极速通道";
          statusDot.className = "dot ok";
          statusText.textContent = "已连接";
        };
        ws.onmessage = (ev) => {
          try {
            const d = JSON.parse(ev.data);
            updateTelemetryUI(d);
          } catch (_) {}
        };
        ws.onclose = () => {
          wsReady = false;
          modeBadge.textContent = "HTTP 备用通道";
          setTimeout(connectWS, 1500);
        };
        ws.onerror = () => { ws.close(); };
      } catch (_) {
        setTimeout(connectWS, 2000);
      }
    }

    function sendCtrl(x, y, force = false) {
      if (wsReady && ws && ws.readyState === WebSocket.OPEN) {
        ws.send(`${x},${y}`);
        return;
      }
      if (httpInFlight && !force) return;
      httpInFlight = true;
      fetch(`/ctrl?x=${x}&y=${y}`, { cache: "no-store" })
        .catch(() => {})
        .finally(() => { httpInFlight = false; });
    }

    function setVisual(normX, normY) {
      const px = (normX / 100) * maxRadius;
      const py = -(normY / 100) * maxRadius;
      joystick.style.transform = `translate(${px}px, ${py}px)`;
      xValue.textContent = normX;
      yValue.textContent = normY;
    }

    function startSending() {
      if (sendTimer) return;
      sendCtrl(joystickX, joystickY);
      sendTimer = setInterval(() => sendCtrl(joystickX, joystickY), 40);
    }

    function stopAndReset() {
      if (sendTimer) {
        clearInterval(sendTimer);
        sendTimer = null;
      }
      joystickX = 0;
      joystickY = 0;
      setVisual(0, 0);
      sendCtrl(0, 0, true);
      setTimeout(() => sendCtrl(0, 0, true), 60);
    }

    function updateFromClientPos(clientX, clientY) {
      const rect = container.getBoundingClientRect();
      const dx = clientX - (rect.left + rect.width / 2);
      const dy = clientY - (rect.top + rect.height / 2);
      const dist = Math.min(Math.hypot(dx, dy), maxRadius);
      const angle = Math.atan2(dy, dx);
      joystickX = Math.round(((dist * Math.cos(angle)) / maxRadius) * 100);
      joystickY = -Math.round(((dist * Math.sin(angle)) / maxRadius) * 100);
      setVisual(joystickX, joystickY);
    }

    function onStart(e) {
      e.preventDefault();
      dragging = true;
      const pt = e.touches ? e.touches[0] : e;
      updateFromClientPos(pt.clientX, pt.clientY);
      startSending();
    }
    function onMove(e) {
      if (!dragging) return;
      e.preventDefault();
      const pt = e.touches ? e.touches[0] : e;
      updateFromClientPos(pt.clientX, pt.clientY);
    }
    function onEnd() {
      if (!dragging) return;
      dragging = false;
      stopAndReset();
    }

    container.addEventListener("mousedown", onStart);
    container.addEventListener("touchstart", onStart, { passive: false });
    window.addEventListener("mousemove", onMove);
    window.addEventListener("touchmove", onMove, { passive: false });
    window.addEventListener("mouseup", onEnd);
    window.addEventListener("touchend", onEnd);
    window.addEventListener("touchcancel", onEnd);

    stopBtn.addEventListener("click", () => {
      pressedKeys.clear();
      dragging = false;
      stopAndReset();
    });

    enableBtn.addEventListener("click", async () => {
      const next = motorEnabled ? 0 : 1;
      await fetch(`/set?motor_enable=${next}`, { cache: "no-store" });
      loadParams();
    });

    function updateFromKeys() {
      let x = 0, y = 0;
      if (pressedKeys.has("w") || pressedKeys.has("arrowup")) y += 80;
      if (pressedKeys.has("s") || pressedKeys.has("arrowdown")) y -= 80;
      if (pressedKeys.has("d") || pressedKeys.has("arrowright")) x += 80;
      if (pressedKeys.has("a") || pressedKeys.has("arrowleft")) x -= 80;
      if (x === 0 && y === 0) stopAndReset();
      else {
        joystickX = x;
        joystickY = y;
        setVisual(x, y);
        startSending();
      }
    }

    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT") return;
      const k = e.key.toLowerCase();
      if (["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) {
        if (!pressedKeys.has(k)) { pressedKeys.add(k); updateFromKeys(); }
      } else if (k === " ") {
        pressedKeys.clear();
        stopAndReset();
      }
    });
    window.addEventListener("keyup", (e) => {
      if (e.target.tagName === "INPUT") return;
      const k = e.key.toLowerCase();
      if (pressedKeys.delete(k)) updateFromKeys();
    });

    async function loadParams() {
      try {
        const res = await fetch("/params", { cache: "no-store" });
        const p = await res.json();
        PARAM_DEFS.forEach(([key]) => {
          const el = document.getElementById("p_" + key);
          if (el && p[key] !== undefined) el.value = Number(p[key]).toFixed(4).replace(/\.?0+$/, "");
        });
      } catch (_) {}
    }

    document.getElementById("applyBtn").addEventListener("click", async () => {
      const qs = PARAM_DEFS.map(([key]) => `${key}=${encodeURIComponent(document.getElementById("p_" + key).value)}`).join("&");
      await fetch(`/set?${qs}`, { cache: "no-store" });
      await loadParams();
    });

    document.getElementById("zeroBtn").addEventListener("click", async () => {
      await fetch("/set?zero_here=1", { cache: "no-store" });
      await loadParams();
    });

    document.getElementById("saveBtn").addEventListener("click", async () => {
      const qs = PARAM_DEFS.map(([key]) => `${key}=${encodeURIComponent(document.getElementById("p_" + key).value)}`).join("&");
      await fetch(`/set?${qs}&save=1`, { cache: "no-store" });
      alert("参数已保存到 ESP32 Flash！");
    });

    // HTTP 状态兜底轮询（仅当 WS 未就绪时启用）
    setInterval(async () => {
      if (wsReady) return;
      try {
        const res = await fetch("/status", { cache: "no-store" });
        const d = await res.json();
        updateTelemetryUI(d);
      } catch (_) {
        statusDot.className = "dot err";
        statusText.textContent = "未连接";
      }
    }, 800);

    connectWS();
    loadParams();
  </script>
</body>
</html>
)rawliteral";
