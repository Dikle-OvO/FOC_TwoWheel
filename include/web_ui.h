#pragma once
#include <Arduino.h>

// 内置 WiFi 平衡车网页控制界面（存储在 Flash 中，节省 RAM）
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <title>平衡车 WiFi 控制界面</title>
  <style>
    * { box-sizing: border-box; -webkit-user-select: none; user-select: none; }
    body {
      margin: 0;
      padding: 16px;
      min-height: 100vh;
      display: flex;
      justify-content: center;
      align-items: flex-start;
      background-color: #f3f4f6;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Arial, sans-serif;
      color: #1f2937;
      overscroll-behavior: none;
    }
    .container {
      width: 100%;
      max-width: 420px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 14px;
    }
    .header { font-size: 28px; font-weight: 700; margin-top: 4px; }
    .sub { font-size: 14px; color: #6b7280; margin-top: -8px; }
    .card {
      width: 100%;
      background: #ffffff;
      border-radius: 14px;
      padding: 12px 16px;
      box-shadow: 0 2px 8px rgba(0, 0, 0, 0.06);
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 15px;
    }
    .status-group { display: flex; align-items: center; gap: 8px; font-weight: 600; }
    .dot {
      width: 12px;
      height: 12px;
      border-radius: 50%;
      background-color: #9ca3af;
      transition: background-color 0.2s;
    }
    .dot.ok { background-color: #22c55e; }
    .dot.err { background-color: #ef4444; }
    .metrics { display: flex; gap: 14px; font-variant-numeric: tabular-nums; color: #374151; }
    .joystick-container {
      margin-top: 8px;
      position: relative;
      width: 280px;
      height: 280px;
      background: radial-gradient(circle at center, #f8fafc 0%, #e2e8f0 100%);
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
      width: 92px;
      height: 92px;
      left: 94px;
      top: 94px;
      background: linear-gradient(145deg, #22c55e, #16a34a);
      border-radius: 50%;
      box-shadow: 0 6px 14px rgba(22, 163, 74, 0.35);
      touch-action: none;
      cursor: grab;
    }
    .joystick:active { cursor: grabbing; }
    .coords {
      font-size: 16px;
      font-variant-numeric: tabular-nums;
      color: #374151;
    }
    .stop-btn {
      width: 200px;
      height: 46px;
      border: none;
      border-radius: 10px;
      background-color: #ef4444;
      color: #fff;
      font-size: 17px;
      font-weight: 600;
      cursor: pointer;
      box-shadow: 0 3px 8px rgba(239, 68, 68, 0.3);
    }
    .stop-btn:active { background-color: #dc2626; transform: scale(0.98); }
    .hint { font-size: 12px; color: #6b7280; text-align: center; }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">平衡车 WiFi 控制</div>
    <div class="sub">DengFOC V4 · WiFi STA</div>

    <div class="card">
      <div class="status-group">
        <div id="statusDot" class="dot"></div>
        <span id="statusText">连接中...</span>
      </div>
      <div class="metrics">
        <span>电压 <strong id="voltVal">--</strong>V</span>
        <span>倾角 <strong id="pitchVal">--</strong>°</span>
      </div>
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

    <button class="stop-btn" id="stopBtn" type="button">归零 / 停止</button>
    <div class="hint">支持触屏拖拽摇杆，电脑端也可使用 W/A/S/D 或方向键控制</div>
  </div>

  <script>
    const container = document.getElementById("joystickContainer");
    const joystick = document.getElementById("joystick");
    const xValue = document.getElementById("xValue");
    const yValue = document.getElementById("yValue");
    const statusDot = document.getElementById("statusDot");
    const statusText = document.getElementById("statusText");
    const voltVal = document.getElementById("voltVal");
    const pitchVal = document.getElementById("pitchVal");
    const stopBtn = document.getElementById("stopBtn");

    const maxRadius = 94; // 摇杆最大拖动像素半径
    let joystickX = 0;    // 归一化范围 [-100, 100]
    let joystickY = 0;    // 归一化范围 [-100, 100]
    let dragging = false;
    let sendTimer = null;
    let inFlight = false;
    const pressedKeys = new Set();

    function setVisual(normX, normY) {
      const px = (normX / 100) * maxRadius;
      const py = -(normY / 100) * maxRadius;
      joystick.style.transform = `translate(${px}px, ${py}px)`;
      xValue.textContent = normX;
      yValue.textContent = normY;
    }

    function sendCtrl(x, y, force = false) {
      if (inFlight && !force) return;
      inFlight = true;
      fetch(`/ctrl?x=${x}&y=${y}`, { method: "GET", cache: "no-store" })
        .then((res) => {
          if (res.ok) {
            statusDot.className = "dot ok";
            statusText.textContent = "已连接";
          }
        })
        .catch(() => {
          statusDot.className = "dot err";
          statusText.textContent = "通信断开";
        })
        .finally(() => {
          inFlight = false;
        });
    }

    function startSending() {
      if (sendTimer) return;
      sendCtrl(joystickX, joystickY);
      sendTimer = setInterval(() => sendCtrl(joystickX, joystickY), 80);
    }

    function stopAndReset() {
      if (sendTimer) {
        clearInterval(sendTimer);
        sendTimer = null;
      }
      joystickX = 0;
      joystickY = 0;
      setVisual(0, 0);
      // 连续发送 2 次归零确保送达
      sendCtrl(0, 0, true);
      setTimeout(() => sendCtrl(0, 0, true), 120);
    }

    function updateFromClientPos(clientX, clientY) {
      const rect = container.getBoundingClientRect();
      const dx = clientX - (rect.left + rect.width / 2);
      const dy = clientY - (rect.top + rect.height / 2);
      const dist = Math.min(Math.hypot(dx, dy), maxRadius);
      const angle = Math.atan2(dy, dx);
      const clampedX = dist * Math.cos(angle);
      const clampedY = dist * Math.sin(angle);

      joystickX = Math.round((clampedX / maxRadius) * 100);
      joystickY = -Math.round((clampedY / maxRadius) * 100);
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

    // 电脑键盘支持（W/A/S/D 与方向键）
    function updateFromKeys() {
      let x = 0, y = 0;
      if (pressedKeys.has("w") || pressedKeys.has("arrowup")) y += 80;
      if (pressedKeys.has("s") || pressedKeys.has("arrowdown")) y -= 80;
      if (pressedKeys.has("d") || pressedKeys.has("arrowright")) x += 80;
      if (pressedKeys.has("a") || pressedKeys.has("arrowleft")) x -= 80;

      if (x === 0 && y === 0) {
        stopAndReset();
      } else {
        joystickX = x;
        joystickY = y;
        setVisual(joystickX, joystickY);
        startSending();
      }
    }

    window.addEventListener("keydown", (e) => {
      const k = e.key.toLowerCase();
      if (["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) {
        if (!pressedKeys.has(k)) {
          pressedKeys.add(k);
          updateFromKeys();
        }
      } else if (k === " ") {
        pressedKeys.clear();
        stopAndReset();
      }
    });

    window.addEventListener("keyup", (e) => {
      const k = e.key.toLowerCase();
      if (pressedKeys.delete(k)) {
        updateFromKeys();
      }
    });

    // 定期获取电池电压和车身倾角
    async function pollStatus() {
      try {
        const res = await fetch("/status", { cache: "no-store" });
        if (!res.ok) throw new Error("HTTP " + res.status);
        const data = await res.json();
        statusDot.className = "dot ok";
        statusText.textContent = "已连接";
        voltVal.textContent = Number(data.vin).toFixed(2);
        pitchVal.textContent = Number(data.pitch).toFixed(1);
      } catch (err) {
        statusDot.className = "dot err";
        statusText.textContent = "未连接";
      }
    }

    pollStatus();
    setInterval(pollStatus, 600);
  </script>
</body>
</html>
)rawliteral";
