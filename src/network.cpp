#include "network.h"
#include "app_state.h"
#include "config.h"
#include "hardware.h"
#include "storage.h"
#include "web_ui.h"
#include "ws_mini.h"

#include <ESPmDNS.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>

namespace {

WebServer           s_server(HTTP_PORT);
MiniWebSocketServer s_wsServer(WS_PORT);
WiFiUDP             s_udp;
bool                s_mdnsStarted = false;

void onWsMessage(const char *msg) {
  const char *comma = strchr(msg, ',');
  if (comma) {
    int rawX = constrain(atoi(msg), -100, 100);
    int rawY = constrain(atoi(comma + 1), -100, 100);
    stateSetDriveCmd(rawX * 0.01f, rawY * 0.01f);
  }
}

String buildParamsJson() {
  ControlParams p = stateGetParams();
  char buf[768];
  snprintf(buf, sizeof(buf),
           "{\"kp_stb\":%.4f,\"kd_stb\":%.4f,\"ff_vel\":%.4f,\"kp_vel\":%.4f,\"ki_vel\":%.4f,"
           "\"kp_pos\":%.4f,\"pitch_offset\":%.4f,\"kp_turn\":%.4f,\"ff_turn\":%.4f,"
           "\"kd_yaw\":%.4f,\"steer_dir\":%.1f,\"max_vel\":%.2f,\"max_turn_vel\":%.2f,"
           "\"max_target_pitch\":%.2f,\"max_voltage\":%.2f,\"max_steer_v\":%.2f,"
           "\"imu_tau\":%.3f,\"lpf_gyro_tf\":%.4f,\"lpf_vel_tf\":%.4f,"
           "\"lpf_pitch_tf\":%.4f,\"lpf_throt_tf\":%.4f,\"lpf_steer_tf\":%.4f,"
           "\"fall_angle\":%.1f,\"motor_enable\":%d}",
           p.kp_stb, p.kd_stb, p.ff_vel, p.kp_vel, p.ki_vel,
           p.kp_pos, p.pitch_offset, p.kp_turn, p.ff_turn,
           p.kd_yaw, p.steer_dir, p.max_vel, p.max_turn_vel,
           p.max_target_pitch, p.max_voltage, p.max_steer_v,
           p.imu_tau, p.lpf_gyro_tf, p.lpf_vel_tf,
           p.lpf_pitch_tf, p.lpf_throt_tf, p.lpf_steer_tf,
           p.fall_angle, p.motor_enable);
  return String(buf);
}

void buildStatusJson(char *buf, size_t bufSize) {
  TelemetrySnapshot t = stateGetTelemetry();
  snprintf(buf, bufSize,
           "{\"ip\":\"%s\",\"vin\":%.2f,\"angleY\":%.3f,\"pitch\":%.3f,"
           "\"pitchRate\":%.2f,\"yawRate\":%.2f,\"vel\":%.3f,\"turnVel\":%.3f,"
           "\"targetPitch\":%.3f,\"velI\":%.3f,\"uStb\":%.3f,\"uSteer\":%.3f,"
           "\"focHz\":%.0f,\"ctrlHz\":%.0f,\"fallen\":%s,\"enabled\":%d,\"rssi\":%d}",
           WiFi.localIP().toString().c_str(),
           t.bootVinVolt, t.angleY, t.pitch,
           t.pitchRate, t.yawRate, t.wheelVel, t.turnVel,
           t.targetPitch, t.velI, t.uStb, t.uSteer,
           t.focHz, t.ctrlHz,
           t.fallen ? "true" : "false",
           t.motorEnabled,
           WiFi.RSSI());
}

void handleRoot() {
  s_server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleCtrl() {
  if (s_server.hasArg("x") && s_server.hasArg("y")) {
    int rawX = constrain(s_server.arg("x").toInt(), -100, 100);
    int rawY = constrain(s_server.arg("y").toInt(), -100, 100);
    stateSetDriveCmd(rawX * 0.01f, rawY * 0.01f);
    s_server.send(200, "text/plain", "OK");
  } else {
    stateSetDriveCmd(0, 0);
    s_server.send(400, "text/plain", "Missing x or y");
  }
}

void handlePulse() {
  // 安全定长测试脉冲，例如 /pulse?x=50&y=0&ms=300
  int rawX = constrain(s_server.arg("x").toInt(), -100, 100);
  int rawY = constrain(s_server.arg("y").toInt(), -100, 100);
  unsigned long ms = constrain(s_server.arg("ms").toInt(), 20, 1500);
  stateSetDriveCmd(rawX * 0.01f, rawY * 0.01f, ms);
  s_server.send(200, "text/plain", "PULSE_OK");
}

void handleStatus() {
  char buf[384];
  buildStatusJson(buf, sizeof(buf));
  s_server.send(200, "application/json", buf);
}

void handleParams() {
  s_server.send(200, "application/json", buildParamsJson());
}

void handleSet() {
  if (s_server.hasArg("reset") && s_server.arg("reset").toInt() == 1) {
    stateSetParams(makeDefaultParams(), true);
  }

  ControlParams p = stateGetParams();
  auto upd = [&](const char *name, float &field, float lo, float hi) {
    if (s_server.hasArg(name)) {
      field = constrain(s_server.arg(name).toFloat(), lo, hi);
    }
  };

  upd("kp_stb",           p.kp_stb,           0.0f, 3.0f);
  upd("kd_stb",           p.kd_stb,           0.0f, 0.25f);
  upd("ff_vel",           p.ff_vel,           0.0f, 0.12f);
  upd("kp_vel",           p.kp_vel,           0.0f, 5.0f);
  upd("ki_vel",           p.ki_vel,           0.0f, 5.0f);
  upd("kp_pos",           p.kp_pos,           0.0f, 3.0f);
  upd("pitch_offset",     p.pitch_offset,    -20.0f, 20.0f);
  upd("kp_turn",          p.kp_turn,          0.0f, 2.5f);
  upd("ff_turn",          p.ff_turn,          0.0f, 2.5f);
  upd("kd_yaw",           p.kd_yaw,          -0.2f, 0.2f);
  upd("steer_dir",        p.steer_dir,       -1.0f, 1.0f);
  upd("max_vel",          p.max_vel,          1.0f, 35.0f);
  upd("max_turn_vel",     p.max_turn_vel,     1.0f, 25.0f);
  upd("max_target_pitch", p.max_target_pitch, 1.0f, 15.0f);
  upd("max_voltage",      p.max_voltage,      1.0f, 10.0f);
  upd("max_steer_v",      p.max_steer_v,      0.5f, 6.0f);
  upd("imu_tau",          p.imu_tau,          0.05f, 3.0f);
  upd("lpf_gyro_tf",      p.lpf_gyro_tf,      0.0f, 0.1f);
  upd("lpf_vel_tf",       p.lpf_vel_tf,       0.002f, 0.2f);
  upd("lpf_pitch_tf",     p.lpf_pitch_tf,     0.005f, 0.3f);
  upd("lpf_throt_tf",     p.lpf_throt_tf,     0.01f, 1.0f);
  upd("lpf_steer_tf",     p.lpf_steer_tf,     0.005f, 0.5f);
  upd("fall_angle",       p.fall_angle,       15.0f, 60.0f);

  if (s_server.hasArg("motor_enable")) {
    p.motor_enable = s_server.arg("motor_enable").toInt() ? 1 : 0;
  }
  if (s_server.hasArg("zero_here") && s_server.arg("zero_here").toInt() == 1) {
    p.pitch_offset = stateGetTelemetry().angleY;
  }

  bool resetI = s_server.hasArg("zero_here") || s_server.hasArg("reset_i") || s_server.hasArg("pitch_offset");
  stateSetParams(p, resetI);

  if (s_server.hasArg("save") && s_server.arg("save").toInt() == 1) {
    storageSaveParams();
  }

  s_server.send(200, "application/json", buildParamsJson());
}

void handleTrace() {
  uint32_t n = TRACE_LEN;
  if (s_server.hasArg("n")) {
    n = constrain(s_server.arg("n").toInt(), 10, TRACE_LEN);
  }

  uint32_t endIdx = stateGetTraceWriteIdx();
  uint32_t avail  = min((uint32_t)TRACE_LEN, endIdx);
  if (n > avail) n = avail;
  uint32_t startIdx = endIdx - n;

  s_server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  s_server.send(200, "text/csv", "");
  s_server.sendContent("ms,angleY,pitch,pitchRate,yawRate,vel,turnVel,targetPitch,velI,uStb,uSteer\n");

  char chunk[1024];
  size_t pos = 0;
  for (uint32_t i = startIdx; i < endIdx; i++) {
    TraceSample s = stateGetTraceAt(i);
    int written = snprintf(chunk + pos, sizeof(chunk) - pos,
                           "%lu,%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                           (unsigned long)s.ms, s.angleY, s.pitch, s.pitchRate, s.yawRate,
                           s.wheelVel, s.turnVel, s.targetPitch, s.velI, s.uStb, s.uSteer);
    if (written > 0) pos += written;
    if (pos > sizeof(chunk) - 160) {
      s_server.sendContent(chunk, pos);
      pos = 0;
    }
  }
  if (pos > 0) {
    s_server.sendContent(chunk, pos);
  }
  s_server.sendContent("");
}

void setupOtaRoutes() {
  s_server.on("/ota", HTTP_POST, []() {
    bool ok = !Update.hasError();
    s_server.send(ok ? 200 : 500, "text/plain", ok ? "OTA_OK_REBOOTING" : "OTA_FAIL");
    delay(300);
    if (ok) ESP.restart();
    stateSetOtaInProgress(false);
  }, []() {
    HTTPUpload &upload = s_server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      stateSetOtaInProgress(true);
      stateSetDriveCmd(0, 0);
      hwStopMotors();
      Serial.printf("开始无线 OTA 升级: %s\n", upload.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (Update.end(true)) {
        Serial.printf("OTA 完成，共写入 %u 字节，即将重启...\n", upload.totalSize);
      } else {
        Update.printError(Serial);
        stateSetOtaInProgress(false);
      }
    }
  });
}

void startMdnsIfNeeded() {
  if (!s_mdnsStarted && WiFi.status() == WL_CONNECTED) {
    if (MDNS.begin(MDNS_HOST)) {
      MDNS.addService("http", "tcp", HTTP_PORT);
      s_mdnsStarted = true;
      Serial.printf("mDNS 已启动: http://%s.local\n", MDNS_HOST);
    }
    s_udp.begin(UDP_CTRL_PORT);
    Serial.print("WiFi 已连接，IP: http://");
    Serial.println(WiFi.localIP());
  }
}

void processUdp() {
  int pktSize = s_udp.parsePacket();
  while (pktSize > 0) {
    char buf[96];
    int len = s_udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      if (strncmp(buf, "PING", 4) == 0) {
        TelemetrySnapshot t = stateGetTelemetry();
        char reply[128];
        snprintf(reply, sizeof(reply), "PONG ip=%s pitch=%.2f hz=%.0f",
                 WiFi.localIP().toString().c_str(), t.pitch, t.focHz);
        s_udp.beginPacket(s_udp.remoteIP(), s_udp.remotePort());
        s_udp.write((const uint8_t *)reply, strlen(reply));
        s_udp.endPacket();
      } else if (buf[0] == 'C' && buf[1] == ' ') {
        const char *comma = strchr(buf + 2, ',');
        if (comma) {
          int rawX = constrain(atoi(buf + 2), -100, 100);
          int rawY = constrain(atoi(comma + 1), -100, 100);
          stateSetDriveCmd(rawX * 0.01f, rawY * 0.01f);
        }
      }
    }
    pktSize = s_udp.parsePacket();
  }
}

void wifiServerTask(void *pvParameters) {
  unsigned long lastReconnectTry = 0;
  unsigned long lastWsPushMs     = 0;
  unsigned long lastBeaconMs     = 0;

  for (;;) {
    unsigned long now = millis();

    if (WiFi.status() == WL_CONNECTED) {
      startMdnsIfNeeded();
      s_server.handleClient();
      s_wsServer.loop();
      processUdp();

      // WebSocket 120ms 实时遥测推送
      if (s_wsServer.hasClient() && (now - lastWsPushMs >= 120)) {
        lastWsPushMs = now;
        char sbuf[384];
        buildStatusJson(sbuf, sizeof(sbuf));
        s_wsServer.sendText(sbuf);
      }

      // 每 1000ms 发送 UDP 局域网广播信标，方便电脑端秒级自动发现小车 IP
      if (!stateIsOtaInProgress() && (now - lastBeaconMs >= 1000)) {
        lastBeaconMs = now;
        IPAddress ip   = WiFi.localIP();
        IPAddress mask = WiFi.subnetMask();
        IPAddress bcast(ip[0] | (~mask[0]), ip[1] | (~mask[1]),
                        ip[2] | (~mask[2]), ip[3] | (~mask[3]));
        TelemetrySnapshot t = stateGetTelemetry();
        char bmsg[128];
        snprintf(bmsg, sizeof(bmsg),
                 "{\"tag\":\"DENGFOC_BAL_V4\",\"ip\":\"%s\",\"pitch\":%.2f,\"focHz\":%.0f}",
                 ip.toString().c_str(), t.pitch, t.focHz);
        s_udp.beginPacket(bcast, UDP_BEACON_PORT);
        s_udp.write((const uint8_t *)bmsg, strlen(bmsg));
        s_udp.endPacket();
      }
    } else {
      stateSetDriveCmd(0, 0);
      s_mdnsStarted = false;
      if (now - lastReconnectTry > 8000) {
        lastReconnectTry = now;
        WiFi.reconnect();
      }
    }

    // 在检查点重新取时间戳，避免循环中途写入的 g_lastCmdMs 比 loop 开头 now 更大导致超时误判
    stateCheckCmdTimeout(millis());

    vTaskDelay(pdMS_TO_TICKS(3));
  }
}

} // namespace

void networkInit() {
  Serial.printf("正在连接 WiFi: %s ...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startAttempt) < WIFI_CONNECT_TIMEOUT_MS) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    startMdnsIfNeeded();
  } else {
    Serial.println("初次连接 WiFi 超时，后台继续自动重连...");
  }

  s_server.on("/",       HTTP_GET, handleRoot);
  s_server.on("/ctrl",   HTTP_GET, handleCtrl);
  s_server.on("/pulse",  HTTP_GET, handlePulse);
  s_server.on("/status", HTTP_GET, handleStatus);
  s_server.on("/params", HTTP_GET, handleParams);
  s_server.on("/set",    HTTP_GET, handleSet);
  s_server.on("/trace",  HTTP_GET, handleTrace);
  setupOtaRoutes();
  s_server.onNotFound([]() { s_server.send(404, "text/plain", "Not Found"); });
  s_server.begin();

  s_wsServer.begin(onWsMessage);

  xTaskCreatePinnedToCore(
      wifiServerTask,
      "wifiServerTask",
      6144,
      nullptr,
      1,
      nullptr,
      0);
}
