#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <base64.h>
#include <mbedtls/sha1.h>

// 轻量零依赖单客户端 WebSocket 服务端（开启 TCP_NODELAY，专为局域网低延迟遥控设计）
class MiniWebSocketServer {
public:
  typedef void (*MsgCallback)(const char *msg);

  explicit MiniWebSocketServer(uint16_t port = 81) : _server(port) {}

  void begin(MsgCallback cb) {
    _onMsg = cb;
    _server.begin();
    _server.setNoDelay(true);
  }

  bool hasClient() {
    return _client && _client.connected();
  }

  void loop() {
    // 检查新连接握手
    if (_server.hasClient()) {
      WiFiClient candidate = _server.available();
      if (candidate) {
        candidate.setNoDelay(true);
        if (performHandshake(candidate)) {
          if (_client && _client.connected()) {
            _client.stop();
          }
          _client = candidate;
          _client.setNoDelay(true);
        } else {
          candidate.stop();
        }
      }
    }

    if (!_client || !_client.connected()) {
      return;
    }

    // 非阻塞解析到达的短帧
    while (_client.available() >= 2) {
      int b0 = _client.read();
      int b1 = _client.read();
      if (b0 < 0 || b1 < 0) break;

      uint8_t opcode = b0 & 0x0F;
      bool masked = (b1 & 0x80) != 0;
      uint8_t len = b1 & 0x7F;

      if (opcode == 0x08) { // Close
        _client.stop();
        return;
      }

      if (len >= 126) {
        // 控制指令均为几字节短帧，异常长帧直接断开重连
        _client.stop();
        return;
      }

      uint8_t needed = (masked ? 4 : 0) + len;
      unsigned long t0 = millis();
      while (_client.available() < needed && (millis() - t0) < 15) {
        delay(1);
      }
      if (_client.available() < needed) {
        _client.stop();
        return;
      }

      uint8_t mask[4] = {0, 0, 0, 0};
      if (masked) {
        _client.readBytes(mask, 4);
      }

      char payload[128];
      if (len > 0) {
        _client.readBytes((uint8_t *)payload, len);
        if (masked) {
          for (uint8_t i = 0; i < len; i++) {
            payload[i] ^= mask[i & 3];
          }
        }
      }
      payload[len] = '\0';

      if (opcode == 0x09) { // Ping -> Pong
        sendFrame(0x8A, payload, len);
      } else if (opcode == 0x01 && _onMsg) { // Text
        _onMsg(payload);
      }
    }
  }

  void sendText(const char *text) {
    if (!hasClient()) return;
    size_t len = strlen(text);
    sendFrame(0x81, text, len);
  }

private:
  WiFiServer _server;
  WiFiClient _client;
  MsgCallback _onMsg = nullptr;

  void sendFrame(uint8_t finOpcode, const char *data, size_t len) {
    if (len > 380) return;
    uint8_t buf[400];
    size_t hdrLen = 0;
    buf[0] = finOpcode;
    if (len < 126) {
      buf[1] = (uint8_t)len;
      hdrLen = 2;
    } else {
      buf[1] = 126;
      buf[2] = (uint8_t)((len >> 8) & 0xFF);
      buf[3] = (uint8_t)(len & 0xFF);
      hdrLen = 4;
    }
    memcpy(buf + hdrLen, data, len);
    _client.write(buf, hdrLen + len);
  }

  bool performHandshake(WiFiClient &c) {
    String wsKey = "";
    // 1000ms 窗口：等待握手请求完整到达（TCP 分段 + 任务调度抖动下 250ms 偶发不够）
    unsigned long deadline = millis() + 1000;
    while (millis() < deadline) {
      if (!c.available()) {
        delay(1);
        continue;
      }
      String line = c.readStringUntil('\n');
      line.trim();
      if (line.length() == 0) {
        break; // HTTP Header 结束
      }
      if (line.startsWith("Sec-WebSocket-Key:") || line.startsWith("sec-websocket-key:")) {
        wsKey = line.substring(18);
        wsKey.trim();
      }
    }

    if (wsKey.length() == 0) return false;

    String combined = wsKey + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    uint8_t sha1Out[20];
    mbedtls_sha1((const unsigned char *)combined.c_str(), combined.length(), sha1Out);
    String acceptKey = base64::encode(sha1Out, 20);

    String resp = "HTTP/1.1 101 Switching Protocols\r\n"
                  "Upgrade: websocket\r\n"
                  "Connection: Upgrade\r\n"
                  "Sec-WebSocket-Accept: " + acceptKey + "\r\n\r\n";
    c.print(resp);
    return true;
  }
};
