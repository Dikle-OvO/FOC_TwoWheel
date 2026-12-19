#include <Arduino.h>
#include "balance_ctrl.h"
#include "hardware.h"
#include "network.h"
#include "storage.h"

void setup() {
  Serial.begin(115200);

  storageLoadParams();
  hwCheckVinVolt();          // 必须在启动 WiFi 前完成 ADC2(GPIO13) 电池电压检测
  hwInitPinsAndEncoders();
  networkInit();             // 在 Core 0 启动 WiFi / HTTP / WebSocket / UDP / OTA

  delay(50);
  hwInitImu();
  hwInitMotors();
  balanceInit();
}

void loop() {
  // Core 1 专注运行高频 FOC 换相与 400Hz 实时平衡控制
  balanceTick();
}
