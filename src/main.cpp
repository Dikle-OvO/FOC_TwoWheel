#include <Arduino.h>
#include <SimpleFOC.h>
#include <BMI160Gen.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "web_ui.h"

// WiFi STA 配置
#define WIFI_SSID "Rua"
#define WIFI_PASS "20030115hjg."
#define MDNS_HOST "balance"       // 局域网可直接访问 http://balance.local
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define CMD_TIMEOUT_MS 800        // 超过 800ms 未收到遥控指令则自动归零，防止失控

// 设置报警电压
#define UNDERVOLTAGE_THRES 11.1

// 若车轮方向不对，可取反这里的宏定义
#define M0 1
#define M1 -1

// 控制相关参数
float steering = 0;               // 左右转
float throttle = 0;               // 油门
float offsetParameters = 1.8;     // 偏置参数
float maxThrottle = 10;           // 前进后退速度
float maxSteering = 10;           // 转弯速度

// 获取角度相关
float lastAngleY = 0;             // 返回的 Y 轴角度
int   ax, ay, az, gx, gy, gz;     // 加速度和角速度
float accX, accY, accZ, gyroY;
float angleAccY;
float interval;                   // 系统时间间隔
long  preInterval;

float mpuPitch;
float targetPitch;
float voltageControl;
float steeringAdj;

// 跨核同步与状态遥测
// Core 0 运行 WiFi/WebServer，Core 1 专心运行 SimpleFOC 与平衡控制
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
unsigned long lastCmdMs = 0;
volatile float telemetryPitch = 0;
float bootVinVolt = 0;            // 注意：GPIO13 属于 ESP32 ADC2，开启 WiFi 后不可再做 ADC 采样，因此缓存上电电压

// Web 服务器
WebServer server(80);
bool mdnsStarted = false;

// 编码器初始化
MagneticSensorI2C sensor0 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);

// 电机初始化
BLDCMotor motor0 = BLDCMotor(7);
BLDCDriver3PWM driver0 = BLDCDriver3PWM(32, 33, 25, 22);

BLDCMotor motor1 = BLDCMotor(7);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(26, 27, 14, 12);

// 直立环
PIDController pid_stb{0.31, 0.00, 0.001, 100000, 6}; // P,I,D,ramp,limit

// 速度环
// PIDController pid_vel{.P = 1.20, .I = 0, .D = 0.11, .ramp = 10000, .limit = 6};
PIDController pid_vel{1.50, 0, 0.05, 10000, 6};      // P,I,D,ramp,limit

// 速度控制滤波，滤波时间常数为 0.07
LowPassFilter lpf_pitch_cmd{0.07}; // Tf

// 油门和转向低通滤波
LowPassFilter lpf_throttle{0.5};   // 初始值 0.5
LowPassFilter lpf_steering{0.1};   // 初始值 0.1

// 函数声明
float getVinVolt();
void checkVinVolt();
void pinInit();
void wifiInit();
void motorInit();
float getAngleY();
void bmi160Init();
void setDriveCommand(float newSteer, float newThrot);
void startMdnsIfNeeded();
void handleRoot();
void handleCtrl();
void handleStatus();
void wifiServerTask(void *pvParameters);

void setup() {
  Serial.begin(115200);
  checkVinVolt();       // 在启动 WiFi 前完成 ADC2(GPIO13) 电压检测
  pinInit();
  wifiInit();
  delay(100);
  bmi160Init();
  motorInit();
  preInterval = millis(); // 获取系统时间，用于陀螺仪
}

uint8_t k = 0;

void loop() {
  motor0.loopFOC();
  motor1.loopFOC();
  motor0.move();
  motor1.move();

  // 从共享区无阻塞读取最新控制指令
  float curSteering;
  float curThrottle;
  portENTER_CRITICAL(&cmdMux);
  curSteering = steering;
  curThrottle = throttle;
  portEXIT_CRITICAL(&cmdMux);

  mpuPitch = offsetParameters - getAngleY();
  targetPitch = lpf_pitch_cmd(pid_vel((M0 * motor0.shaft_velocity + M1 * motor1.shaft_velocity) / 2 - lpf_throttle(curThrottle)));
  voltageControl = pid_stb(mpuPitch + targetPitch);
  steeringAdj = lpf_steering(curSteering);

  motor0.target = M0 * (voltageControl + steeringAdj);
  motor1.target = M1 * (voltageControl - steeringAdj);

  telemetryPitch = mpuPitch;

  if (k == 100) {
    k = 0;
    Serial.print(mpuPitch);
    Serial.print(",");
    Serial.println(voltageControl);
  }
  k++;
}

void setDriveCommand(float newSteer, float newThrot) {
  portENTER_CRITICAL(&cmdMux);
  steering = newSteer;
  throttle = newThrot;
  lastCmdMs = millis();
  portEXIT_CRITICAL(&cmdMux);
}

void startMdnsIfNeeded() {
  if (!mdnsStarted && WiFi.status() == WL_CONNECTED) {
    if (MDNS.begin(MDNS_HOST)) {
      MDNS.addService("http", "tcp", 80);
      mdnsStarted = true;
      Serial.printf("mDNS 已启动，可访问: http://%s.local\n", MDNS_HOST);
    } else {
      Serial.println("mDNS 启动失败，请直接使用 IP 访问");
    }
    Serial.print("WiFi 已连接，控制页面地址: http://");
    Serial.println(WiFi.localIP());
  }
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleCtrl() {
  if (server.hasArg("x") && server.hasArg("y")) {
    int rawX = constrain(server.arg("x").toInt(), -100, 100);
    int rawY = constrain(server.arg("y").toInt(), -100, 100);
    float newSteer = maxSteering * rawX / 1500.0f;
    float newThrot = maxThrottle * rawY / 50.0f;
    setDriveCommand(newSteer, newThrot);
    server.send(200, "text/plain", "OK");
  } else {
    setDriveCommand(0, 0);
    server.send(400, "text/plain", "Missing x or y");
  }
}

void handleStatus() {
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"vin\":%.2f,\"pitch\":%.2f,\"rssi\":%d}",
           bootVinVolt, telemetryPitch, WiFi.RSSI());
  server.send(200, "application/json", buf);
}

// 在 Core 0 独立处理 HTTP 请求、断线重连和超时归零，避免阻塞 Core 1 的 FOC 环路
void wifiServerTask(void *pvParameters) {
  unsigned long lastReconnectTry = 0;

  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      startMdnsIfNeeded();
      server.handleClient();
    } else {
      // 断网时立即归零控制指令，保证安全
      setDriveCommand(0, 0);
      mdnsStarted = false;
      if (millis() - lastReconnectTry > 10000) {
        lastReconnectTry = millis();
        Serial.println("WiFi 未连接，尝试重新连接...");
        WiFi.reconnect();
      }
    }

    // 指令超时自动归零（防止网页关闭或丢包导致持续运动）
    bool needReset = false;
    portENTER_CRITICAL(&cmdMux);
    if ((steering != 0.0f || throttle != 0.0f) && (millis() - lastCmdMs > CMD_TIMEOUT_MS)) {
      steering = 0.0f;
      throttle = 0.0f;
      needReset = true;
    }
    portEXIT_CRITICAL(&cmdMux);
    if (needReset) {
      Serial.println("遥控指令超时，已自动归零");
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void wifiInit() {
  Serial.printf("正在连接 WiFi: %s ...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false); // 关闭 WiFi 休眠，降低控制延迟和抖动
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startAttempt) < WIFI_CONNECT_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    startMdnsIfNeeded();
  } else {
    Serial.println("初次连接 WiFi 超时，将在后台持续重连，先继续启动平衡车...");
  }

  // 注册 HTTP 路由
  server.on("/", HTTP_GET, handleRoot);
  server.on("/ctrl", HTTP_GET, handleCtrl);
  server.on("/status", HTTP_GET, handleStatus);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not Found");
  });
  server.begin();

  // 将 Web 服务绑定到 Core 0 运行
  xTaskCreatePinnedToCore(
      wifiServerTask,
      "wifiServerTask",
      4096,
      nullptr,
      1,
      nullptr,
      0);
}

void checkVinVolt() {
  float vinVolt = getVinVolt();
  while (vinVolt <= UNDERVOLTAGE_THRES) {
    vinVolt = getVinVolt();
    delay(100);
    Serial.printf("等待上电,当前电压%.2f\n", vinVolt);
  }
  bootVinVolt = vinVolt;
  Serial.printf("正在校准电机...当前电压%.2f\n", vinVolt);
}

float getVinVolt() {
  return analogReadMilliVolts(13) * 8.5 / 1000;
}

void pinInit() {
  // 电机端口设置
  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);
  pinMode(26, INPUT_PULLUP);
  pinMode(27, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);

  // 编码器设置
  Wire.begin(19, 18, 400000UL);
  Wire1.begin(23, 5, 400000UL); // 23 5   13  15
  sensor0.init(&Wire);
  sensor1.init(&Wire1);

  // 使能驱动芯片
  pinMode(12, OUTPUT);
  digitalWrite(12, 1);
}

void motorInit() {
  // 绑定编码器
  motor0.linkSensor(&sensor0);
  motor1.linkSensor(&sensor1);

  // 速度环 PID 参数（保留原厂配置）
  motor1.PID_velocity.P = 0.03;
  motor1.PID_velocity.I = 0.1;
  motor1.PID_velocity.D = 0;

  motor0.PID_velocity.P = 0.03;
  motor0.PID_velocity.I = 0.1;
  motor0.PID_velocity.D = 0;

  // 电压设置
  motor0.voltage_sensor_align = 2;
  driver0.voltage_power_supply = 12;
  driver0.init();
  motor0.linkDriver(&driver0);
  motor1.voltage_sensor_align = 2;
  driver1.voltage_power_supply = 12;
  driver1.init();
  motor1.linkDriver(&driver1);

  // 电机模式
  motor0.torque_controller = TorqueControlType::voltage;
  motor1.torque_controller = TorqueControlType::voltage;
  motor0.controller = MotionControlType::torque;
  motor1.controller = MotionControlType::torque;

  // 使能监控
  motor1.useMonitoring(Serial);
  motor0.useMonitoring(Serial);

  // 初始化电机与 FOC
  motor1.init();
  motor0.init();
  motor1.initFOC();
  motor0.initFOC();
}

void bmi160Init() {
  BMI160.begin(BMI160GenClass::I2C_MODE, Wire, 0X69); // 使能 BMI160，地址 0x69
  BMI160.autoCalibrateGyroOffset();                   // 自动硬件校准
  BMI160.setGyroRange(1000);                          // 设置量程为 ±1000 dps
  BMI160.setGyroRate(100);                            // 陀螺仪采样频率
}

float getAngleY() {
  BMI160.readAccelerometer(ax, ay, az); // 读取加速度
  BMI160.readGyro(gx, gy, gz);          // 读取角速度

  accX = ((float)ax) / 16384.0;         // 换算加速度
  accY = ((float)ay) / 16384.0;
  accZ = ((float)az) / 16384.0;

  angleAccY = atan2(accX, accZ + abs(accY)) * 360 / -2.0 / PI; // 转换 Y 轴旋转角度

  gyroY = ((float)gy) / 32.8;           // 量程 ±1000 dps

  interval = (millis() - preInterval) * 0.001; // 获取系统时间

  lastAngleY = (0.98f * (lastAngleY + gyroY * interval)) + (0.02f * angleAccY); // 互补滤波

  preInterval = millis();

  return lastAngleY;
}
