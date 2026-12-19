#pragma once
#include <Arduino.h>

// 单次 IMU 突发采样换算后的物理量
struct ImuSample {
  float angleAccY; // 加速度计解算俯仰角 (deg)
  float gyroY;     // Y 轴角速度 (deg/s)
  float gyroZ;     // Z 轴角速度 (deg/s)
};

// 读取电池供电电压（注意：GPIO13 属 ESP32 ADC2，仅在开启 WiFi 前调用）
float hwReadVinVolt();
void  hwCheckVinVolt();

// 底层外设初始化
void hwInitPinsAndEncoders();
void hwInitImu();
void hwInitMotors();

// 高频运行时接口（Core 1 调用）
void hwReadImu(ImuSample &out);
void hwLoopFOC();
void hwMoveMotors();
void hwGetWheelStates(float &v0, float &v1, float &a0, float &a1);
void hwSetMotorTargets(float u0, float u1);
void hwStopMotors();
void hwCutMotorPwm();
