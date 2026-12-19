#pragma once
#include <Arduino.h>
#include "config.h"

// ==================== 在线可调控制参数 ====================
struct ControlParams {
  float kp_stb;           // 直立环比例增益 (V / deg)
  float kd_stb;           // 直立环陀螺仪角速度阻尼 (V / (deg/s))
  float ff_vel;           // 实际轮速反电动势补偿 (V / (rad/s))
  float kp_vel;           // 速度外环比例增益 (deg / (rad/s))
  float ki_vel;           // 速度外环积分增益 (deg / rad)，自动消除重心偏移
  float kp_pos;           // 静止定点锁止增益 (deg / rad)
  float pitch_offset;     // 机械零点偏置角度 (deg)
  float kp_turn;          // 转向差速闭环比例增益 (V / (rad/s))
  float ff_turn;          // 转向差速前馈增益 (V / (rad/s))
  float kd_yaw;           // Z 轴陀螺仪航向阻尼 (V / (deg/s))
  float steer_dir;        // 转向方向 (1.0 或 -1.0)
  float max_vel;          // 最大前进/后退目标轮速 (rad/s)
  float max_turn_vel;     // 最大转向目标轮差速 (rad/s)
  float max_target_pitch; // 速度环输出最大倾角限幅 (deg)
  float max_voltage;      // 直立控制最大输出电压 (V)
  float max_steer_v;      // 转向叠加最大差速电压 (V)
  float imu_tau;          // 互补滤波时间常数 (s)，越大越抗车轮水平加速度干扰
  float lpf_gyro_tf;      // 陀螺仪角速度低通滤波时间常数 (s)
  float lpf_vel_tf;       // 编码器轮速低通滤波时间常数 (s)
  float lpf_pitch_tf;     // 目标倾角低通滤波时间常数 (s)
  float lpf_throt_tf;     // 油门指令平滑时间常数 (s)
  float lpf_steer_tf;     // 转向指令平滑时间常数 (s)
  float fall_angle;       // 倾倒保护断电阈值 (deg)
  int   motor_enable;     // 电机总使能 (1=开启, 0=关闭)
};

// ==================== 100Hz 黑匣子单帧样本 ====================
struct TraceSample {
  uint32_t ms;
  float angleY;
  float pitch;
  float pitchRate;
  float yawRate;
  float wheelVel;
  float turnVel;
  float targetPitch;
  float velI;
  float uStb;
  float uSteer;
};

// ==================== 实时遥测状态快照 ====================
struct TelemetrySnapshot {
  float bootVinVolt;
  float angleY;
  float pitch;
  float pitchRate;
  float yawRate;
  float wheelVel;
  float turnVel;
  float targetPitch;
  float velI;
  float uStb;
  float uSteer;
  float focHz;
  float ctrlHz;
  bool  fallen;
  int   motorEnabled;
};

// 默认参数工厂
ControlParams makeDefaultParams();

// 参数读写（线程安全，封装跨核临界区）
ControlParams stateGetParams();
void stateSetParams(const ControlParams &p, bool resetIntegrator = false);
bool stateConsumeParamsDirty();
bool stateConsumeResetIntegrator();

// 遥控指令读写与超时检查
void stateSetDriveCmd(float normX, float normY, unsigned long holdMs = 0);
void stateGetDriveCmd(float &normX, float &normY);
void stateCheckCmdTimeout(unsigned long chkNowMs);

// 系统标志与电压缓存
void  stateSetOtaInProgress(bool active);
bool  stateIsOtaInProgress();
void  stateSetBootVinVolt(float volt);
float stateGetBootVinVolt();

// 遥测数据更新与快照读取
void stateUpdateTelemetry(float angleY, float pitch, float pitchRate, float yawRate,
                          float wheelVel, float turnVel, float targetPitch,
                          float velI, float uStb, float uSteer, bool fallen);
void stateUpdateLoopRates(float focHz, float ctrlHz);
TelemetrySnapshot stateGetTelemetry();

// 100Hz 黑匣子环形缓冲区操作
void     statePushTrace(const TraceSample &sample);
uint32_t stateGetTraceWriteIdx();
TraceSample stateGetTraceAt(uint32_t ringIndex);
