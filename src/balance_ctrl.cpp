#include "balance_ctrl.h"
#include "app_state.h"
#include "config.h"
#include "hardware.h"
#include <SimpleFOC.h>

namespace {

LowPassFilter s_lpfGyroY{0.006f};
LowPassFilter s_lpfGyroZ{0.010f};
LowPassFilter s_lpfWheelVel{0.035f};
LowPassFilter s_lpfTurnVel{0.025f};
LowPassFilter s_lpfPitchCmd{0.025f};
LowPassFilter s_lpfThrottle{0.060f};
LowPassFilter s_lpfSteering{0.025f};

// Core 1 独占控制内部状态
float    s_lastAngleY        = 0.0f;
bool     s_firstImuSample    = true;
float    s_velIntegral       = 0.0f;
float    s_holdWheelPos      = 0.0f;
bool     s_isFallen          = false;
uint16_t s_uprightStableTicks = 0;

uint32_t s_lastCtrlUs        = 0;
uint32_t s_lastRateStatMs    = 0;
uint32_t s_focIterCount      = 0;
uint32_t s_ctrlIterCount     = 0;
uint8_t  s_traceSubCount     = 0;

void syncFilterParamsIfDirty(const ControlParams &p) {
  if (stateConsumeParamsDirty()) {
    s_lpfGyroY.Tf    = p.lpf_gyro_tf;
    s_lpfWheelVel.Tf = p.lpf_vel_tf;
    s_lpfPitchCmd.Tf = p.lpf_pitch_tf;
    s_lpfThrottle.Tf = p.lpf_throt_tf;
    s_lpfSteering.Tf = p.lpf_steer_tf;
  }
}

void runControlStep(float dt) {
  ControlParams p = stateGetParams();
  syncFilterParamsIfDirty(p);

  float curSteerNorm = 0.0f;
  float curThrotNorm = 0.0f;
  stateGetDriveCmd(curSteerNorm, curThrotNorm);
  bool doResetI = stateConsumeResetIntegrator();

  // 1. 更新双电机角度/角速度并送入上次目标力矩电压
  hwMoveMotors();

  // 2. 6 轴 IMU 突发采样与互补滤波姿态解算
  ImuSample imu;
  hwReadImu(imu);

  if (s_firstImuSample) {
    s_lastAngleY = imu.angleAccY;
    s_firstImuSample = false;
  } else {
    float tau = max(0.05f, p.imu_tau);
    float alpha = tau / (tau + dt);
    s_lastAngleY = alpha * (s_lastAngleY + imu.gyroY * dt) + (1.0f - alpha) * imu.angleAccY;
  }

  // mpuPitch = pitch_offset - lastAngleY，因此 d(mpuPitch)/dt = -gyroY
  float mpuPitch  = p.pitch_offset - s_lastAngleY;
  float pitchRate = s_lpfGyroY(-imu.gyroY);
  float yawRate   = s_lpfGyroZ(imu.gyroZ);

  // 3. 车轮平均线角速度、差速转向角速度与平均位移角
  float v0, v1, a0, a1;
  hwGetWheelStates(v0, v1, a0, a1);
  float wheelVel = s_lpfWheelVel((v0 + v1) * 0.5f);
  float turnVel  = s_lpfTurnVel((v0 - v1) * 0.5f);
  float wheelPos = (a0 + a1) * 0.5f;

  if (doResetI) {
    s_velIntegral = 0.0f;
    s_holdWheelPos = wheelPos;
  }

  // 4. 倾倒断电保护与扶正自动恢复
  if (!p.motor_enable || stateIsOtaInProgress() || fabsf(mpuPitch) > p.fall_angle) {
    s_isFallen = true;
    s_uprightStableTicks = 0;
  } else if (s_isFallen) {
    if (fabsf(mpuPitch) < 7.5f && fabsf(pitchRate) < 35.0f) {
      if (++s_uprightStableTicks >= 60) { // 连续 150ms 处于垂直附近则平顺恢复
        s_isFallen = false;
        s_velIntegral = 0.0f;
        s_holdWheelPos = wheelPos;
      }
    } else {
      s_uprightStableTicks = 0;
    }
  }

  float targetPitch = 0.0f;
  float uStb        = 0.0f;
  float uSteer      = 0.0f;

  if (s_isFallen) {
    s_velIntegral = 0.0f;
    s_holdWheelPos = wheelPos;
    hwStopMotors();
  } else {
    // 5. 速度外环 (PI + 静止位置锁止) -> 输出目标倾角 targetPitch
    float cmdVel = s_lpfThrottle(curThrotNorm * p.max_vel);
    float velErr = wheelVel - cmdVel;

    float posTerm = 0.0f;
    if (fabsf(curThrotNorm) > 0.03f || fabsf(curSteerNorm) > 0.05f) {
      s_holdWheelPos = wheelPos; // 行驶或转向时实时跟随当前位置
    } else {
      float posErr = constrain(wheelPos - s_holdWheelPos, -3.0f, 3.0f);
      posTerm = p.kp_pos * posErr;
    }

    float propTerm = p.kp_vel * velErr;
    float unclamped = propTerm + s_velIntegral + posTerm;
    // 条件积分抗饱和：仅在未饱和或正在退出饱和时累加积分
    if ((unclamped < p.max_target_pitch && unclamped > -p.max_target_pitch) ||
        (unclamped >= p.max_target_pitch && velErr < 0.0f) ||
        (unclamped <= -p.max_target_pitch && velErr > 0.0f)) {
      s_velIntegral += p.ki_vel * velErr * dt;
      s_velIntegral = constrain(s_velIntegral, -p.max_target_pitch, p.max_target_pitch);
    }

    // 先限幅再做低通滤波，避免大油门时滤波器内部状态过度饱和
    float rawTargetPitch = constrain(propTerm + s_velIntegral + posTerm,
                                     -p.max_target_pitch, p.max_target_pitch);
    targetPitch = s_lpfPitchCmd(rawTargetPitch);

    // 6. 直立内环 (状态反馈 PD + 实际轮速反电动势补偿)
    float pitchErr = mpuPitch + targetPitch;
    uStb = constrain(p.kp_stb * pitchErr + p.kd_stb * pitchRate + p.ff_vel * wheelVel,
                     -p.max_voltage, p.max_voltage);

    // 7. 转向差速闭环 (前馈 + 双轮差速反馈 + 可选陀螺仪航向阻尼)
    float cmdTurnVel = s_lpfSteering(p.steer_dir * curSteerNorm * p.max_turn_vel);
    uSteer = p.ff_turn * cmdTurnVel + p.kp_turn * (cmdTurnVel - turnVel) - p.kd_yaw * yawRate;
    uSteer = constrain(uSteer, -p.max_steer_v, p.max_steer_v);

    // 8. 混控输出至双电机 q 轴电压目标
    float maxTotalV = min(9.5f, p.max_voltage + p.max_steer_v);
    float u0 = constrain(uStb + uSteer, -maxTotalV, maxTotalV);
    float u1 = constrain(uStb - uSteer, -maxTotalV, maxTotalV);
    hwSetMotorTargets(u0, u1);
  }

  // 更新遥测快照
  stateUpdateTelemetry(s_lastAngleY, mpuPitch, pitchRate, yawRate,
                       wheelVel, turnVel, targetPitch,
                       s_velIntegral, uStb, uSteer, s_isFallen);

  // 100Hz 写入黑匣子波形环形缓冲区
  if (++s_traceSubCount >= TRACE_DIVIDER) {
    s_traceSubCount = 0;
    TraceSample sample;
    sample.ms          = millis();
    sample.angleY      = s_lastAngleY;
    sample.pitch       = mpuPitch;
    sample.pitchRate   = pitchRate;
    sample.yawRate     = yawRate;
    sample.wheelVel    = wheelVel;
    sample.turnVel     = turnVel;
    sample.targetPitch = targetPitch;
    sample.velI        = s_velIntegral;
    sample.uStb        = uStb;
    sample.uSteer      = uSteer;
    statePushTrace(sample);
  }
}

} // namespace

void balanceInit() {
  // 电机校准刚结束时静置 120ms，取 20 次加速度均值作为初始俯仰角，避免开机冲击
  delay(120);
  float sumAccAngle = 0.0f;
  for (int i = 0; i < 20; i++) {
    ImuSample imu;
    hwReadImu(imu);
    sumAccAngle += imu.angleAccY;
    delay(3);
  }
  s_lastAngleY     = sumAccAngle / 20.0f;
  s_firstImuSample = false;
  s_lastCtrlUs     = micros();
  s_lastRateStatMs = millis();
}

void balanceTick() {
  if (stateIsOtaInProgress()) {
    hwCutMotorPwm();
    delay(10);
    return;
  }

  // 1. 最高频运行双电机正弦 FOC 换相 (~1890Hz)
  hwLoopFOC();
  s_focIterCount++;

  // 2. 精准 400Hz 定时运行 IMU 与控制环
  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - s_lastCtrlUs;
  if (elapsedUs >= CONTROL_PERIOD_US) {
    float dt = elapsedUs * 1e-6f;
    if (dt > 0.02f) dt = CONTROL_PERIOD_US * 1e-6f;
    s_lastCtrlUs = nowUs;
    runControlStep(dt);
    s_ctrlIterCount++;
  }

  // 3. 每秒统计一次 FOC 环与控制环真实运行频率
  uint32_t nowMs = millis();
  if (nowMs - s_lastRateStatMs >= 1000) {
    float sec = (nowMs - s_lastRateStatMs) * 0.001f;
    stateUpdateLoopRates(s_focIterCount / sec, s_ctrlIterCount / sec);
    s_focIterCount  = 0;
    s_ctrlIterCount = 0;
    s_lastRateStatMs = nowMs;
  }
}
