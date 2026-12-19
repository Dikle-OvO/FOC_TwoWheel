#include "app_state.h"

namespace {

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

ControlParams s_params = makeDefaultParams();
bool s_paramsDirty = true;
bool s_reqResetIntegrator = false;

float s_steerNorm = 0.0f;
float s_throtNorm = 0.0f;
unsigned long s_lastCmdMs = 0;
unsigned long s_pulseEndMs = 0;

volatile bool  s_otaInProgress = false;
float          s_bootVinVolt = 0.0f;

// 遥测状态（Core 1 写入，Core 0 读取）
volatile bool  s_isFallen       = false;
volatile float s_telAngleY      = 0.0f;
volatile float s_telPitch       = 0.0f;
volatile float s_telPitchRate   = 0.0f;
volatile float s_telYawRate     = 0.0f;
volatile float s_telWheelVel    = 0.0f;
volatile float s_telTurnVel     = 0.0f;
volatile float s_telTargetPitch = 0.0f;
volatile float s_telVelI        = 0.0f;
volatile float s_telUStb        = 0.0f;
volatile float s_telUSteer      = 0.0f;
volatile float s_telFocHz       = 0.0f;
volatile float s_telCtrlHz      = 0.0f;

// 100Hz 波形环形缓冲区
TraceSample s_traceBuf[TRACE_LEN];
volatile uint32_t s_traceWriteIdx = 0;

} // namespace

ControlParams makeDefaultParams() {
  ControlParams p;
  p.kp_stb           = 0.52f;
  p.kd_stb           = 0.020f;
  p.ff_vel           = 0.075f;  // 实际轮速反电动势补偿 (严格小于实测 Ke≈0.095，起步不抵消前倾力矩)
  p.kp_vel           = 1.05f;
  p.ki_vel           = 0.55f;
  p.kp_pos           = 0.25f;
  p.pitch_offset     = 2.7f;    // 实测本机无摩擦偏置约 2.6~2.8 度
  p.kp_turn          = 0.32f;
  p.ff_turn          = 0.26f;
  p.kd_yaw           = 0.00f;
  p.steer_dir        = 1.0f;
  p.max_vel          = 22.0f;   // 提升极速 (~0.72 m/s)
  p.max_turn_vel     = 10.0f;
  p.max_target_pitch = 10.0f;   // 放宽倾角限幅，起步最大加速度 g*tan(10°) ≈ 1.73 m/s²
  p.max_voltage      = 7.5f;    // 预留反电动势补偿与急加速电压余量
  p.max_steer_v      = 3.2f;
  p.imu_tau          = 0.55f;
  p.lpf_gyro_tf      = 0.006f;
  p.lpf_vel_tf       = 0.035f;
  p.lpf_pitch_tf     = 0.025f;  // 缩短目标倾角滤波延迟 (0.05s -> 0.025s)
  p.lpf_throt_tf     = 0.060f;  // 缩短油门平滑延迟 (0.12s -> 0.06s)，起步更干脆
  p.lpf_steer_tf     = 0.025f;
  p.fall_angle       = 38.0f;
  p.motor_enable     = 1;
  return p;
}

ControlParams stateGetParams() {
  ControlParams copy;
  portENTER_CRITICAL(&s_mux);
  copy = s_params;
  portEXIT_CRITICAL(&s_mux);
  return copy;
}

void stateSetParams(const ControlParams &p, bool resetIntegrator) {
  portENTER_CRITICAL(&s_mux);
  s_params = p;
  s_paramsDirty = true;
  if (resetIntegrator) {
    s_reqResetIntegrator = true;
  }
  portEXIT_CRITICAL(&s_mux);
}

bool stateConsumeParamsDirty() {
  bool dirty;
  portENTER_CRITICAL(&s_mux);
  dirty = s_paramsDirty;
  s_paramsDirty = false;
  portEXIT_CRITICAL(&s_mux);
  return dirty;
}

bool stateConsumeResetIntegrator() {
  bool req;
  portENTER_CRITICAL(&s_mux);
  req = s_reqResetIntegrator;
  s_reqResetIntegrator = false;
  portEXIT_CRITICAL(&s_mux);
  return req;
}

void stateSetDriveCmd(float normX, float normY, unsigned long holdMs) {
  normX = constrain(normX, -1.0f, 1.0f);
  normY = constrain(normY, -1.0f, 1.0f);
  unsigned long now = millis();
  portENTER_CRITICAL(&s_mux);
  s_steerNorm = normX;
  s_throtNorm = normY;
  s_lastCmdMs = now;
  s_pulseEndMs = (holdMs > 0) ? (now + holdMs) : 0;
  portEXIT_CRITICAL(&s_mux);
}

void stateGetDriveCmd(float &normX, float &normY) {
  portENTER_CRITICAL(&s_mux);
  normX = s_steerNorm;
  normY = s_throtNorm;
  portEXIT_CRITICAL(&s_mux);
}

void stateCheckCmdTimeout(unsigned long chkNowMs) {
  portENTER_CRITICAL(&s_mux);
  if (s_pulseEndMs > 0) {
    if ((long)(chkNowMs - s_pulseEndMs) >= 0) {
      s_steerNorm = 0.0f;
      s_throtNorm = 0.0f;
      s_pulseEndMs = 0;
    }
  } else if ((s_steerNorm != 0.0f || s_throtNorm != 0.0f) &&
             ((long)(chkNowMs - s_lastCmdMs) > CMD_TIMEOUT_MS)) {
    s_steerNorm = 0.0f;
    s_throtNorm = 0.0f;
  }
  portEXIT_CRITICAL(&s_mux);
}

void stateSetOtaInProgress(bool active) { s_otaInProgress = active; }
bool stateIsOtaInProgress() { return s_otaInProgress; }

void  stateSetBootVinVolt(float volt) { s_bootVinVolt = volt; }
float stateGetBootVinVolt() { return s_bootVinVolt; }

void stateUpdateTelemetry(float angleY, float pitch, float pitchRate, float yawRate,
                          float wheelVel, float turnVel, float targetPitch,
                          float velI, float uStb, float uSteer, bool fallen) {
  s_isFallen       = fallen;
  s_telAngleY      = angleY;
  s_telPitch       = pitch;
  s_telPitchRate   = pitchRate;
  s_telYawRate     = yawRate;
  s_telWheelVel    = wheelVel;
  s_telTurnVel     = turnVel;
  s_telTargetPitch = targetPitch;
  s_telVelI        = velI;
  s_telUStb        = uStb;
  s_telUSteer      = uSteer;
}

void stateUpdateLoopRates(float focHz, float ctrlHz) {
  s_telFocHz  = focHz;
  s_telCtrlHz = ctrlHz;
}

TelemetrySnapshot stateGetTelemetry() {
  TelemetrySnapshot snap;
  snap.bootVinVolt  = s_bootVinVolt;
  snap.angleY       = s_telAngleY;
  snap.pitch        = s_telPitch;
  snap.pitchRate    = s_telPitchRate;
  snap.yawRate      = s_telYawRate;
  snap.wheelVel     = s_telWheelVel;
  snap.turnVel      = s_telTurnVel;
  snap.targetPitch  = s_telTargetPitch;
  snap.velI         = s_telVelI;
  snap.uStb         = s_telUStb;
  snap.uSteer       = s_telUSteer;
  snap.focHz        = s_telFocHz;
  snap.ctrlHz       = s_telCtrlHz;
  snap.fallen       = s_isFallen;
  snap.motorEnabled = stateGetParams().motor_enable;
  return snap;
}

void statePushTrace(const TraceSample &sample) {
  uint32_t idx = s_traceWriteIdx % TRACE_LEN;
  s_traceBuf[idx] = sample;
  s_traceWriteIdx++;
}

uint32_t stateGetTraceWriteIdx() {
  return s_traceWriteIdx;
}

TraceSample stateGetTraceAt(uint32_t ringIndex) {
  return s_traceBuf[ringIndex % TRACE_LEN];
}
