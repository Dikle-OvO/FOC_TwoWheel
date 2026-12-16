#include <Arduino.h>
#include <SimpleFOC.h>
#include <BMI160Gen.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include "web_ui.h"
#include "ws_mini.h"

// ==================== WiFi 与通信配置 ====================
#define WIFI_SSID "Rua"
#define WIFI_PASS "20030115hjg."
#define MDNS_HOST "balance"
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define CMD_TIMEOUT_MS 600        // 超过 600ms 未收到遥控包则自动归零
#define UDP_CTRL_PORT 4210        // UDP 低延迟控制与发现监听端口
#define UDP_BEACON_PORT 4211      // UDP 局域网广播发现端口

// ==================== 硬件配置 ====================
#define UNDERVOLTAGE_THRES 11.1f
#define CONTROL_PERIOD_US 2500    // 400Hz 固定周期姿态与控制环 (2.5ms)
#define TRACE_DIVIDER 4           // 每 4 次控制环记录 1 帧波形 -> 100Hz 采样
#define TRACE_LEN 600             // 600 帧 = 最近 6.0 秒完整 100Hz 黑匣子数据

// 若车轮方向不对，可取反这里的宏定义
#define M0 1
#define M1 1

// ==================== 在线可调控制参数结构体 ====================
struct ControlParams {
  float kp_stb;           // 直立环比例增益 (V / deg)
  float kd_stb;           // 直立环陀螺仪角速度阻尼 (V / (deg/s))
  float ff_vel;           // 速度前馈增益 (V / (rad/s)), 预先抵消电机反电动势 Ke*omega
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

ControlParams g_params = makeDefaultParams();
volatile bool g_paramsDirty = true;

// ==================== 100Hz 黑匣子波形环形缓冲区 ====================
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

TraceSample g_trace[TRACE_LEN];
volatile uint32_t g_traceWriteIdx = 0; // 单调递增写入计数

// ==================== 跨核同步与运行状态 ====================
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

float g_steerNorm = 0.0f;         // 归一化转向输入 [-1.0, 1.0]
float g_throtNorm = 0.0f;         // 归一化油门输入 [-1.0, 1.0]
unsigned long g_lastCmdMs = 0;
unsigned long g_pulseEndMs = 0;   // 自动脉冲测试截止时间

float g_bootVinVolt = 0.0f;
volatile bool g_otaInProgress = false;
volatile bool g_isFallen = false;
volatile float g_telAngleY = 0.0f;
volatile float g_telPitch = 0.0f;
volatile float g_telPitchRate = 0.0f;
volatile float g_telYawRate = 0.0f;
volatile float g_telWheelVel = 0.0f;
volatile float g_telTurnVel = 0.0f;
volatile float g_telTargetPitch = 0.0f;
volatile float g_telVelI = 0.0f;
volatile float g_telUStb = 0.0f;
volatile float g_telUSteer = 0.0f;
volatile float g_telFocHz = 0.0f;
volatile float g_telCtrlHz = 0.0f;

// ==================== 电机、传感器与滤波器实例 ====================
MagneticSensorI2C sensor0 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);

BLDCMotor motor0 = BLDCMotor(7);
BLDCDriver3PWM driver0 = BLDCDriver3PWM(32, 33, 25, 22);

BLDCMotor motor1 = BLDCMotor(7);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(26, 27, 14, 12);

LowPassFilter lpf_gyro_y{0.006f};
LowPassFilter lpf_gyro_z{0.010f};
LowPassFilter lpf_wheel_vel{0.035f};
LowPassFilter lpf_turn_vel{0.025f};
LowPassFilter lpf_pitch_cmd{0.025f};
LowPassFilter lpf_throttle{0.060f};
LowPassFilter lpf_steering{0.025f};

// 控制内部状态（Core 1 独占）
float lastAngleY = 0.0f;
bool  firstImuSample = true;
float velIntegral = 0.0f;
float holdWheelPos = 0.0f;
bool  isFallenLocal = false;
uint16_t uprightStableTicks = 0;
volatile bool g_reqResetIntegrator = false;

// 网络服务实例（Core 0 独占）
WebServer server(80);
MiniWebSocketServer wsServer(81);
WiFiUDP udp;
Preferences prefs;
bool mdnsStarted = false;

// 函数声明
float getVinVolt();
void checkVinVolt();
void pinInit();
void bmi160Init();
void motorInit();
void wifiInit();
void loadParamsFromNVS();
void saveParamsToNVS();
void setNormalizedCmd(float normX, float normY, unsigned long holdMs = 0);

// ==================== NVS 参数持久化 ====================
void loadParamsFromNVS() {
  prefs.begin("bal_v4", true);
  if (prefs.getUInt("magic", 0) == 0xB41A2003) {
    ControlParams p = makeDefaultParams();
    p.kp_stb           = prefs.getFloat("kp_stb", p.kp_stb);
    p.kd_stb           = prefs.getFloat("kd_stb", p.kd_stb);
    p.ff_vel           = prefs.getFloat("ff_vel", p.ff_vel);
    p.kp_vel           = prefs.getFloat("kp_vel", p.kp_vel);
    p.ki_vel           = prefs.getFloat("ki_vel", p.ki_vel);
    p.kp_pos           = prefs.getFloat("kp_pos", p.kp_pos);
    p.pitch_offset     = prefs.getFloat("offset", p.pitch_offset);
    p.kp_turn          = prefs.getFloat("kp_turn", p.kp_turn);
    p.ff_turn          = prefs.getFloat("ff_turn", p.ff_turn);
    p.kd_yaw           = prefs.getFloat("kd_yaw", p.kd_yaw);
    p.steer_dir        = prefs.getFloat("steer_dir", p.steer_dir);
    p.max_vel          = prefs.getFloat("max_vel", p.max_vel);
    p.max_turn_vel     = prefs.getFloat("max_tvel", p.max_turn_vel);
    p.max_target_pitch = prefs.getFloat("max_tp", p.max_target_pitch);
    p.max_voltage      = prefs.getFloat("max_v", p.max_voltage);
    p.max_steer_v      = prefs.getFloat("max_sv", p.max_steer_v);
    p.imu_tau          = prefs.getFloat("imu_tau", p.imu_tau);
    p.lpf_gyro_tf      = prefs.getFloat("tf_gyro", p.lpf_gyro_tf);
    p.lpf_vel_tf       = prefs.getFloat("tf_vel", p.lpf_vel_tf);
    p.lpf_pitch_tf     = prefs.getFloat("tf_pit", p.lpf_pitch_tf);
    p.lpf_throt_tf     = prefs.getFloat("tf_thr", p.lpf_throt_tf);
    p.lpf_steer_tf     = prefs.getFloat("tf_str", p.lpf_steer_tf);
    p.fall_angle       = prefs.getFloat("fall_ang", p.fall_angle);
    portENTER_CRITICAL(&g_mux);
    g_params = p;
    g_paramsDirty = true;
    portEXIT_CRITICAL(&g_mux);
    Serial.println("已从 Flash 加载调优参数");
  }
  prefs.end();
}

void saveParamsToNVS() {
  ControlParams p;
  portENTER_CRITICAL(&g_mux);
  p = g_params;
  portEXIT_CRITICAL(&g_mux);

  prefs.begin("bal_v4", false);
  prefs.putUInt("magic", 0xB41A2003);
  prefs.putFloat("kp_stb", p.kp_stb);
  prefs.putFloat("kd_stb", p.kd_stb);
  prefs.putFloat("ff_vel", p.ff_vel);
  prefs.putFloat("kp_vel", p.kp_vel);
  prefs.putFloat("ki_vel", p.ki_vel);
  prefs.putFloat("kp_pos", p.kp_pos);
  prefs.putFloat("offset", p.pitch_offset);
  prefs.putFloat("kp_turn", p.kp_turn);
  prefs.putFloat("ff_turn", p.ff_turn);
  prefs.putFloat("kd_yaw", p.kd_yaw);
  prefs.putFloat("steer_dir", p.steer_dir);
  prefs.putFloat("max_vel", p.max_vel);
  prefs.putFloat("max_tvel", p.max_turn_vel);
  prefs.putFloat("max_tp", p.max_target_pitch);
  prefs.putFloat("max_v", p.max_voltage);
  prefs.putFloat("max_sv", p.max_steer_v);
  prefs.putFloat("imu_tau", p.imu_tau);
  prefs.putFloat("tf_gyro", p.lpf_gyro_tf);
  prefs.putFloat("tf_vel", p.lpf_vel_tf);
  prefs.putFloat("tf_pit", p.lpf_pitch_tf);
  prefs.putFloat("tf_thr", p.lpf_throt_tf);
  prefs.putFloat("tf_str", p.lpf_steer_tf);
  prefs.putFloat("fall_ang", p.fall_angle);
  prefs.end();
  Serial.println("已保存调优参数到 Flash");
}

// ==================== 遥控指令设置 ====================
void setNormalizedCmd(float normX, float normY, unsigned long holdMs) {
  normX = constrain(normX, -1.0f, 1.0f);
  normY = constrain(normY, -1.0f, 1.0f);
  unsigned long now = millis();
  portENTER_CRITICAL(&g_mux);
  g_steerNorm = normX;
  g_throtNorm = normY;
  g_lastCmdMs = now;
  g_pulseEndMs = (holdMs > 0) ? (now + holdMs) : 0;
  portEXIT_CRITICAL(&g_mux);
}

void onWsMessage(const char *msg) {
  const char *comma = strchr(msg, ',');
  if (comma) {
    int rawX = constrain(atoi(msg), -100, 100);
    int rawY = constrain(atoi(comma + 1), -100, 100);
    setNormalizedCmd(rawX * 0.01f, rawY * 0.01f);
  }
}

// ==================== Setup & Core 1 高频实时控制 ====================
uint32_t lastCtrlUs = 0;
uint32_t lastRateStatMs = 0;
uint32_t focIterCount = 0;
uint32_t ctrlIterCount = 0;
uint8_t  traceSubCount = 0;

void initStartupAngle() {
  // 电机校准刚结束时静置 120ms，取 20 次加速度均值作为初始俯仰角，避免开机冲击
  delay(120);
  float sumAccAngle = 0.0f;
  for (int i = 0; i < 20; i++) {
    int ax, ay, az, gx, gy, gz;
    BMI160.readMotionSensor(ax, ay, az, gx, gy, gz);
    float accX = ax / 16384.0f;
    float accY = ay / 16384.0f;
    float accZ = az / 16384.0f;
    sumAccAngle += atan2f(accX, accZ + fabsf(accY)) * (-180.0f / PI);
    delay(3);
  }
  lastAngleY = sumAccAngle / 20.0f;
  firstImuSample = false;
}

void setup() {
  Serial.begin(115200);
  loadParamsFromNVS();
  checkVinVolt(); // 在启动 WiFi 前读取 ADC2(GPIO13) 电池电压
  pinInit();
  wifiInit();
  delay(50);
  bmi160Init();
  motorInit();
  initStartupAngle();

  lastCtrlUs = micros();
  lastRateStatMs = millis();
}

void runBalanceControlStep(float dt) {
  ControlParams p;
  float curSteerNorm, curThrotNorm;
  bool doResetI = false;

  portENTER_CRITICAL(&g_mux);
  p = g_params;
  curSteerNorm = g_steerNorm;
  curThrotNorm = g_throtNorm;
  if (g_paramsDirty) {
    g_paramsDirty = false;
    lpf_gyro_y.Tf    = p.lpf_gyro_tf;
    lpf_wheel_vel.Tf = p.lpf_vel_tf;
    lpf_pitch_cmd.Tf = p.lpf_pitch_tf;
    lpf_throttle.Tf  = p.lpf_throt_tf;
    lpf_steering.Tf  = p.lpf_steer_tf;
  }
  if (g_reqResetIntegrator) {
    g_reqResetIntegrator = false;
    doResetI = true;
  }
  portEXIT_CRITICAL(&g_mux);

  // 1. 更新双电机角度/角速度并把上次 target 送入 FOC 电压执行器
  motor0.move();
  motor1.move();

  // 2. 单次 I2C 突发读取 6 轴 IMU (12 字节)，比原先分两次读快一倍
  int ax, ay, az, gx, gy, gz;
  BMI160.readMotionSensor(ax, ay, az, gx, gy, gz);

  float accX = ax / 16384.0f;
  float accY = ay / 16384.0f;
  float accZ = az / 16384.0f;
  float angleAccY = atan2f(accX, accZ + fabsf(accY)) * (-180.0f / PI);

  float rawGyroY = gy / 32.8f; // ±1000 dps
  float rawGyroZ = gz / 32.8f;

  if (firstImuSample) {
    lastAngleY = angleAccY;
    firstImuSample = false;
  } else {
    float tau = max(0.05f, p.imu_tau);
    float alpha = tau / (tau + dt);
    lastAngleY = alpha * (lastAngleY + rawGyroY * dt) + (1.0f - alpha) * angleAccY;
  }

  // mpuPitch = pitch_offset - lastAngleY，因此 d(mpuPitch)/dt = -rawGyroY
  float mpuPitch  = p.pitch_offset - lastAngleY;
  float pitchRate = lpf_gyro_y(-rawGyroY);
  float yawRate   = lpf_gyro_z(rawGyroZ);

  // 3. 车轮平均线角速度、差速转向角速度与平均位移角
  float v0 = M0 * motor0.shaft_velocity;
  float v1 = M1 * motor1.shaft_velocity;
  float wheelVel = lpf_wheel_vel((v0 + v1) * 0.5f);
  float turnVel  = lpf_turn_vel((v0 - v1) * 0.5f);
  float wheelPos = (M0 * motor0.shaft_angle + M1 * motor1.shaft_angle) * 0.5f;

  if (doResetI) {
    velIntegral = 0.0f;
    holdWheelPos = wheelPos;
  }

  // 4. 倾倒断电保护与扶正自动恢复
  if (!p.motor_enable || g_otaInProgress || fabsf(mpuPitch) > p.fall_angle) {
    isFallenLocal = true;
    uprightStableTicks = 0;
  } else if (isFallenLocal) {
    if (fabsf(mpuPitch) < 7.5f && fabsf(pitchRate) < 35.0f) {
      if (++uprightStableTicks >= 60) { // 连续 150ms 处于垂直附近则平顺恢复
        isFallenLocal = false;
        velIntegral = 0.0f;
        holdWheelPos = wheelPos;
      }
    } else {
      uprightStableTicks = 0;
    }
  }

  float targetPitch = 0.0f;
  float uStb = 0.0f;
  float uSteer = 0.0f;

  if (isFallenLocal) {
    velIntegral = 0.0f;
    holdWheelPos = wheelPos;
    motor0.target = 0.0f;
    motor1.target = 0.0f;
  } else {
    // 5. 速度外环 (PI + 静止位置锁止) -> 输出目标倾角 targetPitch
    float cmdVel = lpf_throttle(curThrotNorm * p.max_vel);
    float velErr = wheelVel - cmdVel;

    float posTerm = 0.0f;
    if (fabsf(curThrotNorm) > 0.03f || fabsf(curSteerNorm) > 0.05f) {
      holdWheelPos = wheelPos; // 行驶或转向时实时跟随当前位置
    } else {
      float posErr = constrain(wheelPos - holdWheelPos, -3.0f, 3.0f);
      posTerm = p.kp_pos * posErr;
    }

    float propTerm = p.kp_vel * velErr;
    float unclamped = propTerm + velIntegral + posTerm;
    // 条件积分抗饱和：仅在未饱和或正在退出饱和时累加积分
    if ((unclamped < p.max_target_pitch && unclamped > -p.max_target_pitch) ||
        (unclamped >= p.max_target_pitch && velErr < 0.0f) ||
        (unclamped <= -p.max_target_pitch && velErr > 0.0f)) {
      velIntegral += p.ki_vel * velErr * dt;
      velIntegral = constrain(velIntegral, -p.max_target_pitch, p.max_target_pitch);
    }

    // 先限幅再做低通滤波，避免大油门时滤波器内部状态过度饱和（导致松杆刹停滞后）
    float rawTargetPitch = constrain(propTerm + velIntegral + posTerm,
                                     -p.max_target_pitch, p.max_target_pitch);
    targetPitch = lpf_pitch_cmd(rawTargetPitch);

    // 6. 直立内环 (状态反馈 PD + 实际轮速反电动势补偿)：
    //    用 wheelVel 而非 cmdVel 做反电势补偿，起步瞬间 wheelVel≈0 不会对抗车身前倾，
    //    轮子转起来后再同步抵消反电动势 Ke*omega（ff_vel < Ke 保证严格无源稳定）
    float pitchErr = mpuPitch + targetPitch;
    uStb = constrain(p.kp_stb * pitchErr + p.kd_stb * pitchRate + p.ff_vel * wheelVel,
                     -p.max_voltage, p.max_voltage);

    // 7. 转向差速闭环 (前馈 + 双轮差速反馈 + 可选陀螺仪航向阻尼)
    float cmdTurnVel = lpf_steering(p.steer_dir * curSteerNorm * p.max_turn_vel);
    uSteer = p.ff_turn * cmdTurnVel + p.kp_turn * (cmdTurnVel - turnVel) - p.kd_yaw * yawRate;
    uSteer = constrain(uSteer, -p.max_steer_v, p.max_steer_v);

    // 8. 混控输出至双电机 q 轴电压目标
    float maxTotalV = min(9.5f, p.max_voltage + p.max_steer_v);
    motor0.target = M0 * constrain(uStb + uSteer, -maxTotalV, maxTotalV);
    motor1.target = M1 * constrain(uStb - uSteer, -maxTotalV, maxTotalV);
  }

  // 更新遥测快照
  g_isFallen       = isFallenLocal;
  g_telAngleY      = lastAngleY;
  g_telPitch       = mpuPitch;
  g_telPitchRate   = pitchRate;
  g_telYawRate     = yawRate;
  g_telWheelVel    = wheelVel;
  g_telTurnVel     = turnVel;
  g_telTargetPitch = targetPitch;
  g_telVelI        = velIntegral;
  g_telUStb        = uStb;
  g_telUSteer      = uSteer;

  // 100Hz 写入黑匣子波形环形缓冲区
  if (++traceSubCount >= TRACE_DIVIDER) {
    traceSubCount = 0;
    uint32_t idx = g_traceWriteIdx % TRACE_LEN;
    g_trace[idx].ms          = millis();
    g_trace[idx].angleY      = lastAngleY;
    g_trace[idx].pitch       = mpuPitch;
    g_trace[idx].pitchRate   = pitchRate;
    g_trace[idx].yawRate     = yawRate;
    g_trace[idx].wheelVel    = wheelVel;
    g_trace[idx].turnVel     = turnVel;
    g_trace[idx].targetPitch = targetPitch;
    g_trace[idx].velI        = velIntegral;
    g_trace[idx].uStb        = uStb;
    g_trace[idx].uSteer      = uSteer;
    g_traceWriteIdx++;
  }
}

void loop() {
  if (g_otaInProgress) {
    driver0.setPwm(0, 0, 0);
    driver1.setPwm(0, 0, 0);
    delay(10);
    return;
  }

  // 1. 最高频运行双电机正弦 FOC 换相 (~3000Hz)
  motor0.loopFOC();
  motor1.loopFOC();
  focIterCount++;

  // 2. 精准 400Hz 定时运行 IMU 与控制环
  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - lastCtrlUs;
  if (elapsedUs >= CONTROL_PERIOD_US) {
    float dt = elapsedUs * 1e-6f;
    if (dt > 0.02f) dt = CONTROL_PERIOD_US * 1e-6f;
    lastCtrlUs = nowUs;
    runBalanceControlStep(dt);
    ctrlIterCount++;
  }

  // 3. 每秒统计一次 FOC 环与控制环真实运行频率
  uint32_t nowMs = millis();
  if (nowMs - lastRateStatMs >= 1000) {
    float sec = (nowMs - lastRateStatMs) * 0.001f;
    g_telFocHz  = focIterCount / sec;
    g_telCtrlHz = ctrlIterCount / sec;
    focIterCount = 0;
    ctrlIterCount = 0;
    lastRateStatMs = nowMs;
  }
}

// ==================== HTTP / WebSocket / UDP / OTA 接口 (Core 0) ====================
String buildParamsJson() {
  ControlParams p;
  portENTER_CRITICAL(&g_mux);
  p = g_params;
  portEXIT_CRITICAL(&g_mux);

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
  snprintf(buf, bufSize,
           "{\"ip\":\"%s\",\"vin\":%.2f,\"angleY\":%.3f,\"pitch\":%.3f,"
           "\"pitchRate\":%.2f,\"yawRate\":%.2f,\"vel\":%.3f,\"turnVel\":%.3f,"
           "\"targetPitch\":%.3f,\"velI\":%.3f,\"uStb\":%.3f,\"uSteer\":%.3f,"
           "\"focHz\":%.0f,\"ctrlHz\":%.0f,\"fallen\":%s,\"enabled\":%d,\"rssi\":%d}",
           WiFi.localIP().toString().c_str(),
           g_bootVinVolt, g_telAngleY, g_telPitch,
           g_telPitchRate, g_telYawRate, g_telWheelVel, g_telTurnVel,
           g_telTargetPitch, g_telVelI, g_telUStb, g_telUSteer,
           g_telFocHz, g_telCtrlHz,
           g_isFallen ? "true" : "false",
           g_params.motor_enable,
           WiFi.RSSI());
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleCtrl() {
  if (server.hasArg("x") && server.hasArg("y")) {
    int rawX = constrain(server.arg("x").toInt(), -100, 100);
    int rawY = constrain(server.arg("y").toInt(), -100, 100);
    setNormalizedCmd(rawX * 0.01f, rawY * 0.01f);
    server.send(200, "text/plain", "OK");
  } else {
    setNormalizedCmd(0, 0);
    server.send(400, "text/plain", "Missing x or y");
  }
}

void handlePulse() {
  // 安全定长测试脉冲，例如 /pulse?x=50&y=0&ms=300
  int rawX = constrain(server.arg("x").toInt(), -100, 100);
  int rawY = constrain(server.arg("y").toInt(), -100, 100);
  unsigned long ms = constrain(server.arg("ms").toInt(), 20, 1500);
  setNormalizedCmd(rawX * 0.01f, rawY * 0.01f, ms);
  server.send(200, "text/plain", "PULSE_OK");
}

void handleStatus() {
  char buf[384];
  buildStatusJson(buf, sizeof(buf));
  server.send(200, "application/json", buf);
}

void handleParams() {
  server.send(200, "application/json", buildParamsJson());
}

void handleSet() {
  if (server.hasArg("reset") && server.arg("reset").toInt() == 1) {
    portENTER_CRITICAL(&g_mux);
    g_params = makeDefaultParams();
    g_paramsDirty = true;
    g_reqResetIntegrator = true;
    portEXIT_CRITICAL(&g_mux);
  }

  ControlParams p;
  portENTER_CRITICAL(&g_mux);
  p = g_params;
  portEXIT_CRITICAL(&g_mux);

  auto upd = [&](const char *name, float &field, float lo, float hi) {
    if (server.hasArg(name)) {
      field = constrain(server.arg(name).toFloat(), lo, hi);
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

  if (server.hasArg("motor_enable")) {
    p.motor_enable = server.arg("motor_enable").toInt() ? 1 : 0;
  }
  if (server.hasArg("zero_here") && server.arg("zero_here").toInt() == 1) {
    p.pitch_offset = g_telAngleY;
  }

  bool resetI = server.hasArg("zero_here") || server.hasArg("reset_i") || server.hasArg("pitch_offset");

  portENTER_CRITICAL(&g_mux);
  g_params = p;
  g_paramsDirty = true;
  if (resetI) g_reqResetIntegrator = true;
  portEXIT_CRITICAL(&g_mux);

  if (server.hasArg("save") && server.arg("save").toInt() == 1) {
    saveParamsToNVS();
  }

  server.send(200, "application/json", buildParamsJson());
}

void handleTrace() {
  uint32_t n = TRACE_LEN;
  if (server.hasArg("n")) {
    n = constrain(server.arg("n").toInt(), 10, TRACE_LEN);
  }

  uint32_t endIdx = g_traceWriteIdx;
  uint32_t avail = min((uint32_t)TRACE_LEN, endIdx);
  if (n > avail) n = avail;
  uint32_t startIdx = endIdx - n;

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("ms,angleY,pitch,pitchRate,yawRate,vel,turnVel,targetPitch,velI,uStb,uSteer\n");

  char chunk[1024];
  size_t pos = 0;
  for (uint32_t i = startIdx; i < endIdx; i++) {
    const TraceSample &s = g_trace[i % TRACE_LEN];
    int written = snprintf(chunk + pos, sizeof(chunk) - pos,
                           "%lu,%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                           (unsigned long)s.ms, s.angleY, s.pitch, s.pitchRate, s.yawRate,
                           s.wheelVel, s.turnVel, s.targetPitch, s.velI, s.uStb, s.uSteer);
    if (written > 0) pos += written;
    if (pos > sizeof(chunk) - 160) {
      server.sendContent(chunk, pos);
      pos = 0;
    }
  }
  if (pos > 0) {
    server.sendContent(chunk, pos);
  }
  server.sendContent("");
}

void setupOtaRoutes() {
  server.on("/ota", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(ok ? 200 : 500, "text/plain", ok ? "OTA_OK_REBOOTING" : "OTA_FAIL");
    delay(300);
    if (ok) ESP.restart();
    g_otaInProgress = false;
  }, []() {
    HTTPUpload &upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      g_otaInProgress = true;
      setNormalizedCmd(0, 0);
      motor0.target = 0;
      motor1.target = 0;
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
        g_otaInProgress = false;
      }
    }
  });
}

void startMdnsIfNeeded() {
  if (!mdnsStarted && WiFi.status() == WL_CONNECTED) {
    if (MDNS.begin(MDNS_HOST)) {
      MDNS.addService("http", "tcp", 80);
      mdnsStarted = true;
      Serial.printf("mDNS 已启动: http://%s.local\n", MDNS_HOST);
    }
    udp.begin(UDP_CTRL_PORT);
    Serial.print("WiFi 已连接，IP: http://");
    Serial.println(WiFi.localIP());
  }
}

void processUdp() {
  int pktSize = udp.parsePacket();
  while (pktSize > 0) {
    char buf[96];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      if (strncmp(buf, "PING", 4) == 0) {
        char reply[128];
        snprintf(reply, sizeof(reply), "PONG ip=%s pitch=%.2f hz=%.0f",
                 WiFi.localIP().toString().c_str(), g_telPitch, g_telFocHz);
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.write((const uint8_t *)reply, strlen(reply));
        udp.endPacket();
      } else if (buf[0] == 'C' && buf[1] == ' ') {
        const char *comma = strchr(buf + 2, ',');
        if (comma) {
          int rawX = constrain(atoi(buf + 2), -100, 100);
          int rawY = constrain(atoi(comma + 1), -100, 100);
          setNormalizedCmd(rawX * 0.01f, rawY * 0.01f);
        }
      }
    }
    pktSize = udp.parsePacket();
  }
}

void wifiServerTask(void *pvParameters) {
  unsigned long lastReconnectTry = 0;
  unsigned long lastWsPushMs = 0;
  unsigned long lastBeaconMs = 0;

  for (;;) {
    unsigned long now = millis();

    if (WiFi.status() == WL_CONNECTED) {
      startMdnsIfNeeded();
      server.handleClient();
      wsServer.loop();
      processUdp();

      // WebSocket 120ms 实时遥测推送
      if (wsServer.hasClient() && (now - lastWsPushMs >= 120)) {
        lastWsPushMs = now;
        char sbuf[384];
        buildStatusJson(sbuf, sizeof(sbuf));
        wsServer.sendText(sbuf);
      }

      // 每 1000ms 发送 UDP 局域网广播信标，方便电脑端秒级自动发现小车 IP
      if (!g_otaInProgress && (now - lastBeaconMs >= 1000)) {
        lastBeaconMs = now;
        IPAddress ip = WiFi.localIP();
        IPAddress mask = WiFi.subnetMask();
        IPAddress bcast(ip[0] | (~mask[0]), ip[1] | (~mask[1]), ip[2] | (~mask[2]), ip[3] | (~mask[3]));
        char bmsg[128];
        snprintf(bmsg, sizeof(bmsg), "{\"tag\":\"DENGFOC_BAL_V4\",\"ip\":\"%s\",\"pitch\":%.2f,\"focHz\":%.0f}",
                 ip.toString().c_str(), g_telPitch, g_telFocHz);
        udp.beginPacket(bcast, UDP_BEACON_PORT);
        udp.write((const uint8_t *)bmsg, strlen(bmsg));
        udp.endPacket();
      }
    } else {
      setNormalizedCmd(0, 0);
      mdnsStarted = false;
      if (now - lastReconnectTry > 8000) {
        lastReconnectTry = now;
        WiFi.reconnect();
      }
    }

    // 检查定长测试脉冲到期或普通遥控超时归零
    // 注意: 必须在检查点重新取时间。now 是本轮循环开头的时间戳, 而 WS/HTTP/UDP 指令
    // 在循环中途才更新 g_lastCmdMs (比 now 新), 用旧 now 做无符号减法会下溢成巨大值,
    // 导致指令刚收到就被误判为超时而立即归零 (曾导致网页摇杆完全失效的根因)
    unsigned long chkNow = millis();
    portENTER_CRITICAL(&g_mux);
    if (g_pulseEndMs > 0) {
      if ((long)(chkNow - g_pulseEndMs) >= 0) {
        g_steerNorm = 0.0f;
        g_throtNorm = 0.0f;
        g_pulseEndMs = 0;
      }
    } else if ((g_steerNorm != 0.0f || g_throtNorm != 0.0f) && ((long)(chkNow - g_lastCmdMs) > CMD_TIMEOUT_MS)) {
      g_steerNorm = 0.0f;
      g_throtNorm = 0.0f;
    }
    portEXIT_CRITICAL(&g_mux);

    vTaskDelay(pdMS_TO_TICKS(3));
  }
}

void wifiInit() {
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

  server.on("/", HTTP_GET, handleRoot);
  server.on("/ctrl", HTTP_GET, handleCtrl);
  server.on("/pulse", HTTP_GET, handlePulse);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/params", HTTP_GET, handleParams);
  server.on("/set", HTTP_GET, handleSet);
  server.on("/trace", HTTP_GET, handleTrace);
  setupOtaRoutes();
  server.onNotFound([]() { server.send(404, "text/plain", "Not Found"); });
  server.begin();

  wsServer.begin(onWsMessage);

  xTaskCreatePinnedToCore(
      wifiServerTask,
      "wifiServerTask",
      6144,
      nullptr,
      1,
      nullptr,
      0);
}

// ==================== 硬件底层初始化 ====================
void checkVinVolt() {
  float vinVolt = getVinVolt();
  while (vinVolt <= UNDERVOLTAGE_THRES) {
    vinVolt = getVinVolt();
    delay(100);
    Serial.printf("等待上电,当前电压 %.2fV\n", vinVolt);
  }
  g_bootVinVolt = vinVolt;
  Serial.printf("正在校准电机...当前电压 %.2fV\n", vinVolt);
}

float getVinVolt() {
  return analogReadMilliVolts(13) * 8.5f / 1000.0f;
}

void pinInit() {
  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);
  pinMode(26, INPUT_PULLUP);
  pinMode(27, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);

  Wire.begin(19, 18, 400000UL);
  Wire1.begin(23, 5, 400000UL);
  sensor0.init(&Wire);
  sensor1.init(&Wire1);

  // 将 AS5600 速度差分最小时间窗口从默认 0.1ms 提升至 5ms，抑制 12 位磁编的 LSB 量化脉冲噪声
  sensor0.min_elapsed_time = 0.005f;
  sensor1.min_elapsed_time = 0.005f;

  pinMode(12, OUTPUT);
  digitalWrite(12, 1);
}

void bmi160Init() {
  BMI160.begin(BMI160GenClass::I2C_MODE, Wire, 0x69);
  BMI160.autoCalibrateGyroOffset();
  BMI160.setGyroRange(1000);
  BMI160.setAccelerometerRange(2);
  // 将陀螺仪与加速度计硬件采样率从原厂 100Hz 提升至 800Hz，消除 10ms 阶梯延迟与拍频异响
  BMI160.setGyroRate(800);
  BMI160.setAccelerometerRate(800);
}

void motorInit() {
  motor0.linkSensor(&sensor0);
  motor1.linkSensor(&sensor1);

  // 提升 MCPWM 载波频率至 30kHz（超出人耳 20kHz 听觉范围，进一步降低高频电流声）
  driver0.pwm_frequency = 30000;
  driver0.voltage_power_supply = 12;
  driver0.init();
  motor0.linkDriver(&driver0);

  driver1.pwm_frequency = 30000;
  driver1.voltage_power_supply = 12;
  driver1.init();
  motor1.linkDriver(&driver1);

  motor0.voltage_sensor_align = 2;
  motor1.voltage_sensor_align = 2;

  // 适当加大电机轴速度低通滤波 (默认 5ms -> 20ms)，配合外层平滑彻底消除磁编颗粒声
  motor0.LPF_velocity.Tf = 0.020f;
  motor1.LPF_velocity.Tf = 0.020f;

  motor0.torque_controller = TorqueControlType::voltage;
  motor1.torque_controller = TorqueControlType::voltage;
  motor0.controller = MotionControlType::torque;
  motor1.controller = MotionControlType::torque;

  motor1.init();
  motor0.init();
  motor1.initFOC();
  motor0.initFOC();
}
