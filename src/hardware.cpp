#include "hardware.h"
#include "app_state.h"
#include "config.h"
#include <Wire.h>
#include <SimpleFOC.h>
#include <BMI160Gen.h>

namespace {

MagneticSensorI2C s_sensor0 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C s_sensor1 = MagneticSensorI2C(AS5600_I2C);

BLDCMotor      s_motor0  = BLDCMotor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM s_driver0 = BLDCDriver3PWM(M0_PWM_A, M0_PWM_B, M0_PWM_C);

BLDCMotor      s_motor1  = BLDCMotor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM s_driver1 = BLDCDriver3PWM(M1_PWM_A, M1_PWM_B, M1_PWM_C);

} // namespace

float hwReadVinVolt() {
  return analogReadMilliVolts(PIN_VIN_ADC) * VIN_SCALE / 1000.0f;
}

void hwCheckVinVolt() {
  float vinVolt = hwReadVinVolt();
  while (vinVolt <= UNDERVOLTAGE_THRES) {
    vinVolt = hwReadVinVolt();
    delay(100);
    Serial.printf("等待上电,当前电压 %.2fV\n", vinVolt);
  }
  stateSetBootVinVolt(vinVolt);
  Serial.printf("正在校准电机...当前电压 %.2fV\n", vinVolt);
}

void hwInitPinsAndEncoders() {
  pinMode(M0_PWM_A, INPUT_PULLUP);
  pinMode(M0_PWM_B, INPUT_PULLUP);
  pinMode(M0_PWM_C, INPUT_PULLUP);
  pinMode(M1_PWM_A, INPUT_PULLUP);
  pinMode(M1_PWM_B, INPUT_PULLUP);
  pinMode(M1_PWM_C, INPUT_PULLUP);

  Wire.begin(I2C0_SDA, I2C0_SCL, I2C_CLOCK_HZ);
  Wire1.begin(I2C1_SDA, I2C1_SCL, I2C_CLOCK_HZ);
  s_sensor0.init(&Wire);
  s_sensor1.init(&Wire1);

  // 将 AS5600 速度差分最小时间窗口从默认 0.1ms 提升至 5ms，抑制 12 位磁编 LSB 量化脉冲噪声
  s_sensor0.min_elapsed_time = 0.005f;
  s_sensor1.min_elapsed_time = 0.005f;

  // 拉高统一驱动使能 M_EN，开启 BL9342 10V 降压为双 FD6287 供电
  pinMode(M_EN_PIN, OUTPUT);
  digitalWrite(M_EN_PIN, 1);
}

void hwInitImu() {
  BMI160.begin(BMI160GenClass::I2C_MODE, Wire, BMI160_I2C_ADDR);
  BMI160.autoCalibrateGyroOffset();
  BMI160.setGyroRange(1000);
  BMI160.setAccelerometerRange(2);
  // 将陀螺仪与加速度计硬件采样率提升至 800Hz，消除 100Hz 阶梯延迟与拍频异响
  BMI160.setGyroRate(800);
  BMI160.setAccelerometerRate(800);
}

void hwInitMotors() {
  s_motor0.linkSensor(&s_sensor0);
  s_motor1.linkSensor(&s_sensor1);

  // 提升 MCPWM 载波频率至 30kHz（超出人耳 20kHz 听觉范围，降低高频电流声）
  s_driver0.pwm_frequency = MOTOR_PWM_FREQ;
  s_driver0.voltage_power_supply = MOTOR_SUPPLY_VOLT;
  s_driver0.init();
  s_motor0.linkDriver(&s_driver0);

  s_driver1.pwm_frequency = MOTOR_PWM_FREQ;
  s_driver1.voltage_power_supply = MOTOR_SUPPLY_VOLT;
  s_driver1.init();
  s_motor1.linkDriver(&s_driver1);

  s_motor0.voltage_sensor_align = MOTOR_ALIGN_VOLT;
  s_motor1.voltage_sensor_align = MOTOR_ALIGN_VOLT;

  // 电机轴速度低通滤波 (20ms)，配合外层平滑消除磁编颗粒声
  s_motor0.LPF_velocity.Tf = 0.020f;
  s_motor1.LPF_velocity.Tf = 0.020f;

  s_motor0.torque_controller = TorqueControlType::voltage;
  s_motor1.torque_controller = TorqueControlType::voltage;
  s_motor0.controller = MotionControlType::torque;
  s_motor1.controller = MotionControlType::torque;

  s_motor1.init();
  s_motor0.init();
  s_motor1.initFOC();
  s_motor0.initFOC();
}

void hwReadImu(ImuSample &out) {
  int ax, ay, az, gx, gy, gz;
  // 单次 12 字节 I2C 突发读取 6 轴 IMU，比原厂分两次读快一倍
  BMI160.readMotionSensor(ax, ay, az, gx, gy, gz);

  float accX = ax / 16384.0f;
  float accY = ay / 16384.0f;
  float accZ = az / 16384.0f;
  out.angleAccY = atan2f(accX, accZ + fabsf(accY)) * (-180.0f / PI);
  out.gyroY     = gy / 32.8f; // ±1000 dps
  out.gyroZ     = gz / 32.8f;
}

void hwLoopFOC() {
  s_motor0.loopFOC();
  s_motor1.loopFOC();
}

void hwMoveMotors() {
  s_motor0.move();
  s_motor1.move();
}

void hwGetWheelStates(float &v0, float &v1, float &a0, float &a1) {
  v0 = M0_DIR * s_motor0.shaft_velocity;
  v1 = M1_DIR * s_motor1.shaft_velocity;
  a0 = M0_DIR * s_motor0.shaft_angle;
  a1 = M1_DIR * s_motor1.shaft_angle;
}

void hwSetMotorTargets(float u0, float u1) {
  s_motor0.target = M0_DIR * u0;
  s_motor1.target = M1_DIR * u1;
}

void hwStopMotors() {
  s_motor0.target = 0.0f;
  s_motor1.target = 0.0f;
}

void hwCutMotorPwm() {
  s_motor0.target = 0.0f;
  s_motor1.target = 0.0f;
  s_driver0.setPwm(0, 0, 0);
  s_driver1.setPwm(0, 0, 0);
}
