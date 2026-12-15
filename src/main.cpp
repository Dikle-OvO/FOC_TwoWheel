#include <Arduino.h>
#include <SimpleFOC.h>
#include <BMI160Gen.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>


//蓝牙服务
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

//设置报警电压
#define UNDERVOLTAGE_THRES 11.1

//若车轮方向不对，可取反这里的宏定义
#define M0 1
#define M1 -1


//控制相关参数
float steering = 0;         //左右转
float throttle = 0;         //油门
float offsetParameters = 1.8; //偏置参数
float maxThrottle = 10; // 前进后退速度                                                                
float maxSteering = 10; //  转弯速度

//获取角度相关
float lastAngleY=0;  //返回的的y角度
int   ax,ay,az,gx,gy,gz; //加速度和角速度
float accX,accY,accZ,gyroY; 
float angleAccY;
float interval;//系统时间间隔
long  preInterval;

float mpuPitch;
float targetPitch;
float voltageControl;
float steeringAdj;

// 蓝牙变量
BLECharacteristic *pCharacteristic; //蓝牙特性
bool deviceConnected = false;       //判断连接

// 回调函数：用于监听客户端连接和断开
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
      Serial.println("客户端已连接");
    }

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      Serial.println("客户端已断开");
      // 重新开始广播，让设备可被再次扫描
      pServer->getAdvertising()->start();
    }
};

std::string receivedValue;          //传回数据
String resStr;//保存读取到的蓝牙信号
int Checkcomma; //判断是否含有逗号分隔
int length=0;//数据长度
float newSteering;
float newThrottle;

// 回调函数：用于监听客户端对特性的读写操作
class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      receivedValue = pCharacteristic->getValue();
      if (receivedValue.length() > 0) {
        Serial.print("Received Value: ");
        for (int j = 0; j < receivedValue.length(); j++){
          resStr += receivedValue[j];//保存读取到的蓝牙信号
          length++;
        }
        
        Checkcomma = resStr.indexOf(',');
        if(Checkcomma != -1){
          newSteering = resStr.substring(0,Checkcomma).toInt();
          newThrottle = resStr.substring(Checkcomma+1,length).toInt();
          steering = maxSteering * newSteering/1500;//转动
          throttle = maxThrottle * newThrottle/50;//前进后退
          length=0;
        }
        else{
          steering = 0;
          throttle = 0;
        }
        resStr = "";// 清空数据准备下次接收
      }
    }
};

//编码器初始化
MagneticSensorI2C sensor0 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);

//电机初始化
BLDCMotor motor0 = BLDCMotor(7);
BLDCDriver3PWM driver0 = BLDCDriver3PWM(32,33,25,22);

BLDCMotor motor1 = BLDCMotor(7);
BLDCDriver3PWM driver1  = BLDCDriver3PWM(26,27,14,12);

//直立环
PIDController pid_stb{0.31,0.00,0.001,100000,6}; //P,I,D,ramp,limit

//速度环
// PIDController pid_vel{.P = 1.20, .I = 0, .D = 0.11, .ramp = 10000, .limit = 6};
PIDController pid_vel{1.50,0,0.05,10000,6};//P,I,D,ramp,limit

// velocity control filtering 速度控制滤波，滤波时间常数为0.07
LowPassFilter lpf_pitch_cmd{0.07};//Tf

// low pass filters for user commands - throttle and steering 油门和转向滤波
LowPassFilter lpf_throttle{0.5}; //初始值0.5
LowPassFilter lpf_steering{0.1};//初始值0.1

//获取电源电压
float getVinVolt();

//检测电源电压
void checkVinVolt();

//电机使用引脚初始化
void pinInit();

//蓝牙初始化
void bledInit();

//电机初始化
void motorInit();
 
//获取陀螺仪角度
float getAngleY();

//陀螺仪初始化
void bmi160Init();

//获取倾斜方向
float getDirectionFactor(float angle);

void setup() {
  checkVinVolt();
  Serial.begin(115200);
  pinInit();
  bledInit();
  delay(100);
  bmi160Init();
  motorInit();
  preInterval = millis();//获取系统时间，用于陀螺仪
}

uint8_t k=0;

void loop() {
  motor0.loopFOC();
  motor1.loopFOC();
  motor0.move();
  motor1.move();

  // mpuPitch = -(getAngleY());  
  // targetPitch = lpf_pitch_cmd(pid_vel((M0 * motor0.shaft_velocity + M1 * motor1.shaft_velocity) / 2 - lpf_throttle(throttle)));
  // voltageControl = pid_stb(offsetParameters - mpuPitch + targetPitch);
  // steeringAdj = lpf_steering(steering);

  mpuPitch = offsetParameters -getAngleY();
  targetPitch = lpf_pitch_cmd(pid_vel((M0 * motor0.shaft_velocity + M1 * motor1.shaft_velocity) / 2 - lpf_throttle(throttle)));
  voltageControl = pid_stb( mpuPitch + targetPitch);
  steeringAdj = lpf_steering(steering);

  motor0.target = M0 * (voltageControl + steeringAdj);
  motor1.target = M1 * (voltageControl - steeringAdj);
  
  if(k==100)
  {
    k=0;
    Serial.print(mpuPitch);
    Serial.print(",");
    Serial.println(voltageControl);
  }
  k++;
}

void checkVinVolt()
{
  float vinVolt = getVinVolt();
  while (vinVolt <= UNDERVOLTAGE_THRES) {
    vinVolt = getVinVolt();
    delay(100);
    Serial.printf("等待上电,当前电压%.2f\n", vinVolt);
  }
  Serial.printf("正在校准电机...当前电压%.2f\n", vinVolt);
}

float getVinVolt() {
  return analogReadMilliVolts(13) * 8.5 / 1000;
}


void pinInit(){
  //电机端口设置
  pinMode(32, INPUT_PULLUP);
  pinMode(33, INPUT_PULLUP);
  pinMode(25, INPUT_PULLUP);
  pinMode(26, INPUT_PULLUP);
  pinMode(27, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);

  // 编码器设置
  Wire.begin(19,18, 400000UL); 
  Wire1.begin(23,5, 400000UL); //23 5   13  15
  sensor0.init(&Wire);
  sensor1.init(&Wire1);
  
  //使能驱动芯片
  pinMode(12,OUTPUT);
  digitalWrite(12,1);
}

void bledInit(){
  Serial.println("初始化 BLE...");

  // 初始化 BLE 设备
  BLEDevice::init("平衡车");

  // 创建 BLE 服务器
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  // 创建 BLE 服务
  BLEService *pService = pServer->createService(SERVICE_UUID);

  // 创建 BLE 特性 (读/写)
  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ |
                      BLECharacteristic::PROPERTY_WRITE
                    );

  // 设置特性的回调监听
  pCharacteristic->setCallbacks(new MyCallbacks());

  // 设置初始值
  pCharacteristic->setValue("欢迎来到平衡车");

  // 启动服务
  pService->start();

  // 开始广播，使设备可以被扫描到
  pServer->getAdvertising()->start();
  Serial.println("等待客户端连接...");
}


void motorInit()
{
  // link the motor to the sensor
  motor0.linkSensor(&sensor0);
  motor1.linkSensor(&sensor1);

  // 速度环PID参数
  motor1.PID_velocity.P = 0.03;
  motor1.PID_velocity.I = 0.1;
  motor1.PID_velocity.D = 0;

  motor0.PID_velocity.P = 0.03;
  motor0.PID_velocity.I = 0.1;
  motor0.PID_velocity.D = 0;

  //电压设置
  motor0.voltage_sensor_align = 2;
  driver0.voltage_power_supply = 12;
  driver0.init();
  motor0.linkDriver(&driver0);
  motor1.voltage_sensor_align = 2;
  driver1.voltage_power_supply = 12;
  driver1.init();
  motor1.linkDriver(&driver1);

  //电机模式
  motor0.torque_controller = TorqueControlType::voltage;
  motor1.torque_controller = TorqueControlType::voltage;
  motor0.controller = MotionControlType::torque;
  motor1.controller = MotionControlType::torque;

  //使能监控
  motor1.useMonitoring(Serial);
  motor0.useMonitoring(Serial);

  //初始电机
  motor1.init();
  motor0.init();
  motor1.initFOC();
  motor0.initFOC();
}

void bmi160Init()
{
  BMI160.begin(BMI160GenClass::I2C_MODE,Wire,0X69);//使能BMI，地址为0X69，默认wrie
  BMI160.autoCalibrateGyroOffset();//自动硬件校准         
  BMI160.setGyroRange(1000);  //设置量程为1000
  BMI160.setGyroRate(100);    //陀螺仪采样频率
}


float getAngleY() 
{
  BMI160.readAccelerometer(ax, ay, az);//读取加速度
  BMI160.readGyro(gx,gy,gz);        //读取角速度

  accX = ((float)ax) / 16384.0;//换算加速度
  accY = ((float)ay) / 16384.0;
  accZ = ((float)az) / 16384.0;

  angleAccY = atan2(accX, accZ + abs(accY)) * 360 / -2.0 / PI; //转换y的旋转角度

  gyroY = ((float)gy) / 32.8;//量程1000

  interval = (millis() - preInterval) * 0.001;//获取系统时间

  lastAngleY = (0.98f * (lastAngleY + gyroY * interval)) + (0.02f * angleAccY);//互补滤波

  preInterval = millis();

  return lastAngleY; 
}


