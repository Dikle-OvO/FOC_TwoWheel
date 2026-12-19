#pragma once
#include <Arduino.h>

// ==================== WiFi 与网络端口配置 ====================
#define WIFI_SSID               "Rua"
#define WIFI_PASS               "20030115hjg."
#define MDNS_HOST               "balance"
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define CMD_TIMEOUT_MS          600       // 超过 600ms 未收到遥控包则自动归零
#define HTTP_PORT               80
#define WS_PORT                 81
#define UDP_CTRL_PORT           4210      // UDP 低延迟控制与 PING 监听端口
#define UDP_BEACON_PORT         4211      // UDP 局域网广播发现端口

// ==================== NVS Flash 配置 ====================
#define NVS_NAMESPACE           "bal_v4"
#define NVS_MAGIC               0xB41A2003UL

// ==================== 电源与硬件引脚配置 ====================
#define PIN_VIN_ADC             13        // 电源分压 ADC 引脚（属 ESP32 ADC2，仅在开启 WiFi 前读取）
#define VIN_SCALE               8.5f      // 分压比 1:8.5（7.5 kΩ / 1 kΩ）
#define UNDERVOLTAGE_THRES      11.1f

// 电机 0（左/右）与电机 1（右/左）PWM 及使能引脚
#define MOTOR_POLE_PAIRS        7
#define MOTOR_PWM_FREQ          30000     // 30kHz 超声频 MCPWM
#define MOTOR_SUPPLY_VOLT       12.0f
#define MOTOR_ALIGN_VOLT        2.0f

#define M0_PWM_A                32
#define M0_PWM_B                33
#define M0_PWM_C                25

#define M1_PWM_A                26
#define M1_PWM_B                27
#define M1_PWM_C                14

// 驱动总使能：板上无独立电机使能脚，FD6287 栅驱供电统一由 BL9342 10V 降压 DCDC 提供
// M_EN (IO12) 即该 DCDC 电源使能脚，拉高后双驱动芯片才上电；IO22/IO21 为编码器 CS0/CS1 预留脚
#define M_EN_PIN                12

// ==================== INA240A2 相电流采样引脚 ====================
// 双电机各两路低侧电流采样，全部属 ADC1（仅输入脚），开启 WiFi 后仍可正常读取
#define M0_CS1                  39        // SENSOR_VN (IO39)
#define M0_CS2                  36        // SENSOR_VP (IO36)
#define M1_CS1                  35
#define M1_CS2                  34

// I2C 总线引脚与地址
#define I2C0_SDA                19
#define I2C0_SCL                18
#define I2C1_SDA                23
#define I2C1_SCL                5
#define I2C_CLOCK_HZ            400000UL
#define BMI160_I2C_ADDR         0x69

// 若车轮方向不对，可取反这里的宏定义
#define M0_DIR                  1
#define M1_DIR                  1

// ==================== 实时控制与黑匣子采样配置 ====================
#define CONTROL_PERIOD_US       2500      // 400Hz 固定周期姿态与控制环 (2.5ms)
#define TRACE_DIVIDER           4         // 每 4 次控制环记录 1 帧波形 -> 100Hz 采样
#define TRACE_LEN               600       // 600 帧 = 最近 6.0 秒完整 100Hz 黑匣子数据
