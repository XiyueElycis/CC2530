/**
 * @file config.h
 * @brief ESP32-S3-Nano (arduino:esp32:nano_nora) LD06 UART1 透传与 BLE 网关集中配置常量。
 *
 * 硬件接线约束（所有设备共地，3.3V TTL，严禁 5V 直接接入）：
 *   ESP32-Nano D11 (GPIO38, TX) ---> CC2530 P0.5 (USART1 Alt 1 RX)
 *   ESP32-Nano D12 (GPIO47, RX) <--- CC2530 P0.4 (USART1 Alt 1 TX)
 *   LD06 DATA (TX)              ---> CC2530 P11 (P1_1)
 */

#pragma once

#include <Arduino.h>

// ==================== 硬件串口与引脚映射常量 ====================
// D11/D12 非 ESP32 默认 UART0 引脚，必须显式重映射到硬件串口 Serial1 (UART_NUM_1)
// 230400 波特率严禁使用 SoftwareSerial
constexpr uint32_t LD06_UART_BAUD      = 230400UL;
constexpr uint32_t SERIAL_CONFIG       = SERIAL_8N1;
constexpr int      PIN_UART_TX         = D11;   // TX -> CC2530 P0.5 (RX)
constexpr int      PIN_UART_RX         = D12;   // RX <- CC2530 P0.4 (TX)
HardwareSerial    &LD06_UART_PORT      = Serial1;

// 230400 bps 高速突发流需要充足的硬件 UART 驱动缓冲，防止溢出丢帧
constexpr size_t   UART_RX_BUFFER_SIZE = 8192;
constexpr size_t   UART_TX_BUFFER_SIZE = 4096;
constexpr size_t   READ_CHUNK_SIZE     = 512;

// ==================== 上行链路输出模式配置 ====================
// 使用 #define 整数常量，确保 C 预处理器 #if 条件编译严格生效
// 1: BLE NUS 网关（大 MTU 高速通知） + USB 串口透传（推荐默认：兼容前端网关与上位机串口）
// 2: 仅 USB 串口高速二进制透传（零 BLE 协议栈开销，适合纯串口联调）
// 3: 仅 BLE NUS 网关转发 LD06，USB 串口独立输出人类可读的帧计数与链路诊断日志
// 4: 仅 USB 诊断日志模式（纯测试 CC2530 -> ESP32-Nano 链路质量，不广播 BLE）
#define UPLINK_BLE_AND_USB   1
#define UPLINK_USB_ONLY      2
#define UPLINK_BLE_WITH_DIAG 3
#define UPLINK_DIAG_ONLY     4

#ifndef ESP32_UPLINK_MODE
#define ESP32_UPLINK_MODE UPLINK_BLE_AND_USB
#endif

// 仅在 UPLINK_BLE_AND_USB 下允许通过宏决定是否同步向 USB 串口透传原始二进制流
#ifndef ENABLE_USB_PASSTHROUGH
#define ENABLE_USB_PASSTHROUGH 1
#endif

#ifndef ENABLE_USB_STARTUP_BANNER
#define ENABLE_USB_STARTUP_BANNER 0
#endif

// ==================== BLE Nordic UART Service (NUS) 常量 ====================
// 与团队既有 pc/ble_nus.py 和 firmware/esp32_gateway/esp32_gateway.ino 保持完全一致
constexpr char     BLE_DEVICE_NAME[]   = "IoT-Nano-Gateway";
constexpr char     BLE_NUS_SVC_UUID[]  = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char     BLE_NUS_RX_UUID[]   = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char     BLE_NUS_TX_UUID[]   = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr uint16_t BLE_PREFERRED_MTU   = 247;   // 单包有效载荷 244 字节，远超 20B 限制
constexpr size_t   BLE_MAX_FRAGMENT    = 244;   // 运行时仍按协商 MTU - 3 动态限幅

// ==================== LD06 帧边界统计常量（仅作计数与链路监测，不改动字节流） ====================
constexpr uint8_t  LD06_FRAME_HEADER   = 0x54;
constexpr uint8_t  LD06_POINT_MASK     = 0x1F;
constexpr uint8_t  LD06_POINTS_COUNT   = 12;
constexpr size_t   LD06_FRAME_LENGTH   = 47;

// ==================== 状态指示与诊断定时 ====================
constexpr uint32_t STATUS_LOG_MS       = 2000;
constexpr uint32_t LINK_ACTIVE_TIMEOUT = 1500;  // 超过 1.5s 无数据则标记为 LINK_IDLE
constexpr int      PIN_STATUS_LED      = LED_BUILTIN;
