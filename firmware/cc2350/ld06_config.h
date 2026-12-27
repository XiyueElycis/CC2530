/**
 * @file ld06_config.h
 * @brief CC2530 (提示词路径 firmware/cc2350) LD06 激光雷达透传固件集中配置常量。
 *
 * 硬件接线约束（必须严格遵守，3.3V TTL 电平，所有设备共地，禁止 5V 直接接入）：
 *   LD06 DATA (TX)       --->  CC2530 P11 (P1_1, Timer 1 Alt 2 Ch 1 硬件双边沿捕获 RX)
 *   ESP32-Nano D11 (TX)  --->  CC2530 P0.5 (USART1 Alt 1 RX, 硬件 UART)
 *   ESP32-Nano D12 (RX)  <---  CC2530 P0.4 (USART1 Alt 1 TX, 硬件 UART)
 *   GND                  <---  共地参考
 *
 * 电气安全提示：
 *   LD06 的 DATA 引脚为推挽 TX 输出，CC2530 的 P1.1 必须始终保持高阻输入（捕获模式），
 *   严禁在未隔离的情况下将 P1.1 配置为推挽输出驱动高/低电平，以免与 LD06 TX 发生总线冲突。
 */

#ifndef LD06_CONFIG_H
#define LD06_CONFIG_H

#include <ioCC2530.h>

/* 兼容 IAR 8051 独立工程（不依赖外部 hal_types.h）的定宽整数类型 */
typedef unsigned char   uint8_t;
typedef unsigned short  uint16_t;
typedef unsigned long   uint32_t;

/* ==================== 系统时钟常量 ==================== */
/* 系统主时钟 CLKSPD = 32 MHz (000)，外设定时时钟 TICKSPD = 16 MHz (001)，OSC32K = 1 (32kHz RC) */
#define LD06_CLKCONCMD_VALUE        0x88u
#define LD06_CLKCONSTA_MASK         0x47u
#define LD06_CLKCONSTA_EXPECT       0x08u
#define LD06_TIMER1_TICK_HZ         16000000UL

/* ==================== LD06 与 USART1 波特率常量 ==================== */
#define LD06_UART_BAUDRATE          230400UL
/* CC2530 32MHz 系统时钟下 USART1 = 230468.75 bps (+0.03% 误差)
 * 公式: Baud = 32,000,000 * (256 + BAUD_M) * 2^BAUD_E / 2^28
 */
#define LD06_UART1_BAUD_M           216u
#define LD06_UART1_BAUD_E           12u

/* ==================== 引脚与位掩码常量 ==================== */
/* LD06 DATA -> CC2530 P11 (P1_1) */
#define LD06_RX_PORT_NUM            1u
#define LD06_RX_PIN_NUM             1u
#define LD06_RX_P1_MASK             0x02u     /* P1_1 */
#define LD06_T1_ALTCFG_MASK         0x40u     /* PERCFG.T1CFG = 1 (Timer 1 Alt 2) */

/* ESP32-Nano <-> CC2530 USART1 Alt 1 (P0.4 TX / P0.5 RX) */
#define LD06_USART1_P0_MASK         0x30u     /* P0_4 (TX) | P0_5 (RX) */
#define LD06_USART1_PRIO_MASK       0xC0u
#define LD06_USART1_PRIO_VALUE      0x40u     /* USART1 优先于 USART0 */
#define LD06_USART1_UCR_FLUSH       0x80u
#define LD06_USART1_UCR_8N1_HI      0x02u     /* 8N1, 禁用流控, 停止位高电平 */
#define LD06_USART1_CSR_UART_RX     0xC0u     /* UART 模式 + 使能接收 */

/* ==================== Timer 1 边沿捕获定时参数 (16 MHz tick) ==================== */
/* 230400 bps 理论位宽 = 16,000,000 / 230,400 = 69.444 ticks
 * 9.5 位（停止位正中）= 9.5 * 69.444 = 659.72 ticks -> 660 ticks
 */
#define LD06_BIT_TICKS              69u
#define LD06_HALF_BIT_TICKS         35u
#define LD06_STOP_SAMPLE_TICKS      660u

/* Timer 1 控制与捕获模式寄存器值 */
#define LD06_T1CTL_FREE_DIV1        0x01u     /* Free-running, DIV = /1 (16 MHz) */
#define LD06_T1CCTL_FALLING_IE      0x42u     /* IM=1, Capture, 下降沿捕获 */
#define LD06_T1CCTL_BOTHEDGE_IE     0x43u     /* IM=1, Capture, 双边沿捕获 */
#define LD06_T1CCTL_COMPARE_IE      0x44u     /* IM=1, Compare, 比较中断使能 */
#define LD06_T1CCTL_DISABLED        0x00u
#define LD06_T1STAT_CH0IF           0x01u
#define LD06_T1STAT_CH1IF           0x02u

/* ==================== 缓冲区与状态灯常量 ==================== */
/* 必须为 2 的幂次，使用无锁 SPSC 环形缓冲区 */
#define LD06_RX_RING_SIZE           256u
#define LD06_RX_RING_MASK           (LD06_RX_RING_SIZE - 1u)

#define LD06_UPLINK_RING_SIZE       64u
#define LD06_UPLINK_RING_MASK       (LD06_UPLINK_RING_SIZE - 1u)

/* 板载状态指示 LED（P1.0 链路指示，P1.4 溢出指示；不占用 P1.1 / P0.4 / P0.5） */
#define LD06_LED_LINK_MASK          0x01u     /* P1_0 */
#define LD06_LED_OVF_MASK           0x10u     /* P1_4 */

/* 置 1 时启用独立调试串口 USART0 (P0.3/P0.2, 115200) 输出链路计数（绝不污染 P0.4 二进制流） */
#ifndef LD06_ENABLE_DIAG_USART0
#define LD06_ENABLE_DIAG_USART0     0
#endif

#endif /* LD06_CONFIG_H */
