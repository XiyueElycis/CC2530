/**
 * @file ld06_rx_p11.h
 * @brief CC2530 P11 (P1_1) 230400 bps 定时器硬件双边沿捕获接收驱动接口。
 *
 * 工作原理：
 * 1. 空闲态：Timer 1 自由运行 (16 MHz, 62.5ns/tick)，Ch 1 配置为下降沿捕获 (T1CCTL1 = 0x42)，
 *    在无数据时零中断开销。
 * 2. 起始位下降沿：硬件锁存 T1CC1，记录精确起始时间戳 rxStartTick，切换为双边沿捕获
 *    (T1CCTL1 = 0x43)，并设置 Ch 0 比较中断在 rxStartTick + 660 ticks (9.5 bit，停止位正中) 触发。
 * 3. 数据边沿：每次电平跳变由硬件锁存 T1CC1，按 (elapsed + 35) / 69 直接相对起始边沿计算
 *    位偏移（零累计舍入误差），将连续同电平位移入字节；若检测到停止位上升沿则提前出队。
 * 4. 停止位比较中断：若最高位为 1 导致停止位前无跳变，则在 9.5 bit 处由 Ch 0 比较中断补齐
 *    剩余位、校验 P1_1 == 1（有效停止位）后将字节写入无锁 256B SPSC 环形缓冲区。
 */

#ifndef LD06_RX_P11_H
#define LD06_RX_P11_H

#include "ld06_config.h"

typedef struct {
  volatile uint32_t rx_bytes;
  volatile uint32_t rx_framing_errors;
  volatile uint32_t rx_ring_overflows;
  volatile uint32_t rx_glitches;
} ld06_rx_stats_t;

void     ld06_rx_p11_init(void);
uint8_t  ld06_rx_p11_available(void);
uint8_t  ld06_rx_p11_pop(uint8_t *out_byte);
void     ld06_rx_p11_get_stats(ld06_rx_stats_t *out_stats);
__interrupt void ld06_timer1_rx_isr(void);

#endif /* LD06_RX_P11_H */
