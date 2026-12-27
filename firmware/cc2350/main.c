/**
 * @file main.c
 * @brief CC2530 (接收板侧) LD06 230400 bps 透传桥接主程序。
 *
 * 数据链路：
 *   LD06 DATA (230400 8N1) ---> CC2530 P1.1 (Timer 1 Alt 2 Ch 1 捕获 RX)
 *                           ---> CC2530 P0.4 (USART1 Alt 1 TX, 230400 8N1)
 *                           ---> ESP32-Nano D12 (Serial1 RX)
 *   ESP32-Nano D11 (TX)    ---> CC2530 P0.5 (USART1 Alt 1 RX, 230400 8N1)
 *
 * 说明：
 * - 本固件只做原始字节流接收与转发，不解析 LD06 帧（帧解析与 CRC8 统一在 PC 端 LD06Parser 完成）。
 * - 与 ZStack 协调器集成时，可将 ld06_rx_p11.c 与 ld06_bridge_usart1.c 集成进现有工程，
 *   详细配置与 230400 误码率验证步骤见同目录 README.md。
 */

#include <ioCC2530.h>
#include "ld06_config.h"
#include "ld06_rx_p11.h"
#include "ld06_bridge_usart1.h"

uint8_t ld06_get_last_uplink_byte(void);

/* 仅在联调定位零字节故障时置 1：无转发流量时周期通过 P0.4 输出诊断行；
 * 正常生产/透传模式必须保持 0，确保 P0.4 仅输出纯净 LD06 二进制流。
 */
#ifndef LD06_DIAG_SELFTEST
#define LD06_DIAG_SELFTEST 0
#endif

#if LD06_DIAG_SELFTEST
static void diag_putc(char c)
{
  uint32_t guard = 50000ul;
  while (!UTX1IF && guard--) {}
  UTX1IF = 0u;
  U1DBUF = (uint8_t)c;
}

static void diag_puts(const char *s)
{
  while (*s) {
    diag_putc(*s++);
  }
}

static void diag_puthex16(uint16_t v)
{
  static const char hex[] = "0123456789ABCDEF";
  diag_putc(hex[(v >> 12) & 0xFu]);
  diag_putc(hex[(v >> 8) & 0xFu]);
  diag_putc(hex[(v >> 4) & 0xFu]);
  diag_putc(hex[v & 0xFu]);
}

static void diag_putu32(uint32_t v)
{
  char buf[12];
  uint8_t n = 0u;
  if (v == 0ul) {
    diag_putc('0');
    return;
  }
  while (v > 0ul && n < sizeof(buf)) {
    buf[n++] = (char)('0' + (v % 10ul));
    v /= 10ul;
  }
  while (n > 0u) {
    diag_putc(buf[--n]);
  }
}

static void diag_report(const char *tag)
{
  ld06_rx_stats_t rx_stats;
  ld06_usart1_stats_t u1_stats;
  uint8_t t_l = T1CNTL;
  uint16_t t1_cnt = (uint16_t)t_l | ((uint16_t)T1CNTH << 8);
  ld06_rx_p11_get_stats(&rx_stats);
  ld06_bridge_usart1_get_stats(&u1_stats);
  diag_puts("[CC2530] ");
  diag_puts(tag);
  diag_puts(" P1=0x");
  diag_puthex16((uint16_t)P1);
  diag_puts(" T1=0x");
  diag_puthex16(t1_cnt);
  diag_puts(" rx=");
  diag_putu32(rx_stats.rx_bytes);
  diag_puts(" tx=");
  diag_putu32(u1_stats.tx_bytes);
  diag_puts(" fe=");
  diag_putu32(rx_stats.rx_framing_errors);
  diag_puts(" gl=");
  diag_putu32(rx_stats.rx_glitches);
  diag_puts(" u1rx=");
  diag_putu32(u1_stats.rx_bytes_from_esp32);
  diag_puts("\r\n");
}
#endif

static void clock_init_32m(void)
{
  /* 按 TI SWRU191F / ZStack HAL 标准时序启动 32 MHz XOSC 并保留 32kHz RCOSC (bit7=1)
   * 注意：IAR 8051 V6.1.7 高优化下对 `(CLKCONSTA & mask) != expect` 存在误优化为死循环的问题，
   * 此处严格使用 ZStack HAL 验证过的直接等值比较 `CLKCONSTA != LD06_CLKCONCMD_VALUE`。
   */
  SLEEPCMD &= (uint8_t)(~0x04u);          /* 禁止掉电，使能 16MHz RC + 32MHz XOSC */
  while ((SLEEPSTA & 0x40u) == 0u) {}     /* 等待 32MHz XOSC 稳定 */
  CLKCONCMD = LD06_CLKCONCMD_VALUE;       /* 0x88: 32kHz RC, TICKSPD=16MHz, CLKSPD=32MHz, OSC=XOSC */
  while (CLKCONSTA != LD06_CLKCONCMD_VALUE) {
  }
}

static void status_leds_init(void)
{
  /* P1.0 (链路指示) / P1.4 (溢出指示) 配置为通用推挽输出，低电平点亮 */
  P1SEL &= (uint8_t)(~(LD06_LED_LINK_MASK | LD06_LED_OVF_MASK));
  P1DIR |= (LD06_LED_LINK_MASK | LD06_LED_OVF_MASK);
  P1 |= (LD06_LED_LINK_MASK | LD06_LED_OVF_MASK);
}

static volatile uint8_t s_uplink_last_byte = 0u;

static void on_uplink_byte(uint8_t byte)
{
  /* 预留给协调器扩展处理 ESP32 下行命令；严禁在此直接驱动 P1.1 输出以免与 LD06 TX 冲突 */
  s_uplink_last_byte = byte;
}

uint8_t ld06_get_last_uplink_byte(void)
{
  return s_uplink_last_byte;
}

void main(void)
{
  uint32_t idle_loops = 0ul;
  ld06_rx_stats_t rx_stats;
  ld06_usart1_stats_t u1_stats;

  clock_init_32m();
  status_leds_init();
  ld06_rx_p11_init();
  ld06_bridge_usart1_init();
  ld06_bridge_usart1_set_uplink_hook(on_uplink_byte);

  /* 提升中断优先级：
   * IPG1 (bit 1, Timer 1)  = level 3 (最高优先级，保障 230400 bps 捕获低抖动)
   * IPG3 (bit 3, USART1 RX) = level 2 (次高优先级，保障 ESP32 下行不丢字节)
   */
  IP0 |= 0x02u;
  IP1 |= 0x02u;
  IP0 &= (uint8_t)(~0x08u);
  IP1 |= 0x08u;

  EA = 1u;

#if LD06_DIAG_SELFTEST
  diag_report("BOOT");
#endif

  while (1) {
    /* 核心路径：立即将 P1.1 捕获到的 LD06 原始字节全速转发至 USART1 P0.4 */
    if (ld06_rx_p11_available() > 0u) {
      ld06_bridge_usart1_poll_tx();
      idle_loops = 0ul;
    } else {
      idle_loops++;
    }

    /* 处理来自 ESP32-Nano D11 -> P0.5 的双向通道字节 */
    ld06_bridge_usart1_poll_uplink();

    /* 周期性刷新状态指示灯（避免高频干扰主转发路径） */
    if ((idle_loops & 0x3FFFFul) == 0x3FFFFul) {
      ld06_rx_p11_get_stats(&rx_stats);
      ld06_bridge_usart1_get_stats(&u1_stats);
      if (rx_stats.rx_ring_overflows > 0ul || rx_stats.rx_framing_errors > 0ul) {
        P1 &= (uint8_t)(~LD06_LED_OVF_MASK);  /* 点亮溢出/帧错提示灯 */
      } else {
        P1 |= LD06_LED_OVF_MASK;
      }
      if (u1_stats.tx_bytes > 0ul) {
        P1 ^= LD06_LED_LINK_MASK;             /* 链路活跃时翻转 P1.0 */
      }
#if LD06_DIAG_SELFTEST
      else {
        diag_report("WAIT");
      }
#endif
    }
  }
}
