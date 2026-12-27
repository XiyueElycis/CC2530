/**
 * @file ld06_bridge_usart1.c
 * @brief CC2530 USART1 Alt 1 (P0.4 TX -> ESP32 D12, P0.5 RX <- ESP32 D11) 230400 bps 透传实现。
 *
 * 设计要点：
 * 1. 仅做字节流透传，绝不在 CC2530 侧解析 LD06 47 字节帧，也绝不向 P0.4 混入 ASCII 日志。
 * 2. P0.5 (RX) 接收 ESP32-Nano 下行字节并写入 64B 环形缓冲区，通过可选钩子交给上层（如协调器命令解析）。
 * 3. P0.4 (TX) 利用 CC2530 USART1 双缓冲 UTX1IF 全速发送来自 P1.1 的 LD06 原始字节流。
 */

#include "ld06_bridge_usart1.h"
#include "ld06_config.h"
#include "ld06_rx_p11.h"

static volatile uint8_t  s_uplink_ring[LD06_UPLINK_RING_SIZE];
static volatile uint8_t  s_uplink_head = 0u;
static volatile uint8_t  s_uplink_tail = 0u;

static volatile uint32_t s_tx_bytes = 0ul;
static volatile uint32_t s_uplink_rx_bytes = 0ul;
static volatile uint32_t s_uplink_overflows = 0ul;
static volatile uint32_t s_uart1_hw_errors = 0ul;

static ld06_uplink_rx_hook_t s_uplink_hook = 0;

void ld06_bridge_usart1_init(void)
{
  s_uplink_head = 0u;
  s_uplink_tail = 0u;
  s_tx_bytes = 0ul;
  s_uplink_rx_bytes = 0ul;
  s_uplink_overflows = 0ul;
  s_uart1_hw_errors = 0ul;

  /* USART1 Alt 1: P0.4 = TX, P0.5 = RX */
  PERCFG &= (uint8_t)(~0x02u);
  ADCCFG &= (uint8_t)(~LD06_USART1_P0_MASK);
  P0SEL |= LD06_USART1_P0_MASK;
  P0DIR |= 0x10u;                       /* P0.4 (TX) 输出方向 */
  P0DIR &= (uint8_t)(~0x20u);           /* P0.5 (RX) 输入方向 */

  /* Port 0 外设优先级：USART1 优先于 USART0 */
  P2DIR = (uint8_t)((P2DIR & (uint8_t)(~LD06_USART1_PRIO_MASK)) | LD06_USART1_PRIO_VALUE);

  /* 配置 USART1 为 230400 bps 8N1 (32 MHz 时钟下误差 +0.03%) */
  U1CSR = 0x80u;                      /* 选择 UART 模式 */
  U1UCR = LD06_USART1_UCR_FLUSH;      /* 清空单元 */
  U1BAUD = LD06_UART1_BAUD_M;         /* 216 */
  U1GCR = LD06_UART1_BAUD_E;          /* 12 -> 230468.75 bps */
  U1UCR = LD06_USART1_UCR_8N1_HI;     /* 8N1, 无流控, 停止位高电平 */
  U1CSR = LD06_USART1_CSR_UART_RX;    /* UART 模式 + 使能 RX */

  URX1IF = 0u;
  URX1IE = 1u;
  UTX1IF = 1u;                        /* 初始发送寄存器空闲 */
}

void ld06_bridge_usart1_set_uplink_hook(ld06_uplink_rx_hook_t hook)
{
  s_uplink_hook = hook;
}

uint8_t ld06_bridge_usart1_tx_ready(void)
{
  return (UTX1IF != 0u) ? 1u : 0u;
}

void ld06_bridge_usart1_poll_tx(void)
{
  uint8_t byte;
  if (!UTX1IF) {
    return;
  }
  if (ld06_rx_p11_pop(&byte)) {
    UTX1IF = 0u;
    U1DBUF = byte;
    s_tx_bytes++;
  }
}

void ld06_bridge_usart1_poll_uplink(void)
{
  uint8_t head = s_uplink_head;
  while (s_uplink_tail != head) {
    uint8_t tail = s_uplink_tail;
    uint8_t byte = s_uplink_ring[tail];
    s_uplink_tail = (uint8_t)((tail + 1u) & LD06_UPLINK_RING_MASK);
    if (s_uplink_hook != 0) {
      s_uplink_hook(byte);
    }
  }
}

void ld06_bridge_usart1_get_stats(ld06_usart1_stats_t *out_stats)
{
  if (!out_stats) {
    return;
  }
  URX1IE = 0u;
  out_stats->tx_bytes = s_tx_bytes;
  out_stats->rx_bytes_from_esp32 = s_uplink_rx_bytes;
  out_stats->rx_uplink_overflows = s_uplink_overflows;
  out_stats->uart1_hw_errors = s_uart1_hw_errors;
  URX1IE = 1u;
}

/**
 * USART1 接收中断：ESP32-Nano D11 (TX) -> CC2530 P0.5 (RX)。
 */
#pragma vector = URX1_VECTOR
__interrupt void ld06_usart1_rx_isr(void)
{
  uint8_t byte = U1DBUF;
  uint8_t next = (uint8_t)((s_uplink_head + 1u) & LD06_UPLINK_RING_MASK);

  URX1IF = 0u;
  if ((next == s_uplink_tail) || (U1CSR & 0x18u)) {
    s_uart1_hw_errors++;
    U1CSR &= (uint8_t)(~0x18u);  /* 清除 FE / ERR 标志 */
  } else {
    s_uplink_ring[s_uplink_head] = byte;
    s_uplink_head = next;
    s_uplink_rx_bytes++;
  }
}
