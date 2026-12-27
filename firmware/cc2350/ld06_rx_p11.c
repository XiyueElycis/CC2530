/**
 * @file ld06_rx_p11.c
 * @brief CC2530 P11 (P1_1) 230400 bps Timer 1 Alt 2 Ch 1 硬件双边沿捕获 UART 接收实现。
 */

#include "ld06_rx_p11.h"
#include "ld06_config.h"

/* 无锁单生产者(ISR) / 单消费者(main) 环形缓冲区 */
static volatile uint8_t  s_rx_ring[LD06_RX_RING_SIZE];
static volatile uint8_t  s_rx_head = 0u;
static volatile uint8_t  s_rx_tail = 0u;

/* 字节接收状态机变量（仅在 T1_VECTOR ISR 中访问） */
static volatile uint8_t  s_in_frame = 0u;
static volatile uint16_t s_start_tick = 0u;
static volatile uint16_t s_last_tick = 0u;
static volatile uint8_t  s_prev_level = 1u;
static volatile uint8_t  s_bit_count = 0u;
static volatile uint8_t  s_shift_byte = 0u;

/* 诊断计数（可通过 LD06_ENABLE_DIAG_USART0 或调试器观察误码情况） */
static volatile uint32_t s_rx_bytes = 0ul;
static volatile uint32_t s_framing_errors = 0ul;
static volatile uint32_t s_ring_overflows = 0ul;
static volatile uint32_t s_glitches = 0ul;

static void rx_reset_to_idle(void)
{
  s_in_frame = 0u;
  T1CCTL0 = LD06_T1CCTL_DISABLED;
  T1CCTL1 = LD06_T1CCTL_FALLING_IE;
}

static void rx_emit_byte(uint8_t value)
{
  uint8_t head = s_rx_head;
  uint8_t next = (uint8_t)((head + 1u) & LD06_RX_RING_MASK);
  if (next == s_rx_tail) {
    s_ring_overflows++;
    return;
  }
  s_rx_ring[head] = value;
  s_rx_head = next;
  s_rx_bytes++;
}

static void rx_finish_frame_from_level(uint8_t stop_level)
{
  if (stop_level == 0u) {
    s_framing_errors++;
  } else {
    uint8_t missing;
    if (s_bit_count < 9u) {
      missing = (uint8_t)(9u - s_bit_count);
      while (missing--) {
        s_shift_byte = (uint8_t)((s_shift_byte >> 1) | (s_prev_level ? 0x80u : 0x00u));
      }
    }
    rx_emit_byte(s_shift_byte);
  }
  rx_reset_to_idle();
}

void ld06_rx_p11_init(void)
{
  s_rx_head = 0u;
  s_rx_tail = 0u;
  s_in_frame = 0u;
  s_rx_bytes = 0ul;
  s_framing_errors = 0ul;
  s_ring_overflows = 0ul;
  s_glitches = 0ul;

  /* Timer 1 Alt 2: Ch 1 映射到 P1.1 (P11) */
  PERCFG |= LD06_T1_ALTCFG_MASK;

  /* 配置 P1.1 为外设输入 + 上拉（空闲保持高电平，防止悬空误触发） */
  P1SEL |= LD06_RX_P1_MASK;
  P1DIR &= (uint8_t)(~LD06_RX_P1_MASK);
  P1INP &= (uint8_t)(~LD06_RX_P1_MASK);
  P2INP &= (uint8_t)(~0x40u);  /* Port 1 全部使能上拉 */

  /* 停止 Timer 1，清空状态并配置自由运行 16 MHz (TICKSPD=16MHz, DIV=1) */
  T1CTL = 0x00u;
  T1CNTL = 0x00u;
  T1CNTH = 0x00u;
  T1CCTL0 = LD06_T1CCTL_DISABLED;
  T1CCTL1 = LD06_T1CCTL_FALLING_IE;
  T1STAT = 0x00u;
  T1IE = 1u;
  T1CTL = LD06_T1CTL_FREE_DIV1;
}

uint8_t ld06_rx_p11_available(void)
{
  return (uint8_t)((s_rx_head - s_rx_tail) & LD06_RX_RING_MASK);
}

uint8_t ld06_rx_p11_pop(uint8_t *out_byte)
{
  uint8_t tail = s_rx_tail;
  uint8_t head = s_rx_head;
  if (tail == head) {
    return 0u;
  }
  *out_byte = s_rx_ring[tail];
  s_rx_tail = (uint8_t)((tail + 1u) & LD06_RX_RING_MASK);
  return 1u;
}

void ld06_rx_p11_get_stats(ld06_rx_stats_t *out_stats)
{
  if (!out_stats) {
    return;
  }
  T1IE = 0u;
  out_stats->rx_bytes = s_rx_bytes;
  out_stats->rx_framing_errors = s_framing_errors;
  out_stats->rx_ring_overflows = s_ring_overflows;
  out_stats->rx_glitches = s_glitches;
  T1IE = 1u;
}

/**
 * Timer 1 中断服务程序：处理 Ch 1 (P1.1 边沿捕获) 与 Ch 0 (停止位中点比较)。
 */
#pragma vector = T1_VECTOR
__interrupt void ld06_timer1_rx_isr(void)
{
  uint8_t stat = T1STAT;

  if (stat & (LD06_T1STAT_CH0IF | LD06_T1STAT_CH1IF)) {
    T1STAT &= (uint8_t)(~(stat & (LD06_T1STAT_CH0IF | LD06_T1STAT_CH1IF)));
  }

  /* 1. 优先处理 Ch 1 硬件边沿捕获 */
  if (stat & LD06_T1STAT_CH1IF) {
    /* 必须先读 T1CC1L 再读 T1CC1H（CC2530 硬件锁存规则） */
    uint8_t low = T1CC1L;
    uint16_t now_tick = (uint16_t)low | ((uint16_t)T1CC1H << 8);
    uint8_t level = (P1 & LD06_RX_P1_MASK) ? 1u : 0u;

    if (!s_in_frame) {
      /* 空闲态收到下降沿：起始位开始 */
      if (level == 0u) {
        s_in_frame = 1u;
        s_start_tick = now_tick;
        s_last_tick = now_tick;
        s_prev_level = 0u;
        s_bit_count = 0u;
        s_shift_byte = 0u;

        T1CCTL1 = LD06_T1CCTL_BOTHEDGE_IE;
        /* 设定 Ch 0 在 9.5 bit（停止位正中）触发超时比较 */
        {
          uint16_t stop_tick = (uint16_t)(now_tick + LD06_STOP_SAMPLE_TICKS);
          T1CC0L = (uint8_t)(stop_tick & 0xFFu);
          T1CC0H = (uint8_t)(stop_tick >> 8);
          T1CCTL0 = LD06_T1CCTL_COMPARE_IE;
        }
      }
    } else {
      uint16_t elapsed = (uint16_t)(now_tick - s_start_tick);
      uint16_t total_bits = (uint16_t)((elapsed + LD06_HALF_BIT_TICKS) / LD06_BIT_TICKS);

      if (total_bits == 0u) {
        /* 短于半位宽的毛刺，忽略 */
        s_glitches++;
      } else if (total_bits > 10u) {
        /* 超时/严重漂移，放弃本字节并重新同步 */
        s_framing_errors++;
        rx_reset_to_idle();
      } else {
        uint16_t capped = (total_bits > 9u) ? 9u : total_bits;
        if (capped > s_bit_count) {
          uint8_t need = (uint8_t)(capped - s_bit_count);
          uint8_t bit_val = s_prev_level ? 0x80u : 0x00u;
          s_bit_count = (uint8_t)capped;
          while (need--) {
            s_shift_byte = (uint8_t)((s_shift_byte >> 1) | bit_val);
          }
        }
        s_last_tick = now_tick;
        s_prev_level = level;

        /* 已进入停止位区域 (>= 9.0 bit) 且电平回到高电平：立即完成本字节 */
        if (level == 1u && total_bits >= 9u) {
          rx_emit_byte(s_shift_byte);
          rx_reset_to_idle();
        }
      }
    }
  }

  /* 2. Ch 0 停止位中点比较中断（处理高位为 1 时无跳变的场景） */
  if (stat & LD06_T1STAT_CH0IF) {
    if (s_in_frame) {
      uint8_t stop_level = (P1 & LD06_RX_P1_MASK) ? 1u : 0u;
      rx_finish_frame_from_level(stop_level);
    } else {
      T1CCTL0 = LD06_T1CCTL_DISABLED;
    }
  }
}
