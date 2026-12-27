/**
 * @file ld06_bridge_usart1.h
 * @brief CC2530 USART1 Alt 1 (P0.4 TX / P0.5 RX) 230400 bps 硬件串口透传接口。
 */

#ifndef LD06_BRIDGE_USART1_H
#define LD06_BRIDGE_USART1_H

#include "ld06_config.h"

typedef struct {
  volatile uint32_t tx_bytes;
  volatile uint32_t rx_bytes_from_esp32;
  volatile uint32_t rx_uplink_overflows;
  volatile uint32_t uart1_hw_errors;
} ld06_usart1_stats_t;

typedef void (*ld06_uplink_rx_hook_t)(uint8_t byte);

void    ld06_bridge_usart1_init(void);
void    ld06_bridge_usart1_poll_tx(void);
void    ld06_bridge_usart1_poll_uplink(void);
uint8_t ld06_bridge_usart1_tx_ready(void);
void    ld06_bridge_usart1_set_uplink_hook(ld06_uplink_rx_hook_t hook);
void    ld06_bridge_usart1_get_stats(ld06_usart1_stats_t *out_stats);
__interrupt void ld06_usart1_rx_isr(void);

#endif /* LD06_BRIDGE_USART1_H */
