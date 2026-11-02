#ifndef CONTROL_UART_H
#define CONTROL_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef UART_HOST_TEST
#include "mock_uart_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif

#include "uart_config.h"

extern volatile uint32_t g_uart1_rx_bytes;
extern volatile uint32_t g_uart1_rx_dropped;
extern volatile uint32_t g_uart1_rx_errors;
extern volatile uint32_t g_uart1_rx_gap_epoch;
extern volatile uint32_t g_uart1_rx_poll_gaps;
extern volatile uint32_t g_uart1_last_error;
extern volatile uint8_t g_uart1_last_rx_byte;
extern volatile uint32_t g_uart1_tx_frames, g_uart1_tx_bytes;
extern volatile uint32_t g_uart1_tx_busy, g_uart1_tx_errors, g_uart1_tx_timeouts;
extern volatile uint8_t g_uart1_tx_active;

/* Raspberry Pi USART1, PA9/PA10, 921600 binary protocol. Debug/VOFA uses
   debug_uart.h / USART2 PD5/PD6. One service-task RX consumer per port. */
HAL_StatusTypeDef UART1_StartReceive(void);
uint16_t UART1_Read(uint8_t *buffer, uint16_t capacity);
/* One RX consumer. DMA copies outside the interrupt mask, then validates the
   epoch/overrun before committing bytes. Returns at most UART1_RX_READ_MAX.
   Overflow, late polls and errors discard pending data and advance the epoch.
   Also retries an unarmed receiver after a HAL receive-start failure. */
uint16_t UART1_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch);
/* Explicit stop/clear discards queued commands; returns the new gap epoch. */
uint32_t UART1_DiscardReceive(void);
HAL_StatusTypeDef UART1_Send(const uint8_t *data, uint16_t length, uint32_t timeout_ms);
/* Task callers only. DMA TX copies data and cleans cache before returning;
   HAL_BUSY drops the
   new packet, never overwrites the in-flight packet or waits for completion. */
HAL_StatusTypeDef UART1_SendAsync(const uint8_t *data, uint16_t length);
void UART1_Process(void); /* Communication task: nonblocking stalled DMA abort. */

/* HAL callback dispatch, not application entry points. */
void UART1_RxCpltCallback(UART_HandleTypeDef *huart);
void UART1_RxErrorCallback(UART_HandleTypeDef *huart);
#ifndef UART_HOST_TEST
void UART1_RxDmaInit(UART_HandleTypeDef *huart);
void UART1_RxDmaDeInit(UART_HandleTypeDef *huart);
#endif

#ifdef __cplusplus
}
#endif
#endif
