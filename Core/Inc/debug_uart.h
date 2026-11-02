#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef UART_HOST_TEST
#include "mock_uart_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif

#include "uart_config.h"

extern volatile uint32_t g_uart2_rx_bytes;
extern volatile uint32_t g_uart2_rx_dropped;
extern volatile uint32_t g_uart2_rx_errors;
extern volatile uint32_t g_uart2_rx_gap_epoch;
extern volatile uint32_t g_uart2_last_error;
extern volatile uint8_t g_uart2_last_rx_byte;
extern volatile uint32_t g_uart2_tx_frames, g_uart2_tx_bytes;
extern volatile uint32_t g_uart2_tx_busy, g_uart2_tx_errors, g_uart2_tx_timeouts;
extern volatile uint8_t g_uart2_tx_active;

/* Debug USART2 PD5 TX / PD6 RX, 115200; MS901M USART3 pins in imu_uart_config.h. */
HAL_StatusTypeDef UART2_StartReceive(void);
uint16_t UART2_Read(uint8_t *buffer, uint16_t capacity);
/* Copies bytes and continuity epoch together under a bounded interrupt mask.
   RX overflow/errors discard buffered bytes; parser must reset on epoch change.
   Also retries an unarmed receiver after a HAL receive-start failure. */
uint16_t UART2_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch);
/* Explicit stop/clear discards queued commands; returns the new gap epoch. */
uint32_t UART2_DiscardReceive(void);
HAL_StatusTypeDef UART2_Send(const uint8_t *data, uint16_t length, uint32_t timeout_ms);
/* Task callers only. DMA TX copies data and cleans cache before returning;
   HAL_BUSY drops the
   new packet, never overwrites the in-flight packet or waits for completion. */
HAL_StatusTypeDef UART2_SendAsync(const uint8_t *data, uint16_t length);
void UART2_Process(void); /* Communication task: nonblocking stalled DMA abort. */

void UART2_TxCpltCallback(UART_HandleTypeDef *huart);
void UART2_AbortTransmitCpltCallback(UART_HandleTypeDef *huart);
void UART2_RxCpltCallback(UART_HandleTypeDef *huart);
void UART2_ErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif
#endif
