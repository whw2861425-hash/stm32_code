#include "control_uart.h"
#include "debug_uart.h"
#include "imu_uart.h"
#ifndef UART_HOST_TEST
#include "usart.h"
#endif
#include <string.h>

/* DMA1 cannot access DTCM. The linker places this dedicated, aligned section
   in AXI SRAM; no other data shares its cache lines. */
static uint8_t tx_buffer[UART1_TX_CAPACITY] __attribute__((section(".dma_tx"), aligned(32)));
static volatile uint8_t tx_aborting;
static uint16_t tx_length;
static uint32_t tx_started_ms;
volatile uint32_t g_uart1_tx_frames, g_uart1_tx_bytes;
volatile uint32_t g_uart1_tx_busy, g_uart1_tx_errors, g_uart1_tx_timeouts;
volatile uint8_t g_uart1_tx_active;

HAL_StatusTypeDef UART1_Send(const uint8_t *data, uint16_t length, uint32_t timeout_ms)
{
  /* Bounded API; the Pi binary state path uses UART1_SendAsync. */
  if ((data == NULL) || (length == 0U) || (timeout_ms == HAL_MAX_DELAY))
    return HAL_ERROR;
  if (__get_IPSR() != 0U)
    return HAL_ERROR;
  if (g_uart1_tx_active)
    return HAL_BUSY;
  return HAL_UART_Transmit(&huart1, data, length, timeout_ms);
}

HAL_StatusTypeDef UART1_SendAsync(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef result;
  uint32_t key;
  if (!data || length == 0U || length > UART1_TX_CAPACITY || __get_IPSR() != 0U)
    return HAL_ERROR;
  key = __get_PRIMASK();
  __disable_irq();
  if (g_uart1_tx_active || huart1.gState != HAL_UART_STATE_READY) {
    __set_PRIMASK(key);
    ++g_uart1_tx_busy;
    return HAL_BUSY;
  }
  g_uart1_tx_active = 1;
  tx_length = length;
  tx_started_ms = HAL_GetTick();
  __set_PRIMASK(key);
  /* Reservation prevents concurrent senders replacing an in-flight packet. */
  memcpy(tx_buffer, data, length);
  SCB_CleanDCache_by_Addr((uint32_t *)tx_buffer, (int32_t)UART_DMA_CACHE_BYTES(length));
  __DSB();
  result = HAL_UART_Transmit_DMA(&huart1, tx_buffer, length);
  if (result != HAL_OK) {
    g_uart1_tx_active = 0;
    tx_length = 0;
    if (result == HAL_BUSY)
      ++g_uart1_tx_busy;
    else
      ++g_uart1_tx_errors;
  }
  return result;
}

void UART1_Process(void)
{
  uint32_t key;
  if (!g_uart1_tx_active || tx_aborting ||
      (uint32_t)(HAL_GetTick() - tx_started_ms) < UART_TX_TIMEOUT_MS)
    return;
  key = __get_PRIMASK();
  __disable_irq();
  if (g_uart1_tx_active && (uint32_t)(HAL_GetTick() - tx_started_ms) >= UART_TX_TIMEOUT_MS) {
    /* Nonblocking DMA abort: do not mask the 1kHz control interrupt while
       polling DMA EN. Buffer remains reserved until abort completion. */
    tx_aborting = 1;
    if (HAL_UART_AbortTransmit_IT(&huart1) == HAL_OK) {
      ++g_uart1_tx_timeouts;
      ++g_uart1_tx_errors;
    } else
      tx_aborting = 0;
  }
  __set_PRIMASK(key);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) {
    UART2_TxCpltCallback(huart);
    return;
  }
  if (huart->Instance != USART1 || !g_uart1_tx_active || tx_aborting)
    return;
  ++g_uart1_tx_frames;
  g_uart1_tx_bytes += tx_length;
  tx_length = 0;
  g_uart1_tx_active = 0;
}
void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) {
    UART2_AbortTransmitCpltCallback(huart);
    return;
  }
  if (huart->Instance != USART1 || !tx_aborting)
    return;
  tx_length = 0;
  g_uart1_tx_active = tx_aborting = 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
    UART1_RxCpltCallback(huart);
  else if (huart->Instance == USART2)
    UART2_RxCpltCallback(huart);
  else if (huart->Instance == USART3)
    IMUUART_RxCpltCallback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) {
    IMUUART_ErrorCallback(huart);
    return;
  }
  if (huart->Instance == USART2) {
    UART2_ErrorCallback(huart);
    return;
  }
  if (huart->Instance != USART1)
    return;
  uint32_t error = huart->ErrorCode; /* RX rearm may clear HAL's live error. */
  UART1_RxErrorCallback(huart);
  if ((error & HAL_UART_ERROR_DMA) && g_uart1_tx_active && !tx_aborting) {
    /* HAL already terminated the failed DMA TX; release the copied packet. */
    tx_length = 0;
    g_uart1_tx_active = 0;
    ++g_uart1_tx_errors;
  }
}
