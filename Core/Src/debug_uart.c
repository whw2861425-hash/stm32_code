#include "debug_uart.h"
#ifndef UART_HOST_TEST
#include "usart.h"
#endif
#include <string.h>

static volatile uint8_t rx_buffer[UART2_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t rx_byte;
/* DMA1 cannot access DTCM. The linker places this dedicated, aligned section
   in AXI SRAM; no other data shares its cache lines. */
static uint8_t tx_buffer[UART2_TX_CAPACITY] __attribute__((section(".dma_tx"), aligned(32)));
static volatile uint8_t tx_aborting;
static uint16_t tx_length;
static uint32_t tx_started_ms;
volatile uint32_t g_uart2_tx_frames, g_uart2_tx_bytes;
volatile uint32_t g_uart2_tx_busy, g_uart2_tx_errors, g_uart2_tx_timeouts;
volatile uint8_t g_uart2_tx_active;

volatile uint32_t g_uart2_rx_bytes = 0;
volatile uint32_t g_uart2_rx_dropped = 0;
volatile uint32_t g_uart2_rx_errors = 0;
volatile uint32_t g_uart2_rx_gap_epoch = 0;
volatile uint32_t g_uart2_last_error = HAL_UART_ERROR_NONE;
volatile uint8_t g_uart2_last_rx_byte = 0;

HAL_StatusTypeDef UART2_StartReceive(void)
{
  return HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

uint16_t UART2_Read(uint8_t *buffer, uint16_t capacity)
{
  return UART2_ReadStream(buffer, capacity, NULL);
}

static void rx_gap(void)
{
  g_uart2_rx_dropped +=
      (uint16_t)((rx_head + UART2_RX_BUFFER_SIZE - rx_tail) % UART2_RX_BUFFER_SIZE);
  rx_tail = rx_head;
  ++g_uart2_rx_gap_epoch;
}
uint32_t UART2_DiscardReceive(void)
{
  uint32_t key = __get_PRIMASK(), epoch;
  __disable_irq();
  rx_gap();
  epoch = g_uart2_rx_gap_epoch;
  __set_PRIMASK(key);
  return epoch;
}
uint16_t UART2_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch)
{
  uint16_t count = 0;
  uint32_t key;
  if (buffer == NULL)
    return 0;
  key = __get_PRIMASK();
  __disable_irq();
  if (huart2.RxState == HAL_UART_STATE_READY && UART2_StartReceive() != HAL_OK) {
    ++g_uart2_rx_errors;
    rx_gap();
  }
  /* At most the 255-byte ring is copied. Epoch and bytes form one snapshot;
     an ISR flush cannot race consumer tail updates or splice two RX epochs. */
  while ((count < capacity) && (rx_tail != rx_head)) {
    buffer[count++] = rx_buffer[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) % UART2_RX_BUFFER_SIZE);
  }
  if (epoch)
    *epoch = g_uart2_rx_gap_epoch;
  __set_PRIMASK(key);
  return count;
}

HAL_StatusTypeDef UART2_Send(const uint8_t *data, uint16_t length, uint32_t timeout_ms)
{
  /* Bounded diagnostic API. VOFA and health reports use UART2_SendAsync. */
  if ((data == NULL) || (length == 0U) || (timeout_ms == HAL_MAX_DELAY))
    return HAL_ERROR;
  if (__get_IPSR() != 0U)
    return HAL_ERROR;
  if (g_uart2_tx_active)
    return HAL_BUSY;
  return HAL_UART_Transmit(&huart2, data, length, timeout_ms);
}

HAL_StatusTypeDef UART2_SendAsync(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef result;
  uint32_t key;
  if (!data || length == 0U || length > UART2_TX_CAPACITY || __get_IPSR() != 0U)
    return HAL_ERROR;
  key = __get_PRIMASK();
  __disable_irq();
  if (g_uart2_tx_active || huart2.gState != HAL_UART_STATE_READY) {
    __set_PRIMASK(key);
    ++g_uart2_tx_busy;
    return HAL_BUSY;
  }
  g_uart2_tx_active = 1;
  tx_length = length;
  tx_started_ms = HAL_GetTick();
  __set_PRIMASK(key);
  /* Reservation prevents concurrent senders replacing an in-flight packet. */
  memcpy(tx_buffer, data, length);
  SCB_CleanDCache_by_Addr((uint32_t *)tx_buffer, (int32_t)UART_DMA_CACHE_BYTES(length));
  __DSB();
  result = HAL_UART_Transmit_DMA(&huart2, tx_buffer, length);
  if (result != HAL_OK) {
    g_uart2_tx_active = 0;
    tx_length = 0;
    if (result == HAL_BUSY)
      ++g_uart2_tx_busy;
    else
      ++g_uart2_tx_errors;
  }
  return result;
}

void UART2_Process(void)
{
  uint32_t key;
  if (!g_uart2_tx_active || tx_aborting ||
      (uint32_t)(HAL_GetTick() - tx_started_ms) < UART_TX_TIMEOUT_MS)
    return;
  key = __get_PRIMASK();
  __disable_irq();
  if (g_uart2_tx_active && (uint32_t)(HAL_GetTick() - tx_started_ms) >= UART_TX_TIMEOUT_MS) {
    /* Nonblocking DMA abort: do not mask the 1kHz control interrupt while
       polling DMA EN. Buffer remains reserved until abort completion. */
    tx_aborting = 1;
    if (HAL_UART_AbortTransmit_IT(&huart2) == HAL_OK) {
      ++g_uart2_tx_timeouts;
      ++g_uart2_tx_errors;
    } else
      tx_aborting = 0;
  }
  __set_PRIMASK(key);
}

void UART2_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2 || !g_uart2_tx_active || tx_aborting)
    return;
  ++g_uart2_tx_frames;
  g_uart2_tx_bytes += tx_length;
  tx_length = 0;
  g_uart2_tx_active = 0;
}
void UART2_AbortTransmitCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2 || !tx_aborting)
    return;
  tx_length = 0;
  g_uart2_tx_active = tx_aborting = 0;
}

void UART2_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint16_t next;
  if (huart->Instance != USART2)
    return;
  /* Let ErrorCallback recover first: rearming here clears HAL's ErrorCode. */
  if (huart->ErrorCode != HAL_UART_ERROR_NONE)
    return;

  ++g_uart2_rx_bytes;
  g_uart2_last_rx_byte = rx_byte;
  next = (uint16_t)((rx_head + 1U) % UART2_RX_BUFFER_SIZE);
  if (next != rx_tail) {
    rx_buffer[rx_head] = rx_byte;
    rx_head = next;
  } else {
    rx_gap();
    ++g_uart2_rx_dropped; /* Entire discontinuous stream, including this byte. */
  }

  if (UART2_StartReceive() != HAL_OK) {
    ++g_uart2_rx_errors;
    rx_gap();
  }
}

void UART2_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
    return;
  if (huart->ErrorCode & ~HAL_UART_ERROR_DMA) {
    ++g_uart2_rx_errors;
    rx_gap();
  }
  g_uart2_last_error = huart->ErrorCode;
  if ((huart->ErrorCode & HAL_UART_ERROR_DMA) && g_uart2_tx_active && !tx_aborting) {
    /* HAL already terminated the failed DMA TX; release the copied packet. */
    tx_length = 0;
    g_uart2_tx_active = 0;
    ++g_uart2_tx_errors;
  }
  /* ORE aborts reception in HAL; FE/NE may leave the current receive active. */
  if ((huart->RxState == HAL_UART_STATE_READY) && (UART2_StartReceive() != HAL_OK)) {
    ++g_uart2_rx_errors;
    rx_gap();
  }
}
