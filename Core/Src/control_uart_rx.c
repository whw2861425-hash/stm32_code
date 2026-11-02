#include "control_uart.h"
#ifndef UART_HOST_TEST
#include "usart.h"
#endif
#include <string.h>

#ifndef UART_HOST_TEST
/* Application-owned RX stream. CubeMX owns TX streams 0/1; reserve stream2
   here and keep its MSP hooks in USER CODE blocks across regeneration. */
static DMA_HandleTypeDef hdma_pi_rx;
void UART1_RxDmaInit(UART_HandleTypeDef *huart)
{
#if UART1_RX_DMA_ENABLE
  hdma_pi_rx.Instance = DMA1_Stream2;
  hdma_pi_rx.Init.Request = DMA_REQUEST_USART1_RX;
  hdma_pi_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_pi_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_pi_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_pi_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_pi_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_pi_rx.Init.Mode = DMA_CIRCULAR;
  hdma_pi_rx.Init.Priority = DMA_PRIORITY_HIGH;
  hdma_pi_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_pi_rx) != HAL_OK)
    Error_Handler();
  __HAL_LINKDMA(huart, hdmarx, hdma_pi_rx);
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
#else
  (void)huart;
#endif
}
void UART1_RxDmaDeInit(UART_HandleTypeDef *huart)
{
#if UART1_RX_DMA_ENABLE
  (void)HAL_DMA_DeInit(huart->hdmarx);
  HAL_NVIC_DisableIRQ(DMA1_Stream2_IRQn);
#else
  (void)huart;
#endif
}
void DMA1_Stream2_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_pi_rx);
}
#endif

volatile uint32_t g_uart1_rx_bytes = 0;
volatile uint32_t g_uart1_rx_dropped = 0;
volatile uint32_t g_uart1_rx_errors = 0;
volatile uint32_t g_uart1_rx_gap_epoch = 0;
volatile uint32_t g_uart1_last_error = HAL_UART_ERROR_NONE;
volatile uint8_t g_uart1_last_rx_byte = 0;

volatile uint32_t g_uart1_rx_poll_gaps;

#if UART1_RX_DMA_ENABLE
/* Dedicated whole cache lines in DMA-accessible AXI SRAM. CPU never writes
   this buffer while DMA is active; read-side maintenance must invalidate only. */
static uint8_t rx_dma[UART1_RX_DMA_CAPACITY] __attribute__((section(".dma_rx"), aligned(32)));
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_available;
static uint32_t last_poll_ms;
static volatile uint8_t rx_faulted;

static uint16_t dma_position(void)
{
  uint32_t remaining = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
  return (uint16_t)((UART1_RX_DMA_CAPACITY - remaining) & (UART1_RX_DMA_CAPACITY - 1U));
}

static void rx_gap(void)
{
  g_uart1_rx_dropped += rx_available;
  rx_available = 0;
  rx_tail = rx_head;
  ++g_uart1_rx_gap_epoch;
}

/* Caller masks interrupts. The timer guard makes modulo NDTR tracking safe:
   never accept a snapshot after enough time for an unseen complete lap. */
static void poll_dma(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t head = dma_position();
  uint16_t delta =
      (uint16_t)((head + UART1_RX_DMA_CAPACITY - rx_head) & (UART1_RX_DMA_CAPACITY - 1U));
  g_uart1_rx_bytes += delta;
  rx_available += delta;
  rx_head = head;
  if ((uint32_t)(now - last_poll_ms) >= UART1_RX_POLL_LIMIT_MS) {
    ++g_uart1_rx_poll_gaps;
    rx_gap(); /* Unknown complete laps cannot be counted in rx_dropped. */
  } else if (rx_available > UART1_RX_DMA_CAPACITY) {
    rx_gap();
  }
  last_poll_ms = now;
}

/* A UART error ends HAL's receive transfer (CR3.DMAR is cleared) while the
   circular DMA stream stays enabled. HAL's abort paths only touch the stream
   when DMAR is set, so HAL_UART_Receive_DMA would return HAL_BUSY forever and
   the receiver never restarts. Force the stream idle before re-arming. */
static void rx_reset_stream(void)
{
  DMA_HandleTypeDef *hdma = huart1.hdmarx;
  if (hdma && HAL_DMA_GetState(hdma) != HAL_DMA_STATE_READY) {
    (void)HAL_DMA_Abort(hdma);
#ifndef UART_HOST_TEST
    if (HAL_DMA_GetState(hdma) != HAL_DMA_STATE_READY) {
      /* HAL's abort can never settle when the stream lost the completion IRQ
         that would finish it. Forcing READY lets the next HAL_DMA_Start
         disable and reprogram CR; only the software state was stale. */
      __HAL_DMA_CLEAR_FLAG(hdma, (__HAL_DMA_GET_TC_FLAG_INDEX(hdma) |
                                  __HAL_DMA_GET_HT_FLAG_INDEX(hdma) |
                                  __HAL_DMA_GET_TE_FLAG_INDEX(hdma) |
                                  __HAL_DMA_GET_DME_FLAG_INDEX(hdma) |
                                  __HAL_DMA_GET_FE_FLAG_INDEX(hdma)));
      hdma->ErrorCode = HAL_DMA_ERROR_NONE;
      hdma->State = HAL_DMA_STATE_READY;
    }
#endif
  }
  (void)HAL_UART_AbortReceive(&huart1);
  huart1.ErrorCode = HAL_UART_ERROR_NONE;
  if (huart1.RxState != HAL_UART_STATE_READY)
    huart1.RxState = HAL_UART_STATE_READY;
  /* A pending ORE/FE/NE/PE would retrigger the error IRQ before the task
     re-arms, so drop it together with the stream. */
  __HAL_UART_CLEAR_FLAG(&huart1,
                        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
}

HAL_StatusTypeDef UART1_StartReceive(void)
{
  if (!huart1.hdmarx)
    return HAL_ERROR;
  /* HAL and the circular stream can disagree in both directions: a UART error
     returns RxState to READY while the stream stays enabled, and a failed re-arm
     leaves the stream busy behind a ready UART. Either way HAL_UART_Receive_DMA
     returns HAL_BUSY forever. Re-arm only from a clean pair of states; a
     receiver that is genuinely running keeps returning HAL_BUSY. */
  if (rx_faulted || (huart1.RxState == HAL_UART_STATE_READY &&
                     HAL_DMA_GetState(huart1.hdmarx) != HAL_DMA_STATE_READY))
    rx_reset_stream();
  if (huart1.RxState != HAL_UART_STATE_READY)
    return HAL_BUSY;
  SCB_CleanInvalidateDCache_by_Addr((uint32_t *)rx_dma, sizeof rx_dma);
  __DSB();
  HAL_StatusTypeDef result = HAL_UART_Receive_DMA(&huart1, rx_dma, sizeof rx_dma);
  if (result == HAL_OK) {
    /* DMA runs continuously. No byte/half/full interrupts; error IRQ remains
       enabled. The bounded service poll handles even short incomplete frames. */
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT | DMA_IT_TC);
    rx_head = rx_tail = 0;
    rx_available = 0;
    last_poll_ms = HAL_GetTick();
    rx_faulted = 0;
  }
  return result;
}

static void copy_dma(uint8_t *dst, uint16_t offset, uint16_t count)
{
  if (!count)
    return;
  uint16_t aligned = (uint16_t)(offset & ~(UART_DMA_CACHE_LINE - 1U));
  uint32_t span = UART_DMA_CACHE_BYTES(offset - aligned + count);
  SCB_InvalidateDCache_by_Addr((uint32_t *)(rx_dma + aligned), (int32_t)span);
  __DSB();
  memcpy(dst, rx_dma + offset, count);
}

uint16_t UART1_Read(uint8_t *buffer, uint16_t capacity)
{
  return UART1_ReadStream(buffer, capacity, NULL);
}

uint16_t UART1_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch)
{
  if (!buffer)
    return 0;
  if (rx_faulted && huart1.hdmarx && HAL_DMA_GetState(huart1.hdmarx) != HAL_DMA_STATE_READY) {
    /* The error ended HAL's transfer but left the stream enabled, so waiting
       for an abort completion that HAL will not start would deadlock the
       receiver. Abort the stream directly; the next call can re-arm it. */
    uint32_t state = HAL_DMA_GetState(huart1.hdmarx);
    if (state == HAL_DMA_STATE_BUSY) {
      if (HAL_DMA_Abort(huart1.hdmarx) != HAL_OK)
        ++g_uart1_rx_errors;
    } else if (state != HAL_DMA_STATE_ABORT) {
      ++g_uart1_rx_errors;
    }
    if (epoch)
      *epoch = g_uart1_rx_gap_epoch;
    return 0;
  }
  /* HAL finishes its asynchronous RX abort before exposing READY. Restart in
     the task, never from the error ISR or with interrupts globally masked. */
  if (huart1.RxState == HAL_UART_STATE_READY) {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    rx_gap();
    __set_PRIMASK(key);
    if (UART1_StartReceive() != HAL_OK) {
      ++g_uart1_rx_errors;
      if (epoch)
        *epoch = g_uart1_rx_gap_epoch;
      return 0;
    }
  }
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (rx_faulted || huart1.RxState != HAL_UART_STATE_BUSY_RX) {
    if (epoch)
      *epoch = g_uart1_rx_gap_epoch;
    __set_PRIMASK(key);
    return 0;
  }
  poll_dma();
  uint32_t snapshot_epoch = g_uart1_rx_gap_epoch;
  uint16_t tail = rx_tail;
  uint16_t count = (uint16_t)rx_available;
  if (count > capacity)
    count = capacity;
  if (count > UART1_RX_READ_MAX)
    count = UART1_RX_READ_MAX;
  __set_PRIMASK(key);

  uint16_t first = count;
  if (first > UART1_RX_DMA_CAPACITY - tail)
    first = UART1_RX_DMA_CAPACITY - tail;
  copy_dma(buffer, tail, first);
  copy_dma(buffer + first, 0, (uint16_t)(count - first));

  key = __get_PRIMASK();
  __disable_irq();
  if (!rx_faulted && huart1.RxState == HAL_UART_STATE_BUSY_RX)
    poll_dma();
  if (rx_faulted || huart1.RxState != HAL_UART_STATE_BUSY_RX ||
      snapshot_epoch != g_uart1_rx_gap_epoch)
    count = 0;
  else {
    rx_available -= count;
    rx_tail = (uint16_t)((tail + count) & (UART1_RX_DMA_CAPACITY - 1U));
    if (count)
      g_uart1_last_rx_byte = buffer[count - 1U];
  }
  if (epoch)
    *epoch = g_uart1_rx_gap_epoch;
  __set_PRIMASK(key);
  return count;
}

uint32_t UART1_DiscardReceive(void)
{
  uint32_t key = __get_PRIMASK(), epoch;
  __disable_irq();
  if (!rx_faulted && huart1.RxState == HAL_UART_STATE_BUSY_RX)
    poll_dma();
  rx_gap();
  epoch = g_uart1_rx_gap_epoch;
  __set_PRIMASK(key);
  return epoch;
}

void UART1_RxCpltCallback(UART_HandleTypeDef *huart)
{
  (void)huart; /* DMA HT/TC interrupt sources are disabled. */
}

void UART1_RxErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
    return;
  g_uart1_last_error = huart->ErrorCode;
  if (huart->ErrorCode != HAL_UART_ERROR_NONE) {
    /* ORE/FE/NE/PE latch in ISR until ICR clears them; leaving a pending
       flag set would retrigger this IRQ far faster than the task can recover. */
    __HAL_UART_CLEAR_FLAG(huart,
                          UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    ++g_uart1_rx_errors;
    rx_gap();
    rx_faulted = 1;
  }
}
#else
static volatile uint8_t rx_buffer[UART1_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t rx_byte;
HAL_StatusTypeDef UART1_StartReceive(void)
{
  return HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

uint16_t UART1_Read(uint8_t *buffer, uint16_t capacity)
{
  return UART1_ReadStream(buffer, capacity, NULL);
}

static void rx_gap(void)
{
  g_uart1_rx_dropped +=
      (uint16_t)((rx_head + UART1_RX_BUFFER_SIZE - rx_tail) % UART1_RX_BUFFER_SIZE);
  rx_tail = rx_head;
  ++g_uart1_rx_gap_epoch;
}
uint32_t UART1_DiscardReceive(void)
{
  uint32_t key = __get_PRIMASK(), epoch;
  __disable_irq();
  rx_gap();
  epoch = g_uart1_rx_gap_epoch;
  __set_PRIMASK(key);
  return epoch;
}
uint16_t UART1_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch)
{
  uint16_t count = 0;
  uint32_t key;
  if (buffer == NULL)
    return 0;
  key = __get_PRIMASK();
  __disable_irq();
  if (huart1.RxState == HAL_UART_STATE_READY && UART1_StartReceive() != HAL_OK) {
    ++g_uart1_rx_errors;
    rx_gap();
  }
  /* At most the 255-byte ring is copied. Epoch and bytes form one snapshot;
     an ISR flush cannot race consumer tail updates or splice two RX epochs. */
  while ((count < capacity) && (rx_tail != rx_head)) {
    buffer[count++] = rx_buffer[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) % UART1_RX_BUFFER_SIZE);
  }
  if (epoch)
    *epoch = g_uart1_rx_gap_epoch;
  __set_PRIMASK(key);
  return count;
}

void UART1_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint16_t next;
  if (huart->Instance != USART1)
    return;
  /* Let ErrorCallback recover first: rearming here clears HAL's ErrorCode. */
  if (huart->ErrorCode != HAL_UART_ERROR_NONE)
    return;

  ++g_uart1_rx_bytes;
  g_uart1_last_rx_byte = rx_byte;
  next = (uint16_t)((rx_head + 1U) % UART1_RX_BUFFER_SIZE);
  if (next != rx_tail) {
    rx_buffer[rx_head] = rx_byte;
    rx_head = next;
  } else {
    rx_gap();
    ++g_uart1_rx_dropped; /* Entire discontinuous stream, including this byte. */
  }

  if (UART1_StartReceive() != HAL_OK) {
    ++g_uart1_rx_errors;
    rx_gap();
  }
}

void UART1_RxErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
    return;
  g_uart1_last_error = huart->ErrorCode;
  if (huart->ErrorCode & ~HAL_UART_ERROR_DMA) {
    ++g_uart1_rx_errors;
    rx_gap();
  }
  if (huart->RxState == HAL_UART_STATE_READY && UART1_StartReceive() != HAL_OK) {
    ++g_uart1_rx_errors;
    rx_gap();
  }
}
#endif
