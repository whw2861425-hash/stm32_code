#ifndef MOCK_UART_HAL_H
#define MOCK_UART_HAL_H
#include <stdint.h>
#include <stddef.h>
#include "uart_config.h"
typedef enum { HAL_OK=0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
#if UART1_RX_DMA_ENABLE
typedef struct { uint32_t remaining, state, interrupts; } DMA_HandleTypeDef;
#define HAL_DMA_STATE_READY 1U
#define HAL_DMA_STATE_BUSY 2U
#define HAL_DMA_STATE_ABORT 3U
#define DMA_IT_HT 1U
#define DMA_IT_TC 2U
#define __HAL_DMA_GET_COUNTER(d) ((d)->remaining)
#define __HAL_DMA_DISABLE_IT(d, m) ((d)->interrupts &= ~(m))
static inline uint32_t HAL_DMA_GetState(DMA_HandleTypeDef *d) { return d->state; }
#define UART_CLEAR_PEF 1U
#define UART_CLEAR_FEF 2U
#define UART_CLEAR_NEF 4U
#define UART_CLEAR_OREF 8U
#define __HAL_UART_CLEAR_FLAG(h, f) ((void)(h), (void)(f))
#endif
typedef struct {
  void *Instance; uint32_t ErrorCode, RxState, gState;
#if UART1_RX_DMA_ENABLE
  DMA_HandleTypeDef *hdmarx;
#endif
} UART_HandleTypeDef;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern uint32_t uart_mock_time, uart_mock_mask, uart_mock_ipsr;
extern volatile uint32_t g_d24a_voltage_filtered_mv, g_d24a_voltage_last_sample_ms;
extern volatile uint8_t g_d24a_voltage_valid;
#define USART1 ((void *)(uintptr_t)1U)
#define USART2 ((void *)(uintptr_t)2U)
#define USART3 ((void *)(uintptr_t)3U)
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_ORE 8U
#define HAL_UART_ERROR_DMA 16U
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY_TX 0x21U
#define HAL_UART_STATE_BUSY_RX 0x22U
#define HAL_MAX_DELAY UINT32_MAX
static inline uint32_t HAL_GetTick(void) { return uart_mock_time; }
static inline uint32_t __get_PRIMASK(void) { return uart_mock_mask; }
static inline uint32_t __get_IPSR(void) { return uart_mock_ipsr; }
static inline void __disable_irq(void) { uart_mock_mask=1; }
static inline void __set_PRIMASK(uint32_t v) { uart_mock_mask=v; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, const uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
void SCB_CleanDCache_by_Addr(uint32_t *, int32_t);
static inline void __DSB(void) {}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *);
void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#if UART1_RX_DMA_ENABLE
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *);
void SCB_CleanInvalidateDCache_by_Addr(uint32_t *, int32_t);
void SCB_InvalidateDCache_by_Addr(uint32_t *, int32_t);
#endif
#endif
