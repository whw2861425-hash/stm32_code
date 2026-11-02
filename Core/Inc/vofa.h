#ifndef VOFA_H
#define VOFA_H
#include "debug_uart.h"
#ifdef __cplusplus
extern "C" {
#endif

#define VOFA_MAX_CHANNELS 41U
#define VOFA_TEXT_CAPACITY UART2_TX_CAPACITY

/* Main-loop only. HAL_OK means accepted, not yet delivered to the PC.
   Caller buffers may be changed after return; sending while busy drops the
   new frame (HAL_BUSY). Never mix FireWater text with a JustFloat stream. */
HAL_StatusTypeDef Vofa_JustFloat(const float *data, uint8_t count);
HAL_StatusTypeDef Vofa_FireWater(const char *format, ...);
extern volatile uint32_t g_vofa_invalid;
extern volatile HAL_StatusTypeDef g_vofa_last_status;

#ifdef __cplusplus
}
#endif
#endif
