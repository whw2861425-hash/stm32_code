#include "vofa.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

_Static_assert(sizeof(float) == 4, "JustFloat requires 32-bit float");
_Static_assert(VOFA_MAX_CHANNELS * 4U + 4U <= UART2_TX_CAPACITY,
               "JustFloat packet exceeds UART TX capacity");
volatile uint32_t g_vofa_invalid;
volatile HAL_StatusTypeDef g_vofa_last_status;

static HAL_StatusTypeDef invalid(void)
{
  ++g_vofa_invalid;
  g_vofa_last_status = HAL_ERROR;
  return HAL_ERROR;
}

HAL_StatusTypeDef Vofa_JustFloat(const float *data, uint8_t count)
{
  uint8_t packet[VOFA_MAX_CHANNELS * 4U + 4U];
  static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};
  if (!data || !count || count > VOFA_MAX_CHANNELS || __get_IPSR() != 0U)
    return invalid();
  for (uint8_t i = 0; i < count; ++i) {
    uint32_t bits;
    /* Infinity is the wire delimiter; non-finite measurements are rejected. */
    if (!isfinite(data[i]))
      return invalid();
    memcpy(&bits, &data[i], sizeof(bits));
    packet[4U * i] = (uint8_t)bits;
    packet[4U * i + 1U] = (uint8_t)(bits >> 8);
    packet[4U * i + 2U] = (uint8_t)(bits >> 16);
    packet[4U * i + 3U] = (uint8_t)(bits >> 24);
  }
  memcpy(&packet[4U * count], tail, sizeof(tail));
  g_vofa_last_status = UART2_SendAsync(packet, (uint16_t)(4U * count + 4U));
  return g_vofa_last_status;
}

HAL_StatusTypeDef Vofa_FireWater(const char *format, ...)
{
  char text[VOFA_TEXT_CAPACITY];
  va_list args;
  int length;
  if (!format || __get_IPSR() != 0U)
    return invalid();
  va_start(args, format);
  length = vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  /* Reject formatting errors and truncated strings; never treat -1 as a
     large unsigned length, and never read past the fixed buffer. */
  if (length <= 0 || (size_t)length >= sizeof(text))
    return invalid();
  g_vofa_last_status = UART2_SendAsync((const uint8_t *)text, (uint16_t)length);
  return g_vofa_last_status;
}
