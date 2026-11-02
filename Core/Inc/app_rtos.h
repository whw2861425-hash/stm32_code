#ifndef APP_RTOS_H
#define APP_RTOS_H
#include <stdint.h>
#include "app_config.h"

typedef struct {
  uint32_t sample_seq, completed_seq, overruns;
  uint32_t control_cycles, control_max_cycles, latency_max_cycles;
  uint32_t control_stack_words, communication_stack_words, service_stack_words;
  uint32_t core_clock_hz;
  uint32_t stack_sample_ms, stack_samples;
  uint32_t service_cycles, service_max_cycles, service_runs;
  uint32_t background_cycles, background_max_cycles, background_runs;
} AppRTOSStats;
extern volatile AppRTOSStats g_rtos_stats;
void AppRTOS_Start(void);
void AppRTOS_Init(void); /* Called once by CubeMX MX_FREERTOS_Init before start. */
void AppRTOS_TimerISR(const uint16_t counts[4]);
void AppRTOS_Fatal(void);
#endif
