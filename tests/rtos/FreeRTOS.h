#ifndef RTOS_MOCK_FREERTOS_H
#define RTOS_MOCK_FREERTOS_H
#include <stdint.h>
#include <stddef.h>
#include "FreeRTOSConfig.h"
typedef uint32_t StackType_t, TickType_t;
typedef int BaseType_t;
typedef uint32_t UBaseType_t;
typedef struct { unsigned id; } StaticTask_t;
typedef StaticTask_t *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);
#define pdFALSE 0
#define pdTRUE 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(n) (n)
extern unsigned mock_yields;
#define portYIELD_FROM_ISR(wake) do { if (wake) ++mock_yields; } while (0)
#endif
