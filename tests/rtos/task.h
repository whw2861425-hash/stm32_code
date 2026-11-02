#ifndef RTOS_MOCK_TASK_H
#define RTOS_MOCK_TASK_H
#include "FreeRTOS.h"
TaskHandle_t xTaskCreateStatic(TaskFunction_t function, const char *name,
                              uint32_t size, void *argument, UBaseType_t priority,
                              StackType_t *stack, StaticTask_t *tcb);
void vTaskStartScheduler(void);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *wake);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t timeout);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *last, TickType_t increment);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task);
#endif
