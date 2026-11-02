#ifndef RTOS_MOCK_HAL_H
#define RTOS_MOCK_HAL_H
#include "mock_hal.h"
#include "ms901m.h"
extern volatile MS901MSample g_imu_sample;
void IMU_Init(void);
void IMU_Process(void);
typedef struct { uint32_t CTRL, CYCCNT; } MockDWT;
typedef struct { uint32_t DEMCR; } MockCoreDebug;
extern MockDWT mock_dwt;
extern MockCoreDebug mock_core_debug;
extern uint32_t SystemCoreClock;
#define DWT (&mock_dwt)
#define CoreDebug (&mock_core_debug)
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
uint16_t UART2_ReadStream(uint8_t *buffer, uint16_t capacity, uint32_t *epoch);
uint32_t UART2_DiscardReceive(void);
static inline uint32_t HAL_GetTick(void) { return mock_time_ms; }
void Servo_Process(void);
void VoltageMonitor_RequestSample(void);
#endif
