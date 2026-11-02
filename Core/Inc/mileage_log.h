#ifndef MILEAGE_LOG_H
#define MILEAGE_LOG_H
#include <stdint.h>
extern volatile uint32_t g_mileage_log_frames, g_mileage_log_dropped;
void MileageLog_Init(void);
void MileageLog_Process(void); /* Communication task; 20Hz CSV on debug UART. */
#endif
