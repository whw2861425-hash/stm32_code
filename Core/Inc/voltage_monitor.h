#ifndef VOLTAGE_MONITOR_H
#define VOLTAGE_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_config.h"

#include "app_config.h"

extern volatile uint16_t g_d24a_adc_raw;
extern volatile uint32_t g_d24a_adc_mv;
extern volatile uint32_t g_d24a_voltage_mv;
extern volatile uint32_t g_d24a_voltage_filtered_mv;
extern volatile uint32_t g_d24a_voltage_samples;
extern volatile uint32_t g_d24a_voltage_errors;
extern volatile uint32_t g_d24a_voltage_last_sample_ms;
extern volatile uint8_t g_d24a_voltage_valid;

void VoltageMonitor_Init(void);
void VoltageMonitor_RequestSample(void);

#ifdef __cplusplus
}
#endif
#endif
