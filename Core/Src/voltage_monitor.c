#include "voltage_monitor.h"
#include "adc.h"

static volatile uint8_t sample_pending = 0;

volatile uint16_t g_d24a_adc_raw = 0;
volatile uint32_t g_d24a_adc_mv = 0;
volatile uint32_t g_d24a_voltage_mv = 0;
volatile uint32_t g_d24a_voltage_filtered_mv = 0;
volatile uint32_t g_d24a_voltage_samples = 0;
volatile uint32_t g_d24a_voltage_errors = 0;
volatile uint32_t g_d24a_voltage_last_sample_ms = 0;
volatile uint8_t g_d24a_voltage_valid = 0;

void VoltageMonitor_Init(void)
{
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
    Error_Handler();
}

void VoltageMonitor_RequestSample(void)
{
  /* Called every 10 ms; conversion/reading complete in the ADC interrupt. */
  if (sample_pending != 0U)
    return;
  sample_pending = 1;
  if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
    sample_pending = 0;
    ++g_d24a_voltage_errors;
    g_d24a_voltage_valid = 0;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint32_t raw;
  uint32_t supply_mv;
  if (hadc->Instance != ADC1)
    return;

  raw = HAL_ADC_GetValue(hadc);
  supply_mv = (uint32_t)(((uint64_t)raw * D24A_ADC_REFERENCE_MV * D24A_VOLTAGE_DIVIDER +
                          D24A_ADC_FULL_SCALE / 2U) /
                         D24A_ADC_FULL_SCALE);
  g_d24a_adc_raw = (uint16_t)raw;
  g_d24a_adc_mv = (raw * D24A_ADC_REFERENCE_MV + D24A_ADC_FULL_SCALE / 2U) / D24A_ADC_FULL_SCALE;
  g_d24a_voltage_mv = supply_mv;
  if (g_d24a_voltage_valid == 0U)
    g_d24a_voltage_filtered_mv = supply_mv;
  else
    g_d24a_voltage_filtered_mv = (g_d24a_voltage_filtered_mv * (D24A_FILTER_DIVISOR - 1U) +
                                  supply_mv + D24A_FILTER_DIVISOR / 2U) /
                                 D24A_FILTER_DIVISOR;
  ++g_d24a_voltage_samples;
  g_d24a_voltage_last_sample_ms = HAL_GetTick();
  g_d24a_voltage_valid = 1;
  sample_pending = 0;
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
    return;
  ++g_d24a_voltage_errors;
  g_d24a_voltage_valid = 0;
  (void)HAL_ADC_Stop_IT(hadc);
  sample_pending = 0; /* Retry at the next main-loop sampling tick. */
}
