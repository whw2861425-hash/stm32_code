#include "motor_encoder.h"
#ifdef MOTOR_HOST_TEST
#include "mock_hal.h"
#else
#include "tim.h"
#endif
static TIM_HandleTypeDef *const timers[MOTOR_COUNT] = {&htim3, &htim1, &htim8, &htim4};
void MotorEncoder_Init(void)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (HAL_TIM_Encoder_Start(timers[i], TIM_CHANNEL_ALL) != HAL_OK)
      Error_Handler();
}
void MotorEncoder_Read(uint16_t counts[MOTOR_COUNT])
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    counts[i] = (uint16_t)__HAL_TIM_GET_COUNTER(timers[i]);
}
