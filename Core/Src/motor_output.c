#include "motor_output.h"
#include "app_config.h"
#ifdef MOTOR_HOST_TEST
#include "mock_hal.h"
#else
#include "main.h"
#include "tim.h"
#endif

static const uint16_t in1[4] = {MOTOR_AIN1_Pin, MOTOR_BIN1_Pin, MOTOR_CIN1_Pin, MOTOR_DIN1_Pin};
static const uint16_t in2[4] = {MOTOR_AIN2_Pin, MOTOR_BIN2_Pin, MOTOR_CIN2_Pin, MOTOR_DIN2_Pin};
/* Wheel order: A rear-left, B rear-right, C front-right, D front-left.
   2026-10-18 ground observation: the previous logical +command moved the
   vehicle backward. Reverse all four physical outputs together with the
   encoder calibration: A/B electrical positive, C/D negative = forward.
   Electrical positive = IN1 high, IN2 low. */
static const int8_t output_sign[4] = {MOTOR_OUTPUT_SIGN_A, MOTOR_OUTPUT_SIGN_B, MOTOR_OUTPUT_SIGN_C,
                                      MOTOR_OUTPUT_SIGN_D};
static int8_t direction[4];
static uint8_t forced[4];

static volatile uint32_t *ccmr(uint8_t i)
{
  return i < 2U ? &htim5.Instance->CCMR1 : &htim5.Instance->CCMR2;
}
static volatile uint32_t *ccr(uint8_t i)
{
  switch (i) {
  case 0:
    return &htim5.Instance->CCR1;
  case 1:
    return &htim5.Instance->CCR2;
  case 2:
    return &htim5.Instance->CCR3;
  default:
    return &htim5.Instance->CCR4;
  }
}
static void mode(uint8_t i, uint32_t value)
{
  uint32_t shift = (i & 1U) * 8U;
  /* Includes OCxM extension bit; preserve other channel and preload bits. */
  uint32_t mask = TIM_CCMR1_OC1M << shift;
  *ccmr(i) = (*ccmr(i) & ~mask) | (value << shift);
}
void MotorOutput_Apply(uint8_t i, int16_t duty)
{
  GPIO_TypeDef *port;
  int8_t dir;
  uint32_t compare, preload;
  if (i >= 4U)
    return;
  duty = (int16_t)(duty * output_sign[i]);
  port = i < 2U ? GPIOC : GPIOD;
  if (!duty) {
    /* Changing OC mode has immediate effect on TIM5 (no OC-mode preload).
       CCR=0 alone is insufficient: HAL enabled compare preload. */
    mode(i, TIM_OCMODE_FORCED_INACTIVE);
    *ccr(i) = 0;
    forced[i] = 1;
    HAL_GPIO_WritePin(port, in1[i] | in2[i], GPIO_PIN_RESET);
    return;
  }
  dir = duty > 0 ? 1 : -1;
  compare = (htim5.Instance->ARR + 1U) * (uint32_t)(duty > 0 ? duty : -duty) / MOTOR_PWM_FULL_SCALE;
  if (forced[i] || dir != direction[i]) {
    /* Controller guarantees a full control-period blank before reversing. */
    mode(i, TIM_OCMODE_FORCED_INACTIVE);
    HAL_GPIO_WritePin(port, in1[i] | in2[i], GPIO_PIN_RESET);
    HAL_GPIO_WritePin(port, dir > 0 ? in1[i] : in2[i], GPIO_PIN_SET);
    /* Load ACTIVE compare while forced low, so restoring PWM cannot expose
       an old buffered duty. No UG event: other channels keep their phase. */
    preload = TIM_CCMR1_OC1PE << ((i & 1U) * 8U);
    *ccmr(i) &= ~preload;
    *ccr(i) = compare;
    *ccmr(i) |= preload;
    direction[i] = dir;
    forced[i] = 0;
    mode(i, TIM_OCMODE_PWM1);
  } else
    *ccr(i) = compare;
}
void MotorOutput_StopAll(void)
{
  if (!htim5.Instance)
    return;
  for (uint8_t i = 0; i < 4U; ++i)
    MotorOutput_Apply(i, 0);
}
void MotorOutput_Init(void)
{
  for (uint8_t i = 0; i < 4U; ++i) {
    direction[i] = 0;
    MotorOutput_Apply(i, 0);
    if (HAL_TIM_PWM_Start(&htim5, (uint32_t)i * 4U) != HAL_OK)
      Error_Handler();
  }
}
