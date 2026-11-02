#include <assert.h>
#include <stdio.h>
#include "gpio.h"

GPIO_TypeDef gpio_a, gpio_b, gpio_c, gpio_d, gpio_e, gpio_h;
static int e_clock, magnet_low_written, inputs_configured;
static int motor_c_configured, motor_d_configured, magnet_configured;

void test_enable_clock(GPIO_TypeDef *port)
{
  if (port == GPIOE) e_clock = 1;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(state == GPIO_PIN_RESET); /* Initialization must not energize a load. */
  port->ODR &= ~(uint32_t)pin;
  if (port == GPIOE) {
    assert(e_clock && pin == (1U << 8) && !magnet_configured);
    magnet_low_written = 1;
  }
}
void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config)
{
  if (port == GPIOE) {
    assert(e_clock && config->Pull == GPIO_PULLDOWN);
    if (config->Pin == (1U << 8)) {
      assert(magnet_low_written && (port->ODR & (1U << 8)) == 0U);
      assert(config->Mode == GPIO_MODE_OUTPUT_PP && config->Speed == GPIO_SPEED_FREQ_LOW);
      ++magnet_configured;
    } else {
      assert(config->Pin == 0xF000U && config->Mode == GPIO_MODE_INPUT);
      ++inputs_configured;
    }
  } else if (port == GPIOC) {
    assert(config->Pin == 0x000FU && config->Mode == GPIO_MODE_OUTPUT_PP);
    ++motor_c_configured;
  } else if (port == GPIOD) {
    assert(config->Pin == 0x0F00U && config->Mode == GPIO_MODE_OUTPUT_PP);
    ++motor_d_configured;
  } else {
    assert(port == GPIOB && config->Pin == 1U && config->Mode == GPIO_MODE_ANALOG);
  }
}
void HAL_SYSCFG_AnalogSwitchConfig(uint32_t which, uint32_t state)
{ (void)which; (void)state; }

int main(void)
{
  gpio_e.ODR = 0xFFFFU; /* Prove low is loaded before the output mode. */
  MX_GPIO_Init();
  assert(inputs_configured == 1 && magnet_configured == 1);
  assert(motor_c_configured == 1 && motor_d_configured == 1);
  puts("PASS 1: DIP input pull-downs and safe PE8 initialization");
  /* PDF in1=PE13, in2=PE12, in3=PE14, in4=PE15, not linear GPIO order. */
  for (unsigned value = 0; value < 16; ++value) {
    gpio_e.IDR = ((value & 1U) ? (1U << 13) : 0U)
               | ((value & 2U) ? (1U << 12) : 0U)
               | ((value & 4U) ? (1U << 14) : 0U)
               | ((value & 8U) ? (1U << 15) : 0U);
    assert(GPIO_ReadDipSwitches() == value);
    gpio_e.IDR |= 0x0FFFU; /* Other GPIOs must not become switch bits. */
    assert(GPIO_ReadDipSwitches() == value);
  }
  puts("PASS 2: all 16 DIP states and unrelated input rejection");
  assert((gpio_e.ODR & (1U << 8)) == 0U);
  assert(magnet_configured == 1 && inputs_configured == 1);
  puts("PASS 3: switch reads have no output or reinitialization side effects");
  return 0;
}
