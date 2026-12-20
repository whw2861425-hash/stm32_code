#include <assert.h>
#include <stdio.h>
#include "gpio.h"

GPIO_TypeDef gpio_a, gpio_b, gpio_c, gpio_d, gpio_e, gpio_h;
static int c_clock, keys_configured;
static int b_clock, e_clock, magnet_low_written, b_inputs_configured, e_inputs_configured;
static int motor_c_configured, motor_d_configured, magnet_configured;

void test_enable_clock(GPIO_TypeDef *port)
{
  if (port == GPIOC) c_clock = 1;
  if (port == GPIOB) b_clock = 1;
  if (port == GPIOE) e_clock = 1;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(state == GPIO_PIN_RESET); /* Initialization must not energize a load. */
  port->ODR &= ~(uint32_t)pin;
  if (port == GPIOE) {
    assert(e_clock && pin == (1U << 14) && !magnet_configured);
    magnet_low_written = 1;
  }
}
void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config)
{
  if ((port == GPIOE && config->Pin == (1U << 3)) ||
      (port == GPIOC && config->Pin == (1U << 5))) {
    assert(c_clock && e_clock && config->Mode == GPIO_MODE_INPUT && config->Pull == GPIO_PULLUP);
    keys_configured |= port == GPIOE ? 1 : 2;
    return;
  }
  if (port == GPIOE) {
    assert(e_clock);
    if (config->Pin == (1U << 14)) {
      assert(magnet_low_written && (port->ODR & (1U << 14)) == 0U);
      assert(config->Mode == GPIO_MODE_OUTPUT_PP && config->Pull == GPIO_PULLDOWN);
      assert(config->Speed == GPIO_SPEED_FREQ_LOW);
      ++magnet_configured;
    } else {
      assert(config->Pin == ((1U << 8) | (1U << 10) | (1U << 12)));
      assert(config->Mode == GPIO_MODE_INPUT && config->Pull == GPIO_NOPULL);
      ++e_inputs_configured;
    }
  } else if (port == GPIOC) {
    assert(config->Pin == 0x000FU && config->Mode == GPIO_MODE_OUTPUT_PP);
    ++motor_c_configured;
  } else if (port == GPIOD) {
    assert(config->Pin == 0x0F00U && config->Mode == GPIO_MODE_OUTPUT_PP);
    ++motor_d_configured;
  } else {
    assert(port == GPIOB && b_clock && config->Pull == GPIO_NOPULL);
    if (config->Pin == (1U << 2)) {
      assert(config->Mode == GPIO_MODE_INPUT);
      ++b_inputs_configured;
    } else {
      assert(config->Pin == 1U && config->Mode == GPIO_MODE_ANALOG);
    }
  }
}
void HAL_SYSCFG_AnalogSwitchConfig(uint32_t which, uint32_t state)
{ (void)which; (void)state; }

int main(void)
{
  gpio_e.ODR = 0xFFFFU; /* Prove low is loaded before the output mode. */
  MX_GPIO_Init();
  assert(b_inputs_configured == 1 && e_inputs_configured == 1 && magnet_configured == 1);
  assert(motor_c_configured == 1 && motor_d_configured == 1);
  puts("PASS 1: DIP inputs use external pull-ups and PE14 starts low");
  /* 2026-12-10 schematic: in1=PB2, in2=PE8, in3=PE10, in4=PE12. */
  for (unsigned value = 0; value < 16; ++value) {
    gpio_b.IDR = (value & 1U) ? 0U : (1U << 2);
    gpio_e.IDR = ((value & 2U) ? 0U : (1U << 8))
               | ((value & 4U) ? 0U : (1U << 10))
               | ((value & 8U) ? 0U : (1U << 12));
    assert(GPIO_ReadDipSwitches() == value);
    gpio_b.IDR ^= (1U << 8) | (1U << 10) | (1U << 12);
    gpio_e.IDR ^= (1U << 2) | (1U << 13) | (1U << 14) | (1U << 15);
    assert(GPIO_ReadDipSwitches() == value);
  }
  puts("PASS 2: all 16 DIP states and unrelated input rejection");
  assert((gpio_e.ODR & (1U << 14)) == 0U);
  assert(magnet_configured == 1 && b_inputs_configured == 1 && e_inputs_configured == 1);
  puts("PASS 3: switch reads have no output or reinitialization side effects");
  assert(keys_configured == 3);
  for (unsigned v = 0; v < 4; ++v) {
    gpio_e.IDR = (v & 1U) ? 0U : (1U << 3);
    gpio_c.IDR = (v & 2U) ? 0U : (1U << 5);
    assert(GPIO_ReadStartKeys() == v);
    gpio_e.IDR ^= 0xFFF7U;
    gpio_c.IDR ^= 0xFFDFU;
    assert(GPIO_ReadStartKeys() == v);
  }
  puts("PASS 4: PE3/PC5 pull-ups, active-low K1/K2 and simultaneous press");
  return 0;
}
