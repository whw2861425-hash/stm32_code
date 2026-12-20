#ifndef SCHEMATIC_GPIO_TEST_HAL_H
#define SCHEMATIC_GPIO_TEST_HAL_H
#include <stdint.h>
typedef struct { uint32_t IDR, ODR; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef gpio_a, gpio_b, gpio_c, gpio_d, gpio_e, gpio_h;
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define GPIOC (&gpio_c)
#define GPIOD (&gpio_d)
#define GPIOE (&gpio_e)
#define GPIOH (&gpio_h)
#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_1 (1U << 1)
#define GPIO_PIN_2 (1U << 2)
#define GPIO_PIN_3 (1U << 3)
#define GPIO_PIN_4 (1U << 4)
#define GPIO_PIN_5 (1U << 5)
#define GPIO_PIN_6 (1U << 6)
#define GPIO_PIN_7 (1U << 7)
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
#define GPIO_MODE_INPUT 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_ANALOG 3U
#define GPIO_NOPULL 0U
#define GPIO_PULLUP 1U
#define GPIO_PULLDOWN 2U
#define GPIO_SPEED_FREQ_LOW 0U
#define SYSCFG_SWITCH_PC2 2U
#define SYSCFG_SWITCH_PC3 3U
#define SYSCFG_SWITCH_PC2_CLOSE 0U
#define SYSCFG_SWITCH_PC3_CLOSE 0U
void test_enable_clock(GPIO_TypeDef *port);
#define __HAL_RCC_GPIOA_CLK_ENABLE() test_enable_clock(GPIOA)
#define __HAL_RCC_GPIOB_CLK_ENABLE() test_enable_clock(GPIOB)
#define __HAL_RCC_GPIOC_CLK_ENABLE() test_enable_clock(GPIOC)
#define __HAL_RCC_GPIOD_CLK_ENABLE() test_enable_clock(GPIOD)
#define __HAL_RCC_GPIOE_CLK_ENABLE() test_enable_clock(GPIOE)
#define __HAL_RCC_GPIOH_CLK_ENABLE() test_enable_clock(GPIOH)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config);
void HAL_SYSCFG_AnalogSwitchConfig(uint32_t which, uint32_t state);
#endif
