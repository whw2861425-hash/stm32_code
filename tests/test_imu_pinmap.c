#include <assert.h>
#include <stdio.h>
static unsigned enabled_port;
#define GPIOB 1U
#define GPIOC 2U
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define __HAL_RCC_GPIOB_CLK_ENABLE() (enabled_port=1U)
#define __HAL_RCC_GPIOC_CLK_ENABLE() (enabled_port=2U)
#include "imu_uart_config.h"

int main(void)
{
  /* EXPECTED_PORT is supplied independently for each build. */
  assert(IMU_UART_GPIO_PORT==EXPECTED_PORT);
  assert(IMU_UART_TX_PIN==(1U<<10));
  assert(IMU_UART_RX_PIN==(1U<<11));
  IMU_UART_GPIO_CLK_ENABLE();
  assert(enabled_port==EXPECTED_PORT);
  puts("PINMAP PASS GPIO clock and pins select the expected single port");
  return 0;
}
