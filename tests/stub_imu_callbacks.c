/* Only the legacy two-port transport suites use these no-op delegates.
   The dedicated IMU suite links and exercises the actual imu_uart.c driver. */
#include "imu_uart.h"
void IMUUART_RxCpltCallback(UART_HandleTypeDef *h) { (void)h; }
void IMUUART_ErrorCallback(UART_HandleTypeDef *h) { (void)h; }
