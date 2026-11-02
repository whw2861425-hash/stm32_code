#ifndef IMU_UART_H
#define IMU_UART_H
#ifdef UART_HOST_TEST
#include "mock_uart_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif
#include "ms901m.h"
#include "imu_uart_config.h"
/* ATK-MS901M TX -> PC11, RX -> PC10, 115200 8N1, common GND.
   Read-only asynchronous range queries; no auto calibration or Flash writes. */
extern volatile MS901MSample g_imu_sample;
extern MS901MParser g_ms901m_parser;
extern volatile uint32_t g_imu_rx_bytes, g_imu_rx_dropped, g_imu_rx_errors;
extern volatile uint32_t g_imu_baudrate, g_imu_detected_baud;
extern volatile uint32_t g_imu_sample_age_ms;
extern volatile uint8_t g_imu_online;
extern volatile uint32_t g_imu_queries, g_imu_tx_errors;
HAL_StatusTypeDef IMUUART_StartReceive(void);
void IMUUART_RxCpltCallback(UART_HandleTypeDef *uart);
void IMUUART_ErrorCallback(UART_HandleTypeDef *uart);
void IMU_Init(void);
void IMU_Process(void);
#endif
