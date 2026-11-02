/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
/* Legacy diagnostic API; default output capped at +/-300 permille.
   See motor_driver.h for closed-loop and result-returning interfaces. */
void Motor_SetPermille(uint8_t motor, int16_t permille);
void Motor_StopAll(void);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MOTOR_AIN1_Pin GPIO_PIN_0
#define MOTOR_AIN1_GPIO_Port GPIOC
#define MOTOR_AIN2_Pin GPIO_PIN_1
#define MOTOR_AIN2_GPIO_Port GPIOC
#define MOTOR_BIN1_Pin GPIO_PIN_2
#define MOTOR_BIN1_GPIO_Port GPIOC
#define MOTOR_BIN2_Pin GPIO_PIN_3
#define MOTOR_BIN2_GPIO_Port GPIOC
#define D24A_VOLTAGE_ADC_Pin GPIO_PIN_4
#define D24A_VOLTAGE_ADC_GPIO_Port GPIOA
#define SERVO1_PWM_Pin GPIO_PIN_14
#define SERVO1_PWM_GPIO_Port GPIOB
#define SERVO2_PWM_Pin GPIO_PIN_15
#define SERVO2_PWM_GPIO_Port GPIOB
#define MOTOR_CIN1_Pin GPIO_PIN_8
#define MOTOR_CIN1_GPIO_Port GPIOD
#define MOTOR_CIN2_Pin GPIO_PIN_9
#define MOTOR_CIN2_GPIO_Port GPIOD
#define MOTOR_DIN1_Pin GPIO_PIN_10
#define MOTOR_DIN1_GPIO_Port GPIOD
#define MOTOR_DIN2_Pin GPIO_PIN_11
#define MOTOR_DIN2_GPIO_Port GPIOD
#define UART1_TX_Pin GPIO_PIN_9
#define UART1_TX_GPIO_Port GPIOA
#define UART1_RX_Pin GPIO_PIN_10
#define UART1_RX_GPIO_Port GPIOA
#define IMU_TX_Pin GPIO_PIN_10
#define IMU_TX_GPIO_Port GPIOC
#define IMU_RX_Pin GPIO_PIN_11
#define IMU_RX_GPIO_Port GPIOC
#define DEBUG_TX_Pin GPIO_PIN_5
#define DEBUG_TX_GPIO_Port GPIOD
#define DEBUG_RX_Pin GPIO_PIN_6
#define DEBUG_RX_GPIO_Port GPIOD
#define SERVO3_PWM_Pin GPIO_PIN_8
#define SERVO3_PWM_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
/* SCH_Schematic1_2026-11-01: DIP switch net order is not GPIO bit order.
   Each input is fed through 10k and SW1 from MCU 3.3V: ON=high, OFF=low
   after the internal pull-downs are enabled by MX_GPIO_Init(). */
#ifndef DIP_SW1_Pin
#define DIP_SW1_Pin GPIO_PIN_13
#define DIP_SW1_GPIO_Port GPIOE
#define DIP_SW2_Pin GPIO_PIN_12
#define DIP_SW2_GPIO_Port GPIOE
#define DIP_SW3_Pin GPIO_PIN_14
#define DIP_SW3_GPIO_Port GPIOE
#define DIP_SW4_Pin GPIO_PIN_15
#define DIP_SW4_GPIO_Port GPIOE
#endif
/* PE8 -> R1 -> Q2 gate. Low keeps the electromagnet switched off. */
#ifndef MAGNET_CTRL_Pin
#define MAGNET_CTRL_Pin GPIO_PIN_8
#define MAGNET_CTRL_GPIO_Port GPIOE
#endif

/* MS901M PINMAP BEGIN */
#include "imu_uart_config.h"
#undef IMU_TX_Pin
#undef IMU_RX_Pin
#undef IMU_TX_GPIO_Port
#undef IMU_RX_GPIO_Port
#define IMU_TX_Pin IMU_UART_TX_PIN
#define IMU_RX_Pin IMU_UART_RX_PIN
#define IMU_TX_GPIO_Port IMU_UART_GPIO_PORT
#define IMU_RX_GPIO_Port IMU_UART_GPIO_PORT
/* MS901M PINMAP END */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
