#ifndef MOCK_HAL_H
#define MOCK_HAL_H
#include <stdint.h>
typedef struct { uint32_t CCMR1, CCMR2, CCR1, CCR2, CCR3, CCR4, ARR, CNT; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t ODR; } GPIO_TypeDef;
typedef enum { HAL_OK = 0 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
extern TIM_HandleTypeDef htim1, htim3, htim4, htim5, htim6, htim8;
extern GPIO_TypeDef mock_gpio_c, mock_gpio_d;
extern uint32_t mock_primask, mock_time_ms;
#define GPIOC (&mock_gpio_c)
#define GPIOD (&mock_gpio_d)
#define TIM6 (htim6.Instance)
#define MOTOR_AIN1_Pin (1U << 0)
#define MOTOR_AIN2_Pin (1U << 1)
#define MOTOR_BIN1_Pin (1U << 2)
#define MOTOR_BIN2_Pin (1U << 3)
#define MOTOR_CIN1_Pin (1U << 8)
#define MOTOR_CIN2_Pin (1U << 9)
#define MOTOR_DIN1_Pin (1U << 10)
#define MOTOR_DIN2_Pin (1U << 11)
/* Exact H743 CMSIS constants; fake registers, actual motor_output.c code. */
#define TIM_CCMR1_OC1M 0x00010070U
#define TIM_CCMR1_OC1PE 0x00000008U
#define TIM_OCMODE_FORCED_INACTIVE 0x40U
#define TIM_OCMODE_PWM1 0x60U
#define TIM_CHANNEL_ALL 0x3CU
#define TIM_FLAG_UPDATE 1U
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->CNT)
#define __HAL_TIM_CLEAR_FLAG(t,f) ((void)(t), (void)(f))
static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask = 1; }
static inline void __set_PRIMASK(uint32_t x) { mock_primask = x; }
static inline void __DMB(void) { }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value);
void Error_Handler(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *t);
#endif
