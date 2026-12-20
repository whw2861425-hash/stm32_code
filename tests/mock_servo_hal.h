#ifndef MOCK_SERVO_HAL_H
#define MOCK_SERVO_HAL_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { uint32_t CCR1, CCR2, CCR3, CCR4; } TIM_TypeDef;
typedef struct { uint32_t Prescaler, Period; } TIM_Base_InitTypeDef;
typedef struct { TIM_TypeDef *Instance; TIM_Base_InitTypeDef Init; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim12, htim2;
#define TIM_CHANNEL_1 0x00U
#define TIM_CHANNEL_2 0x04U
#define TIM_CHANNEL_3 0x08U
#define TIM_CHANNEL_4 0x0cU
#define __HAL_TIM_SET_COMPARE(t,ch,value) \
  ((ch) == TIM_CHANNEL_1 ? ((t)->Instance->CCR1 = (value)) : \
   (ch) == TIM_CHANNEL_2 ? ((t)->Instance->CCR2 = (value)) : \
   (ch) == TIM_CHANNEL_3 ? ((t)->Instance->CCR3 = (value)) : \
                           ((t)->Instance->CCR4 = (value)))
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
void Error_Handler(void);
#endif
