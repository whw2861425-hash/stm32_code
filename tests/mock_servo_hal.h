#ifndef MOCK_SERVO_HAL_H
#define MOCK_SERVO_HAL_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { uint32_t CCR1, CCR2; } TIM_TypeDef;
typedef struct { uint32_t Prescaler, Period; } TIM_Base_InitTypeDef;
typedef struct { TIM_TypeDef *Instance; TIM_Base_InitTypeDef Init; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim12, htim16;
#define TIM_CHANNEL_1 0x00U
#define TIM_CHANNEL_2 0x04U
#define __HAL_TIM_SET_COMPARE(t,ch,value) \
  ((ch) == TIM_CHANNEL_1 ? ((t)->Instance->CCR1 = (value)) : \
                           ((t)->Instance->CCR2 = (value)))
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
void Error_Handler(void);
#endif
