#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H
#include "motor_control.h"
/* Channel 0=A rear-left, 1=B rear-right, 2=C front-right, 3=D front-left.
   Positive RPM/duty = physical forward: A/B electrical positive, C/D negative. */
/* Call after GPIO/TIM1/3/4/5/6/8 initialization; starts TIM6 interrupt. */
void Motor_Init(void);
/* No software speed cap. Reject nonfinite inputs/conversion overflow atomically.
   PWM, slew, watchdog, feedback and fault handling remain in the controller. */
MotorResult Motor_SetTargetMPS(uint8_t motor, float mps);
MotorResult Motor_SetTargetsMPS(const float mps[MOTOR_COUNT]);
MotorResult Motor_SetTargetRPM(uint8_t motor, float rpm);
MotorResult Motor_SetTargetsRPM(const float rpm[MOTOR_COUNT]);
MotorResult Motor_KeepAlive(void);
MotorResult Motor_Configure(uint8_t motor, const MotorConfig *config);
MotorResult Motor_GetConfig(uint8_t motor, MotorConfig *config);
MotorResult Motor_GetFeedback(MotorSnapshot *snapshot);
MotorResult Motor_GetStatus(MotorStatus *status);
MotorResult Motor_SetOpenLoop(uint8_t motor, int16_t permille);
void Motor_SetPermille(uint8_t motor, int16_t permille); /* legacy; result in g_motor_last_result */
void Motor_StopAll(void);
void Motor_ClearFaults(void);
void Motor_EmergencyStop(void);
void Motor_RunControlStep(const uint16_t counts[MOTOR_COUNT]);
void Motor_LatchTimingFault(void);
void Motor_ControlTimerISR(void);
void Motor_Process(void); /* service task: debugger mailbox and manual test */

extern volatile float g_motor_target_rpm[MOTOR_COUNT];
extern volatile uint32_t g_motor_submit_seq, g_motor_keepalive_seq;
extern volatile uint32_t g_motor_ack_seq, g_motor_keepalive_ack;
extern volatile uint32_t g_motor_stop_request, g_motor_clear_request;
/* Changes on explicit stop/clear; bounded debug clients discard pending work. */
extern volatile uint32_t g_motor_stop_generation;
extern volatile MotorResult g_motor_last_result;
extern volatile MotorSnapshot g_motor_feedback;
/* Odd while publishing, even when stable. Use Motor_GetFeedback in code. */
extern volatile uint32_t g_motor_feedback_seq;
extern volatile uint32_t g_motor_config_seq, g_motor_config_ack, g_motor_config_channel;
extern volatile MotorConfig g_motor_config_request;
extern volatile uint32_t g_test_request, g_test_state, g_test_current_motor;
extern volatile uint32_t g_test_result_mask;
extern volatile uint8_t g_test_result_flags[MOTOR_COUNT];
extern volatile int64_t g_test_forward_ticks[MOTOR_COUNT], g_test_reverse_ticks[MOTOR_COUNT];
#endif
