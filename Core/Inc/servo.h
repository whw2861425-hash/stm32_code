#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef SERVO_HOST_TEST
#include "mock_servo_hal.h"
#elif defined(UART_HOST_TEST)
#include "mock_uart_hal.h"
#else
#include "stm32h7xx_hal.h"
#endif

#include "servo_config.h"

enum { SERVO_ANALOG = 0U, SERVO_DIGITAL = 1U, SERVO_THIRD = 2U };

typedef enum { GRIPPER_OPEN = 1U, GRIPPER_CLOSE = 2U } GripperState;
typedef enum { GIMBAL_UP = 1U, GIMBAL_DOWN = 2U } GimbalState;

/* One-shot debugger commands: 0=none, 1=open/up, 2=close/down.
   Servo_Process consumes each request and resets it to 0. These are commands,
   not measured positions. Wait for 0 before submitting the next request. */
extern volatile uint32_t g_gripper_request;
extern volatile uint32_t g_gimbal_request;
/* Applied software states: 0=unset/custom/stopped, 1=open/up, 2=close/down.
   These describe control output, not a measured mechanical position. */
extern volatile uint8_t g_gripper_state, g_gimbal_state;

/* Service-task API: directly applies the configured pulse, without ramping. */
HAL_StatusTypeDef Servo_SetGripperState(GripperState state);
HAL_StatusTypeDef Servo_SetGimbalState(GimbalState state);

typedef struct {
  uint16_t min_pulse_us;    /* Logical zero, not a measured shaft angle. */
  uint16_t center_pulse_us; /* Logical half travel. */
  uint16_t max_pulse_us;
  uint16_t max_angle_degrees;
} ServoConfig;

/* PB14/TIM12_CH1 = analog; PB15/TIM12_CH2 = PWM digital;
   PB8/TIM16_CH1 = third PWM servo (type/travel require calibration).
   Reference profile: 50Hz, 500/1500/2500us, logical 0/90/180.
   Calibrate each entry separately for the actual servo and mechanism. */
extern const ServoConfig g_servo_config[SERVO_COUNT];

/* Debugger mailbox, consumed by the 2ms service task. Write 0 to disable one channel.
   During a timed move this mirrors the current output, not the final target.
   Use setters from the service task only; do not call from an ISR. */
extern volatile uint16_t g_servo_request_us[SERVO_COUNT];
extern volatile uint16_t g_servo_applied_us[SERVO_COUNT];
extern volatile uint32_t g_servo_invalid_requests;
extern volatile uint8_t g_servo_moving[SERVO_COUNT];

/* Initializes PWM, then closes PB14 and raises PB15 using servo_config.h.
   The third channel stays at zero duty. Reinitialization reapplies these states. */
void Servo_Init(void);
HAL_StatusTypeDef Servo_SetPulseUs(uint8_t servo, uint16_t pulse_us);
HAL_StatusTypeDef Servo_SetAngle(uint8_t servo, uint16_t angle_degrees);
/* duration=0 applies immediately. A timed move requires an enabled channel;
   interpolation starts from the commanded pulse, not measured position.
   duration is limited to 60s. Hardware continues PWM between service calls. */
HAL_StatusTypeDef Servo_MoveToAngle(uint8_t servo, uint16_t angle_degrees, uint32_t duration_ms);
HAL_StatusTypeDef Servo_Stop(uint8_t servo);
void Servo_StopAll(void);
void Servo_Process(void);

#ifdef __cplusplus
}
#endif
#endif
