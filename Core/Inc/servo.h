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

enum { SERVO_GRIPPER = 0U, SERVO_ANALOG = SERVO_GRIPPER, SERVO_DIGITAL = 1U, SERVO_THIRD = 2U, SERVO_ARM = SERVO_THIRD };

typedef enum { GRIPPER_OPEN = 1U, GRIPPER_CLOSE = 2U } GripperState;
typedef enum { GIMBAL_UP = 1U, GIMBAL_DOWN = 2U } GimbalState;
typedef enum { ARM_UP = 1U, ARM_DOWN = 2U } ArmState;

/* One-shot debugger commands: 0=none, 1=open/up, 2=close/down.
   Servo_Process consumes each request and resets it to 0. These are commands,
   not measured positions. Wait for 0 before submitting the next request. */
extern volatile uint32_t g_gripper_request;
extern volatile uint32_t g_gimbal_request;
extern volatile uint32_t g_arm_request;
/* Applied software states: 0=unset/custom/stopped, 1=open/up, 2=close/down.
   These describe control output, not a measured mechanical position. */
extern volatile uint8_t g_gripper_state, g_gimbal_state, g_arm_state;

/* Service-task API: directly applies the configured pulse, without ramping. */
HAL_StatusTypeDef Servo_SetGripperState(GripperState state);
HAL_StatusTypeDef Servo_SetGimbalState(GimbalState state);
HAL_StatusTypeDef Servo_SetArmState(ArmState state);

typedef struct {
  uint16_t min_pulse_us;    /* Logical zero, not a measured shaft angle. */
  uint16_t center_pulse_us; /* Logical half travel. */
  uint16_t max_pulse_us;
  uint16_t max_angle_degrees;
} ServoConfig;

/* PB14/TIM12_CH1 = PTK7462; PB10/TIM2_CH3 = PWM digital;
   PB11/TIM2_CH4 = PM25S arm (calibrate travel after mounting).
   PB14 uses 333Hz, PB10 and PB11 use 50Hz, channel-specific pulse limits, logical 0/90/180.
   Calibrate each entry separately for the actual servo and mechanism. */
extern const ServoConfig g_servo_config[SERVO_COUNT];

/* Debugger mailbox, consumed by the 2ms service task. Write 0 to disable one channel.
   During a timed move this mirrors the current output, not the final target.
   Use setters from the service task only; do not call from an ISR. */
extern volatile uint16_t g_servo_request_us[SERVO_COUNT];
extern volatile uint16_t g_servo_applied_us[SERVO_COUNT];
extern volatile uint32_t g_servo_invalid_requests;
extern volatile uint8_t g_servo_moving[SERVO_COUNT];

/* Apply the three configured boot pulses after all PWM channels start. */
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
