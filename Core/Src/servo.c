#include "servo.h"
#ifndef SERVO_HOST_TEST
#include "tim.h"
#endif

const ServoConfig g_servo_config[SERVO_COUNT] = {
    {SERVO_MIN_PULSE_US, SERVO_CENTER_PULSE_US, SERVO_MAX_PULSE_US,
     SERVO_MAX_ANGLE_DEGREES}, /* PB14 */
    {SERVO_MIN_PULSE_US, SERVO_CENTER_PULSE_US, SERVO_MAX_PULSE_US,
     SERVO_MAX_ANGLE_DEGREES}, /* PB15 */
    {SERVO_MIN_PULSE_US, SERVO_CENTER_PULSE_US, SERVO_MAX_PULSE_US,
     SERVO_MAX_ANGLE_DEGREES} /* PB8 */
};

volatile uint32_t g_gripper_request = 0;
volatile uint32_t g_gimbal_request = 0;
volatile uint8_t g_gripper_state = 0, g_gimbal_state = 0;
volatile uint16_t g_servo_request_us[SERVO_COUNT] = {0};
volatile uint16_t g_servo_applied_us[SERVO_COUNT] = {0};
volatile uint32_t g_servo_invalid_requests = 0;
volatile uint8_t g_servo_moving[SERVO_COUNT] = {0};
typedef struct {
  TIM_HandleTypeDef *timer;
  uint32_t channel;
} ServoOutput;
static const ServoOutput servo_outputs[SERVO_COUNT] = {
    {&htim12, TIM_CHANNEL_1}, {&htim12, TIM_CHANNEL_2}, {&htim16, TIM_CHANNEL_1}};
typedef struct {
  uint16_t start_us, target_us;
  uint32_t started_ms, duration_ms;
} ServoMove;
static ServoMove moves[SERVO_COUNT];

static HAL_StatusTypeDef reject(void)
{
  ++g_servo_invalid_requests;
  return HAL_ERROR;
}

static uint8_t valid_config(uint8_t servo)
{
  const ServoConfig *c = &g_servo_config[servo];
  return (uint8_t)(c->min_pulse_us >= SERVO_MIN_PULSE_US && c->min_pulse_us < c->center_pulse_us &&
                   c->center_pulse_us < c->max_pulse_us && c->max_pulse_us <= SERVO_MAX_PULSE_US &&
                   c->max_angle_degrees >= 2U);
}

static uint8_t valid_pulse(uint8_t servo, uint16_t pulse_us)
{
  return (uint8_t)(pulse_us == 0U || (pulse_us >= g_servo_config[servo].min_pulse_us &&
                                      pulse_us <= g_servo_config[servo].max_pulse_us));
}

static void apply(uint8_t servo, uint16_t pulse_us)
{
  const ServoOutput *out = &servo_outputs[servo];
  __HAL_TIM_SET_COMPARE(out->timer, out->channel, pulse_us);
  volatile uint8_t *state = servo == SERVO_ANALOG ? &g_gripper_state : &g_gimbal_state;
  uint16_t first = servo == SERVO_ANALOG ? GRIPPER_OPEN_US : GIMBAL_UP_US;
  uint16_t second = servo == SERVO_ANALOG ? GRIPPER_CLOSE_US : GIMBAL_DOWN_US;
  if (servo != SERVO_THIRD) {
    if (!pulse_us)
      *state = 0;
    else if (first != second)
      *state = pulse_us == first ? 1U : (pulse_us == second ? 2U : 0U);
    else if (pulse_us != g_servo_applied_us[servo])
      *state = 0;
  }
  g_servo_applied_us[servo] = pulse_us;
  g_servo_request_us[servo] = pulse_us;
}

static HAL_StatusTypeDef angle_to_pulse(uint8_t servo, uint16_t angle, uint16_t *pulse_us)
{
  if (servo >= SERVO_COUNT || !valid_config(servo))
    return reject();
  const ServoConfig *c = &g_servo_config[servo];
  if (angle > c->max_angle_degrees)
    return reject();
  uint32_t half = c->max_angle_degrees / 2U;
  uint32_t span, offset, base, scale;
  if (angle <= half) {
    base = c->min_pulse_us;
    span = c->center_pulse_us - base;
    offset = angle;
    scale = half;
  } else {
    base = c->center_pulse_us;
    span = c->max_pulse_us - base;
    offset = angle - half;
    scale = c->max_angle_degrees - half;
  }
  *pulse_us = (uint16_t)(base + (span * offset + scale / 2U) / scale);
  return HAL_OK;
}

void Servo_Init(void)
{
  g_servo_invalid_requests = 0;
  g_gripper_request = g_gimbal_request = 0;
  g_gripper_state = g_gimbal_state = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (!valid_config(i)) {
      Error_Handler();
      return;
    }
    g_servo_moving[i] = 0U;
    apply(i, 0U);
  }
  /* Both APB timer kernels are 200MHz in this project. Validate every
     output's 1us tick / 20ms frame before starting any PWM channel. */
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    const TIM_HandleTypeDef *timer = servo_outputs[i].timer;
    if (timer->Init.Prescaler != SERVO_TIMER_PRESCALER ||
        timer->Init.Period != SERVO_FRAME_US - 1U) {
      Error_Handler();
      return;
    }
  }
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    if (HAL_TIM_PWM_Start(servo_outputs[i].timer, servo_outputs[i].channel) != HAL_OK) {
      Error_Handler();
      return;
    }
  }
  /* Apply boot commands only after every output has initialized successfully. */
  if (Servo_SetGripperState(GRIPPER_CLOSE) != HAL_OK || Servo_SetGimbalState(GIMBAL_UP) != HAL_OK)
    Error_Handler();
}

HAL_StatusTypeDef Servo_SetPulseUs(uint8_t servo, uint16_t pulse_us)
{
  if (servo >= SERVO_COUNT || !valid_config(servo) || !valid_pulse(servo, pulse_us))
    return reject();
  g_servo_moving[servo] = 0U;
  apply(servo, pulse_us);
  return HAL_OK;
}

HAL_StatusTypeDef Servo_SetAngle(uint8_t servo, uint16_t angle_degrees)
{
  uint16_t pulse_us;
  if (angle_to_pulse(servo, angle_degrees, &pulse_us) != HAL_OK)
    return HAL_ERROR;
  return Servo_SetPulseUs(servo, pulse_us);
}

HAL_StatusTypeDef Servo_SetGripperState(GripperState state)
{
  if (state != GRIPPER_OPEN && state != GRIPPER_CLOSE)
    return reject();
  HAL_StatusTypeDef result =
      Servo_SetPulseUs(SERVO_ANALOG, state == GRIPPER_OPEN ? GRIPPER_OPEN_US : GRIPPER_CLOSE_US);
  if (result == HAL_OK)
    g_gripper_state = (uint8_t)state;
  return result;
}

HAL_StatusTypeDef Servo_SetGimbalState(GimbalState state)
{
  if (state != GIMBAL_UP && state != GIMBAL_DOWN)
    return reject();
  HAL_StatusTypeDef result =
      Servo_SetPulseUs(SERVO_DIGITAL, state == GIMBAL_UP ? GIMBAL_UP_US : GIMBAL_DOWN_US);
  if (result == HAL_OK)
    g_gimbal_state = (uint8_t)state;
  return result;
}

HAL_StatusTypeDef Servo_MoveToAngle(uint8_t servo, uint16_t angle_degrees, uint32_t duration_ms)
{
  uint16_t pulse_us;
  if (angle_to_pulse(servo, angle_degrees, &pulse_us) != HAL_OK)
    return HAL_ERROR;
  if (duration_ms > SERVO_MAX_MOVE_MS)
    return reject();
  if (duration_ms == 0U)
    return Servo_SetPulseUs(servo, pulse_us);
  if (g_servo_applied_us[servo] == 0U)
    return reject();
  moves[servo].start_us = g_servo_applied_us[servo];
  moves[servo].target_us = pulse_us;
  moves[servo].started_ms = HAL_GetTick();
  moves[servo].duration_ms = duration_ms;
  g_servo_request_us[servo] = g_servo_applied_us[servo];
  g_servo_moving[servo] = (uint8_t)(pulse_us != g_servo_applied_us[servo]);
  if (g_servo_moving[servo]) {
    if (servo == SERVO_ANALOG)
      g_gripper_state = 0;
    if (servo == SERVO_DIGITAL)
      g_gimbal_state = 0;
  }
  return HAL_OK;
}

HAL_StatusTypeDef Servo_Stop(uint8_t servo)
{
  if (servo == SERVO_ANALOG)
    g_gripper_request = 0;
  if (servo == SERVO_DIGITAL)
    g_gimbal_request = 0;
  return Servo_SetPulseUs(servo, 0U);
}

void Servo_StopAll(void)
{
  for (uint8_t i = 0; i < SERVO_COUNT; ++i)
    (void)Servo_Stop(i);
}

void Servo_Process(void)
{
  /* Named state requests take priority over a raw pulse pending in this tick.
     Consume before applying: a held state never overrides later pulse edits. */
  uint32_t gripper = g_gripper_request;
  uint32_t gimbal = g_gimbal_request;
  if (gripper != 0U) {
    g_gripper_request = 0;
    (void)Servo_SetGripperState((GripperState)gripper);
  }
  if (gimbal != 0U) {
    g_gimbal_request = 0;
    (void)Servo_SetGimbalState((GimbalState)gimbal);
  }
  for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
    uint16_t requested = g_servo_request_us[i];
    if (requested != g_servo_applied_us[i]) {
      if (Servo_SetPulseUs(i, requested) != HAL_OK) {
        g_servo_request_us[i] = g_servo_applied_us[i];
      }
    }
    if (g_servo_moving[i]) {
      ServoMove *m = &moves[i];
      uint32_t elapsed = (uint32_t)(HAL_GetTick() - m->started_ms);
      if (elapsed >= m->duration_ms) {
        apply(i, m->target_us);
        g_servo_moving[i] = 0U;
      } else {
        int32_t delta = (int32_t)m->target_us - m->start_us;
        int32_t step = delta * (int32_t)elapsed / (int32_t)m->duration_ms;
        apply(i, (uint16_t)((int32_t)m->start_us + step));
      }
    }
  }
}
