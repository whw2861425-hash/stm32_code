#include "motor_driver.h"
#include "chassis_serial.h"
#include "motor_encoder.h"
#include "motor_output.h"
#ifdef MOTOR_HOST_TEST
#include "mock_hal.h"
#else
#include "tim.h"
#include "app_rtos.h"
#endif
#ifdef RTOS_HOST_TEST
#include "app_rtos.h"
#endif

static MotorControl control;
static uint8_t initialized;
volatile float g_motor_target_rpm[MOTOR_COUNT];
volatile uint32_t g_motor_submit_seq, g_motor_keepalive_seq;
volatile uint32_t g_motor_ack_seq, g_motor_keepalive_ack;
volatile uint32_t g_motor_stop_request, g_motor_clear_request;
volatile uint32_t g_motor_stop_generation;
volatile MotorResult g_motor_last_result;
volatile MotorSnapshot g_motor_feedback;
volatile uint32_t g_motor_feedback_seq;
volatile uint32_t g_motor_config_seq, g_motor_config_ack, g_motor_config_channel;
/* Staging request initially describes A. Selecting another channel does NOT
   reload this buffer; B/C need encoder_sign=+1, while A/D need -1. */
volatile MotorConfig g_motor_config_request = {MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI,
                                               MOTOR_DEFAULT_SLEW_RPM_S, MOTOR_DEFAULT_OUTPUT_LIMIT,
                                               MOTOR_ENCODER_SIGN_A};

/* Manual diagnostic: 0 idle, 1 forward, 2 pause, 3 reverse, 4 done, 5 aborted. */
volatile uint32_t g_test_request, g_test_state, g_test_current_motor, g_test_result_mask;
volatile uint8_t g_test_result_flags[MOTOR_COUNT];
volatile int64_t g_test_forward_ticks[MOTOR_COUNT], g_test_reverse_ticks[MOTOR_COUNT];
static uint32_t test_started, test_sampled;
static int64_t test_count;
static uint8_t test_next;

static uint32_t lock(void)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  __DMB();
  return key;
}
static void unlock(uint32_t key)
{
  __DMB();
  __set_PRIMASK(key);
}
static void publish(void)
{
  ++g_motor_feedback_seq;
  __DMB();
  g_motor_feedback = control.feedback;
  __DMB();
  ++g_motor_feedback_seq;
}
static void apply(void)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    MotorOutput_Apply(i, control.feedback.motor[i].pwm_permille);
}
void Motor_Init(void)
{
  uint16_t counts[MOTOR_COUNT];
  MotorOutput_Init();
  MotorEncoder_Init();
  MotorEncoder_Read(counts);
  MotorControl_Init(&control, counts);
  initialized = 1;
  publish();
#if defined(MOTOR_HOST_TEST) && !defined(RTOS_HOST_TEST)
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    Error_Handler();
#endif
}
void Motor_RunControlStep(const uint16_t counts[MOTOR_COUNT])
{
  uint32_t key = lock();
  MotorControl_Tick(&control, counts);
  apply();
  publish();
  unlock(key);
}
void Motor_LatchTimingFault(void)
{
  uint32_t key = lock();
  MotorOutput_StopAll();
  control.feedback.faults |= MOTOR_FAULT_TIMING;
  control.feedback.fault_channels |= 15U;
  MotorControl_Stop(&control);
  publish();
  unlock(key);
}
void Motor_ControlTimerISR(void)
{
  if (initialized) {
    uint16_t counts[MOTOR_COUNT];
    MotorEncoder_Read(counts);
#if defined(MOTOR_HOST_TEST) && !defined(RTOS_HOST_TEST)
    Motor_RunControlStep(counts);
#else
    AppRTOS_TimerISR(counts);
#endif
  }
}
#ifdef MOTOR_HOST_TEST
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
    Motor_ControlTimerISR();
}
#endif
MotorResult Motor_SetTargetsRPM(const float rpm[MOTOR_COUNT])
{
  uint32_t key = lock();
  MotorResult result = initialized ? MotorControl_SetTargets(&control, rpm) : MOTOR_BUSY;
  if (result == MOTOR_OK) {
    apply();
    publish();
  }
  unlock(key);
  return result;
}
MotorResult Motor_SetTargetRPM(uint8_t motor, float rpm)
{
  uint32_t key = lock();
  MotorResult result = initialized ? MotorControl_SetTarget(&control, motor, rpm) : MOTOR_BUSY;
  if (result == MOTOR_OK) {
    apply();
    publish();
  }
  unlock(key);
  return result;
}
MotorResult Motor_SetTargetMPS(uint8_t motor, float mps)
{
  /* No speed clipping. The RPM API rejects NaN/Inf, including conversion overflow. */
  return Motor_SetTargetRPM(motor, mps / MOTOR_MPS_PER_RPM);
}
MotorResult Motor_SetTargetsMPS(const float mps[MOTOR_COUNT])
{
  float rpm[MOTOR_COUNT];
  if (!mps)
    return MOTOR_INVALID;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    rpm[i] = mps[i] / MOTOR_MPS_PER_RPM;
  }
  return Motor_SetTargetsRPM(rpm);
}
MotorResult Motor_SetOpenLoop(uint8_t motor, int16_t duty)
{
  uint32_t key = lock();
  MotorResult result = initialized ? MotorControl_SetOpen(&control, motor, duty) : MOTOR_BUSY;
  if (result == MOTOR_OK) {
    apply();
    publish();
  }
  unlock(key);
  return result;
}
void Motor_SetPermille(uint8_t motor, int16_t permille)
{
  g_motor_last_result = Motor_SetOpenLoop(motor, permille);
}
MotorResult Motor_KeepAlive(void)
{
  uint32_t key = lock();
  MotorResult result = initialized ? MotorControl_KeepAlive(&control) : MOTOR_BUSY;
  unlock(key);
  return result;
}
MotorResult Motor_Configure(uint8_t motor, const MotorConfig *config)
{
  uint32_t key = lock();
  MotorResult result = initialized ? MotorControl_Configure(&control, motor, config) : MOTOR_BUSY;
  unlock(key);
  return result;
}
MotorResult Motor_GetConfig(uint8_t motor, MotorConfig *config)
{
  uint32_t key;
  if (motor >= MOTOR_COUNT || !config)
    return MOTOR_INVALID;
  key = lock();
  if (!initialized) {
    unlock(key);
    return MOTOR_BUSY;
  }
  *config = control.config[motor];
  unlock(key);
  return MOTOR_OK;
}
MotorResult Motor_GetFeedback(MotorSnapshot *snapshot)
{
  uint32_t key;
  if (!snapshot)
    return MOTOR_INVALID;
  key = lock();
  if (!initialized) {
    unlock(key);
    return MOTOR_BUSY;
  }
  *snapshot = control.feedback;
  unlock(key);
  return MOTOR_OK;
}
MotorResult Motor_GetStatus(MotorStatus *status)
{
  uint32_t key;
  if (!status)
    return MOTOR_INVALID;
  key = lock();
  if (!initialized) {
    unlock(key);
    return MOTOR_BUSY;
  }
  status->time_ms = control.feedback.time_ms;
  status->faults = control.feedback.faults;
  status->fault_channels = control.feedback.fault_channels;
  status->mode = control.feedback.mode;
  unlock(key);
  return MOTOR_OK;
}
/* Discard pending debugger commands on stop/clear; a NEW sequence is required. */
static void discard_mailbox(void)
{
  g_motor_ack_seq = g_motor_submit_seq;
  g_motor_keepalive_ack = g_motor_keepalive_seq;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    g_motor_target_rpm[i] = 0.0f;
}
void Motor_StopAll(void)
{
  uint32_t key = lock();
  ++g_motor_stop_generation;
  if (initialized) {
    MotorControl_Stop(&control);
    MotorOutput_StopAll();
    publish();
  }
  discard_mailbox();
  if (g_test_state >= 1U && g_test_state <= 3U)
    g_test_state = 5;
  g_test_request = 0;
  unlock(key);
}
void Motor_ClearFaults(void)
{
  uint32_t key = lock();
  ++g_motor_stop_generation;
  if (initialized) {
    MotorControl_ClearFaults(&control);
    MotorOutput_StopAll();
    publish();
  }
  discard_mailbox();
  g_test_state = 5;
  g_test_request = 0;
  unlock(key);
}
void Motor_EmergencyStop(void)
{
  MotorOutput_StopAll();
}

static void test_step(const MotorSnapshot *s)
{
  uint8_t i = (uint8_t)g_test_current_motor;
  if (g_test_request == 2U || (s->faults && g_test_state >= 1U && g_test_state <= 3U)) {
    g_test_request = 0;
    Motor_StopAll();
    if (i < MOTOR_COUNT) {
      g_test_result_flags[i] |= 8U;
      g_test_result_mask |= 1UL << i;
    }
    g_test_state = 5;
    return;
  }
  if (g_test_request == 1U) {
    g_test_request = 0;
    if (s->faults || g_chassis_serial_active || s->mode != MOTOR_IDLE ||
        (g_test_state >= 1U && g_test_state <= 3U)) {
      g_motor_last_result = s->faults ? MOTOR_FAULT : MOTOR_BUSY;
      return;
    }
    Motor_StopAll();
    for (uint8_t j = 0; j < MOTOR_COUNT; ++j) {
      g_test_result_flags[j] = 0;
      g_test_forward_ticks[j] = g_test_reverse_ticks[j] = 0;
    }
    g_test_result_mask = 0;
    g_test_current_motor = i = 0;
    test_count = s->motor[0].total_count;
    test_started = s->time_ms;
    g_test_state = 1;
  }
  if (i >= MOTOR_COUNT || (uint32_t)(s->time_ms - test_sampled) < MOTOR_TEST_SAMPLE_MS)
    return;
  test_sampled = s->time_ms;
  if (g_test_state == 1U || g_test_state == 3U) {
    uint32_t elapsed = s->time_ms - test_started;
    if (elapsed < MOTOR_TEST_RUN_MS) {
      uint32_t ramp = elapsed * MOTOR_TEST_RAMP_PER_MS;
      int16_t duty = (int16_t)(ramp < MOTOR_TEST_DUTY ? ramp : MOTOR_TEST_DUTY);
      Motor_SetPermille(i, g_test_state == 1U ? duty : (int16_t)-duty);
    } else {
      Motor_SetPermille(i, 0);
      if (g_test_state == 1U) {
        g_test_forward_ticks[i] = s->motor[i].total_count - test_count;
        test_next = 0;
      } else {
        g_test_reverse_ticks[i] = s->motor[i].total_count - test_count;
        if (!g_test_forward_ticks[i])
          g_test_result_flags[i] |= 1U;
        if (!g_test_reverse_ticks[i])
          g_test_result_flags[i] |= 2U;
        /* Opposite signs alone are insufficient: an inverted encoder would
           pass that check and turn the speed loop into positive feedback. */
        if (g_test_forward_ticks[i] < 0 || g_test_reverse_ticks[i] > 0)
          g_test_result_flags[i] |= 4U;
        if (g_test_result_flags[i])
          g_test_result_mask |= 1UL << i;
        if (i == MOTOR_COUNT - 1U) {
          Motor_StopAll();
          g_test_state = 4;
          return;
        }
        test_next = 1;
      }
      test_started = s->time_ms;
      g_test_state = 2;
    }
  } else if (g_test_state == 2U && (uint32_t)(s->time_ms - test_started) >= MOTOR_TEST_PAUSE_MS) {
    if (test_next) {
      ++g_test_current_motor;
      i = (uint8_t)g_test_current_motor;
      g_test_state = 1;
    } else
      g_test_state = 3;
    test_count = s->motor[i].total_count;
    test_started = s->time_ms;
  }
}
void Motor_Process(void)
{
  MotorSnapshot s;
  if (!initialized)
    return;
  if (g_motor_stop_request) {
    g_motor_stop_request = 0;
    Motor_StopAll();
  }
  if (g_motor_clear_request) {
    g_motor_clear_request = 0;
    Motor_ClearFaults();
  }
  if (g_motor_config_seq != g_motor_config_ack) {
    uint32_t seq = g_motor_config_seq;
    MotorConfig p = g_motor_config_request;
    uint32_t channel = g_motor_config_channel;
    if (seq == g_motor_config_seq) {
      g_motor_last_result =
          channel < MOTOR_COUNT ? Motor_Configure((uint8_t)channel, &p) : MOTOR_INVALID;
      g_motor_config_ack = seq;
    }
  }
  if (g_motor_submit_seq != g_motor_ack_seq) {
    uint32_t seq = g_motor_submit_seq;
    float rpm[MOTOR_COUNT];
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
      rpm[i] = g_motor_target_rpm[i];
    if (seq == g_motor_submit_seq) {
      g_motor_last_result = g_chassis_serial_active ? MOTOR_BUSY : Motor_SetTargetsRPM(rpm);
      g_motor_ack_seq = seq;
    }
  }
  if (g_motor_keepalive_seq != g_motor_keepalive_ack) {
    uint32_t seq = g_motor_keepalive_seq;
    g_motor_last_result = g_chassis_serial_active ? MOTOR_BUSY : Motor_KeepAlive();
    g_motor_keepalive_ack = seq;
  }
  /* Only the manual diagnostic needs encoder counts. Idle/bounded/serial
     operation must not copy all wheel feedback just to discover no work. */
  if ((g_test_request || (g_test_state >= 1U && g_test_state <= 3U)) &&
      Motor_GetFeedback(&s) == MOTOR_OK)
    test_step(&s);
}
