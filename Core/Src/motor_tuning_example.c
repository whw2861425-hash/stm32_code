#include "motor_tuning_example.h"
#include "motor_driver.h"
#include "chassis_command.h"
#include "chassis_serial.h"
#include <math.h>
volatile uint32_t g_tuning_request_seq, g_tuning_ack_seq;
volatile uint32_t g_tuning_channel = 0; /* A only; all-wheel tests explicitly select 4. */
volatile uint32_t g_tuning_state;
volatile MotorResult g_tuning_result;
volatile float g_tuning_rpm = TUNING_DEFAULT_RPM;
volatile uint32_t g_tuning_mode = MOTOR_TUNING_RPM;
volatile float g_tuning_vx_mps = TUNING_DEFAULT_VX_MPS, g_tuning_vy_mps, g_tuning_yaw_rad_s;
volatile uint32_t g_tuning_applied_channel = UINT32_MAX, g_tuning_applied_mode;
volatile uint32_t g_tuning_remaining_ms;
volatile float g_tuning_applied_rpm;
static uint8_t active;
static uint32_t started, renewed, stop_seen;
static uint32_t active_channel, active_mode;
static float active_rpm;

static void process(MotorStatus s)
{
  if (stop_seen != g_motor_stop_generation) {
    stop_seen = g_motor_stop_generation;
    active = 0;
    g_tuning_state = MOTOR_TUNING_CANCELLED;
    g_tuning_result = MOTOR_OK;
    g_tuning_ack_seq = g_tuning_request_seq;
    return;
  }
  if (s.faults) {
    active = 0;
    g_tuning_state = MOTOR_TUNING_FAULT;
    g_tuning_result = MOTOR_FAULT;
    g_tuning_ack_seq = g_tuning_request_seq;
    return;
  }
  if (active && s.mode != MOTOR_SPEED) {
    active = 0;
    g_tuning_state = MOTOR_TUNING_CANCELLED;
    g_tuning_result = MOTOR_OK;
    g_tuning_ack_seq = g_tuning_request_seq;
    return;
  }
  /* Deadline and renewal must run even if debugger requests arrive every
     iteration. A busy request cannot extend this run or starve its renewal. */
  if (active && (uint32_t)(s.time_ms - started) >= TUNING_DURATION_MS) {
    active = 0;
    Motor_StopAll();
    stop_seen = g_motor_stop_generation;
    g_tuning_ack_seq = g_tuning_request_seq;
    g_tuning_state = MOTOR_TUNING_DONE;
    g_tuning_result = MOTOR_OK;
    return;
  }
  if (active && (uint32_t)(s.time_ms - renewed) >= TUNING_RENEW_MS) {
    renewed = s.time_ms;
    MotorResult renewal_result = Motor_KeepAlive();
    if (renewal_result != MOTOR_OK) {
      g_tuning_result = renewal_result;
      active = 0;
      g_tuning_state = MOTOR_TUNING_FAULT;
      g_tuning_ack_seq = g_tuning_request_seq;
      return;
    }
  }
  if (g_tuning_request_seq != g_tuning_ack_seq) {
    uint32_t seq = g_tuning_request_seq, channel = g_tuning_channel;
    uint32_t mode = g_tuning_mode;
    ChassisVelocity velocity = {g_tuning_vx_mps, g_tuning_vy_mps, g_tuning_yaw_rad_s};
    float rpm = g_tuning_rpm;
    if (seq != g_tuning_request_seq)
      return;
    /* RPM updates stay with the active wheel selection and original deadline.
       Body mode and channel changes still require an explicit stop first. */
    if (active && active_mode == MOTOR_TUNING_RPM && mode == MOTOR_TUNING_RPM &&
        channel == active_channel && !g_chassis_serial_active && s.mode == MOTOR_SPEED &&
        !(g_test_state >= 1U && g_test_state <= 3U)) {
      if (!isfinite(rpm) || rpm == 0.0f) {
        Motor_StopAll();
        stop_seen = g_motor_stop_generation;
        active = 0;
        g_tuning_result = (isfinite(rpm) && rpm == 0.0f) ? MOTOR_OK : MOTOR_INVALID;
        g_tuning_state =
            g_tuning_result == MOTOR_OK ? MOTOR_TUNING_CANCELLED : MOTOR_TUNING_REJECTED;
      } else {
        float targets[MOTOR_COUNT] = {0};
        for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
          if (channel == MOTOR_TUNING_ALL || channel == i)
            targets[i] = rpm;
        g_tuning_result = Motor_SetTargetsRPM(targets);
        if (g_tuning_result == MOTOR_OK) {
          active_rpm = rpm;
          renewed = s.time_ms; /* SetTargets also renews the motor watchdog. */
        }
      }
      g_tuning_ack_seq = seq;
      return;
    }
    /* Other requests during an existing run are consumed, never queued. */
    /* The manual diagnostic owns all three phases, including its idle pause. */
    if (active || g_chassis_serial_active || s.mode != MOTOR_IDLE ||
        (g_test_state >= 1U && g_test_state <= 3U)) {
      g_tuning_result = MOTOR_BUSY;
      if (!active)
        g_tuning_state = MOTOR_TUNING_REJECTED;
      g_tuning_ack_seq = seq;
      return;
    }
    if ((mode != MOTOR_TUNING_RPM && mode != MOTOR_TUNING_BODY) ||
        (mode == MOTOR_TUNING_RPM &&
         (channel > MOTOR_TUNING_ALL || !isfinite(rpm) || rpm == 0.0f)) ||
        (mode == MOTOR_TUNING_BODY &&
         (!isfinite(velocity.vx_mps) || !isfinite(velocity.vy_mps) ||
          !isfinite(velocity.yaw_rad_s) ||
          (velocity.vx_mps == 0 && velocity.vy_mps == 0 && velocity.yaw_rad_s == 0)))) {
      g_tuning_result = MOTOR_INVALID;
      g_tuning_state = MOTOR_TUNING_REJECTED;
      g_tuning_ack_seq = seq;
      return;
    }
    {
      float targets[MOTOR_COUNT] = {0};
      /* One atomic four-axis command: all wheels see the new target before
         the next control step; each retains its own PI/encoder state. */
      if (mode == MOTOR_TUNING_BODY) {
        g_tuning_result = Chassis_MapWheels(&velocity, targets) == CHASSIS_OK
                              ? Motor_SetTargetsMPS(targets)
                              : MOTOR_INVALID;
      } else {
        for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
          if (channel == MOTOR_TUNING_ALL || channel == i)
            targets[i] = rpm;
        g_tuning_result = Motor_SetTargetsRPM(targets);
      }
      if (g_tuning_result != MOTOR_OK) {
        g_tuning_state = MOTOR_TUNING_REJECTED;
        g_tuning_ack_seq = seq;
        return;
      }
    }
    active = 1;
    active_channel = mode == MOTOR_TUNING_RPM ? channel : MOTOR_TUNING_ALL;
    active_mode = mode;
    active_rpm = mode == MOTOR_TUNING_RPM ? rpm : 0.0f;
    started = renewed = s.time_ms;
    g_tuning_state = MOTOR_TUNING_RUNNING;
    g_tuning_ack_seq = seq;
    return;
  }
}

void MotorTuningExample_Process(void)
{
  if (!active && g_tuning_request_seq == g_tuning_ack_seq &&
      stop_seen == g_motor_stop_generation && !g_motor_feedback.faults)
    return;
  MotorStatus s;
  if (Motor_GetStatus(&s) != MOTOR_OK)
    return;
  process(s);
  g_tuning_applied_channel = active ? active_channel : UINT32_MAX;
  g_tuning_applied_mode = active_mode;
  g_tuning_applied_rpm = active ? active_rpm : 0.0f;
  uint32_t elapsed = s.time_ms - started;
  g_tuning_remaining_ms = active && elapsed < TUNING_DURATION_MS ? TUNING_DURATION_MS - elapsed : 0;
}
