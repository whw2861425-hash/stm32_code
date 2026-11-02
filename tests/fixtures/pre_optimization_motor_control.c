#include "motor_control.h"
#include <math.h>
#include <string.h>

static float clip(float x, float limit)
{ return x > limit ? limit : (x < -limit ? -limit : x); }
static int8_t sign(float x)
{ return x > 0.0f ? 1 : (x < 0.0f ? -1 : 0); }
static int running(const MotorControl *c, uint8_t i)
{
  return c->feedback.mode == MOTOR_SPEED ? c->feedback.motor[i].target_rpm != 0.0f
       : (c->feedback.mode == MOTOR_OPEN_LOOP && c->open_command[i] != 0);
}
static int any_running(const MotorControl *c)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (running(c, i)) return 1;
  return 0;
}
static void reset_pi(MotorControl *c, uint8_t i)
{
  MotorPI_Reset(&c->pi[i]);
  c->feedback.motor[i].integral = 0.0f;
  c->feedback.motor[i].pi_output = 0.0f;
  c->feedback.motor[i].previous_error = 0.0f;
  c->feedback.motor[i].integral_counts = 0.0f;
  c->feedback.motor[i].pi_output_counts = 0.0f;
  c->feedback.motor[i].previous_error_mps = 0.0f;
}
static void reset_axis(MotorControl *c, uint8_t i)
{
  MotorFeedback *f = &c->feedback.motor[i];
  f->target_rpm = f->ramp_rpm = f->integral = f->error_rpm = 0.0f;
  f->target_mps = f->ramp_mps = f->error_mps = 0.0f;
  f->pwm_reference_counts = 0.0f;
  reset_pi(c, i);
  f->pwm_permille = 0;
  f->reversing = 0;
  c->open_command[i] = 0;
  c->no_feedback_ms[i] = 0;
}
void MotorControl_Init(MotorControl *c, const uint16_t counts[MOTOR_COUNT])
{
  /* Raw sign for electrical positive was measured as {-1,+1,-1,+1}.
     After the B/D-only correction, A/D are electrical positive and B/C are
     negative, so feedback signs are {-1,-1,+1,+1}.
     Order: front-left, rear-left, rear-right, front-right. */
  static const int8_t encoder_sign[MOTOR_COUNT] = {-1, -1, 1, 1};
  memset(c, 0, sizeof(*c));
  c->display_alpha = 1.0f - powf(0.75f, MOTOR_PERIOD_S / MOTOR_REFERENCE_PERIOD_S);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    c->config[i] = (MotorConfig){MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI, MOTOR_DEFAULT_SLEW_RPM_S,
                               MOTOR_DEFAULT_OUTPUT_LIMIT, encoder_sign[i]};
    c->previous[i] = counts[i];
    c->feedback.motor[i].raw_count = counts[i];
  }
}
void MotorControl_Stop(MotorControl *c)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) reset_axis(c, i);
  c->feedback.mode = MOTOR_IDLE;
}
void MotorControl_ClearFaults(MotorControl *c)
{
  MotorControl_Stop(c);
  c->feedback.faults = c->feedback.fault_channels = 0;
}
static int valid_rpm(float rpm)
{ return isfinite(rpm) && fabsf(rpm) <= MOTOR_MAX_RPM; }
static void set_target(MotorControl *c, uint8_t i, float rpm)
{
  MotorFeedback *f = &c->feedback.motor[i];
  if (rpm == 0.0f) reset_axis(c, i);
  else {
    if (sign(rpm) != sign(f->target_rpm)) {
      reset_pi(c, i);
      c->started_ms[i] = c->feedback.time_ms;
      c->no_feedback_ms[i] = 0;
    }
    f->target_rpm = rpm;
    f->target_mps = rpm * MOTOR_MPS_PER_RPM;
  }
  c->updated_ms[i] = c->feedback.time_ms;
}
MotorResult MotorControl_SetTargets(MotorControl *c, const float rpm[MOTOR_COUNT])
{
  if (!rpm) return MOTOR_INVALID;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (!valid_rpm(rpm[i])) return MOTOR_INVALID;
  if (c->feedback.faults) return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_OPEN_LOOP && any_running(c)) return MOTOR_BUSY;
  c->feedback.mode = MOTOR_SPEED;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) set_target(c, i, rpm[i]);
  if (!any_running(c)) c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_SetTarget(MotorControl *c, uint8_t motor, float rpm)
{
  if (motor >= MOTOR_COUNT || !valid_rpm(rpm)) return MOTOR_INVALID;
  if (c->feedback.faults) return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_OPEN_LOOP && any_running(c)) return MOTOR_BUSY;
  c->feedback.mode = MOTOR_SPEED;
  set_target(c, motor, rpm);
  if (!any_running(c)) c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_SetOpen(MotorControl *c, uint8_t motor, int16_t duty)
{
  if (motor >= MOTOR_COUNT || duty > 1000 || duty < -1000) return MOTOR_INVALID;
  if (c->feedback.faults) return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_SPEED && any_running(c)) return MOTOR_BUSY;
  c->feedback.mode = MOTOR_OPEN_LOOP;
  if (sign((float)duty) != sign((float)c->open_command[motor])) {
    c->started_ms[motor] = c->feedback.time_ms;
    c->no_feedback_ms[motor] = 0;
  }
  reset_pi(c, motor);
  c->open_command[motor] = (int16_t)clip((float)duty, (float)c->config[motor].output_limit);
  c->updated_ms[motor] = c->feedback.time_ms;
  if (!duty) reset_axis(c, motor);
  if (!any_running(c)) c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_KeepAlive(MotorControl *c)
{
  if (c->feedback.faults) return MOTOR_FAULT;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (running(c, i)) c->updated_ms[i] = c->feedback.time_ms;
  return MOTOR_OK;
}
MotorResult MotorControl_Configure(MotorControl *c, uint8_t motor, const MotorConfig *p)
{
  if (motor >= MOTOR_COUNT || !p || !isfinite(p->kp) || !isfinite(p->ki) ||
      !isfinite(p->slew_rpm_s) || p->kp < 0.0f || p->kp > 1000.0f ||
      p->ki < 0.0f || p->ki > 10000.0f || p->slew_rpm_s <= 0.0f ||
      p->slew_rpm_s > 3900.0f || p->output_limit < 1 || p->output_limit > 1000 ||
      (p->encoder_sign != 1 && p->encoder_sign != -1)) return MOTOR_INVALID;
  if (running(c, motor) || c->feedback.motor[motor].pwm_permille) return MOTOR_BUSY;
  c->config[motor] = *p;
  memset(c->speed_history[motor], 0, sizeof c->speed_history[motor]);
  c->speed_sum[motor] = 0;
  c->speed_at[motor] = c->speed_used[motor] = 0;
  /* Counts remain continuous; changing sign affects future increments only. */
  reset_pi(c, motor);
  c->feedback.motor[motor].raw_rpm = c->feedback.motor[motor].filtered_rpm = 0.0f;
  c->feedback.motor[motor].raw_mps = c->feedback.motor[motor].filtered_mps = 0.0f;
  return MOTOR_OK;
}
void MotorControl_Tick(MotorControl *c, const uint16_t counts[MOTOR_COUNT])
{
  MotorSnapshot *s = &c->feedback;
  s->time_ms += MOTOR_PERIOD_MS;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    MotorFeedback *f = &s->motor[i];
    uint16_t change = (uint16_t)(counts[i] - c->previous[i]);
    int32_t delta = change < 0x8000U ? (int32_t)change : (int32_t)change - 65536;
    c->previous[i] = f->raw_count = counts[i];
    f->delta = delta * c->config[i].encoder_sign;
    f->total_count += f->delta;
    f->raw_rpm = (float)f->delta * (60.0f / (MOTOR_COUNTS_PER_REV * MOTOR_PERIOD_S));
    /* Fixed physical display time constant: preserve the former 0.25/10ms.
       PI gets a short count window, not the slower display filter. */
    f->filtered_rpm += c->display_alpha * (f->raw_rpm - f->filtered_rpm);
    c->speed_sum[i] += f->delta - c->speed_history[i][c->speed_at[i]];
    c->speed_history[i][c->speed_at[i]] = f->delta;
    c->speed_at[i] = (uint8_t)((c->speed_at[i] + 1U) % MOTOR_SPEED_WINDOW);
    if (c->speed_used[i] < MOTOR_SPEED_WINDOW) ++c->speed_used[i];
    f->control_rpm = (float)c->speed_sum[i] *
       (60.0f / (MOTOR_COUNTS_PER_REV * MOTOR_PERIOD_S * (float)c->speed_used[i]));
    f->raw_mps = f->raw_rpm * MOTOR_MPS_PER_RPM;
    f->filtered_mps = f->filtered_rpm * MOTOR_MPS_PER_RPM;
    if (running(c, i) && (uint32_t)(s->time_ms - c->updated_ms[i]) >= MOTOR_TIMEOUT_MS) {
      s->faults |= MOTOR_FAULT_TIMEOUT;
      s->fault_channels |= 1UL << i;
    }
  }
  if (s->faults) { MotorControl_Stop(c); return; }
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    MotorFeedback *f = &s->motor[i];
    const MotorConfig *p = &c->config[i];
    int16_t previous_pwm = f->pwm_permille;
    float output = 0.0f;
    if (!running(c, i)) { reset_axis(c, i); continue; }
    if (s->mode == MOTOR_SPEED) {
      float step = p->slew_rpm_s * MOTOR_PERIOD_S;
      f->ramp_rpm += clip(f->target_rpm - f->ramp_rpm, step);
      f->error_rpm = f->ramp_rpm - f->control_rpm;
      f->ramp_mps = f->ramp_rpm * MOTOR_MPS_PER_RPM;
      /* Ki remains editable in the manufacturer's per-10ms units. Scale it
         by dt, so increasing update frequency does not multiply integration. */
      f->error_mps = f->error_rpm * MOTOR_MPS_PER_RPM;
      output = MotorPI_UpdateDiscrete(&c->pi[i], f->error_mps, p->kp,
                    p->ki * (MOTOR_PERIOD_S / MOTOR_REFERENCE_PERIOD_S),
                    (float)p->output_limit * MOTOR_REFERENCE_PWM_PERIOD / 1000.0f);
      f->integral_counts = c->pi[i].integral;
      f->pi_output_counts = c->pi[i].output;
      f->previous_error_mps = c->pi[i].previous_error;
      output *= 1000.0f / MOTOR_REFERENCE_PWM_PERIOD;
      f->integral = c->pi[i].integral * (1000.0f / MOTOR_REFERENCE_PWM_PERIOD);
      f->pi_output = output;
      f->previous_error = c->pi[i].previous_error / MOTOR_MPS_PER_RPM;
    } else output = (float)c->open_command[i];
    {
      /* Round the unit conversion so a native saturated count value does not
         become one permille smaller due to floating-point truncation. */
      int16_t duty = (int16_t)lroundf(output);
      int8_t dir = sign((float)duty);
      if (dir && f->direction && dir != f->direction) {
        if (!f->reversing) {
          f->reversing = 1;
          c->blank_ms[i] = s->time_ms;
          reset_pi(c, i);
          c->no_feedback_ms[i] = 0;
        }
        if ((uint32_t)(s->time_ms - c->blank_ms[i]) < MOTOR_PERIOD_MS) duty = 0;
        else {
          f->direction = dir;
          f->reversing = 0;
          c->started_ms[i] = s->time_ms;
        }
      } else {
        f->reversing = 0;
        if (dir) f->direction = dir;
      }
      f->pwm_permille = duty;
      f->pwm_reference_counts = (float)duty * (MOTOR_REFERENCE_PWM_PERIOD / 1000.0f);
    }
    if ((s->mode == MOTOR_OPEN_LOOP || fabsf(f->target_rpm) >= 30.0f) &&
        (f->pwm_permille >= 200 || f->pwm_permille <= -200) &&
        (previous_pwm >= 200 || previous_pwm <= -200) &&
        (uint32_t)(s->time_ms - c->started_ms[i]) > MOTOR_GRACE_MS && !f->delta) {
      /* The sampled interval must be fully outside grace, and its preceding
         committed output must also meet the detection threshold. */
      c->no_feedback_ms[i] += MOTOR_PERIOD_MS;
      if (c->no_feedback_ms[i] >= MOTOR_NO_FEEDBACK_MS) {
        s->faults |= MOTOR_FAULT_NO_FEEDBACK;
        s->fault_channels |= 1UL << i;
      }
    } else c->no_feedback_ms[i] = 0;
  }
  /* All channels must be stopped before ANY hardware output is committed. */
  if (s->faults) MotorControl_Stop(c);
}
