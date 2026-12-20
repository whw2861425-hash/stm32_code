#include "motor_control.h"
#include <math.h>
#include <string.h>

static float clip(float x, float limit)
{
  return x > limit ? limit : (x < -limit ? -limit : x);
}
static int8_t sign(float x)
{
  return x > 0.0f ? 1 : (x < 0.0f ? -1 : 0);
}
static float creep_weight(float speed)
{
  if (speed <= MOTOR_CREEP_FULL_RPM)
    return 1.0f;
  return (MOTOR_CREEP_END_RPM - speed) / (MOTOR_CREEP_END_RPM - MOTOR_CREEP_FULL_RPM);
}
static float speed_loop_ki(float base_ki, float target_rpm)
{
  float speed = fabsf(target_rpm);
  if (speed >= MOTOR_LOW_SPEED_KI_END_RPM || MOTOR_LOW_SPEED_KI_MULTIPLIER == 1.0f)
    return base_ki;
  /* 按命令调度，避免编码器瞬时波动切换增益，也避免高速指令起步时误用低速增益。 */
  float weight = (MOTOR_LOW_SPEED_KI_END_RPM - speed) /
                 (MOTOR_LOW_SPEED_KI_END_RPM - MOTOR_LOW_SPEED_KI_FULL_RPM);
  if (weight > 1.0f)
    weight = 1.0f;
  float ki = base_ki * (1.0f + weight * (MOTOR_LOW_SPEED_KI_MULTIPLIER - 1.0f));
  if (speed < MOTOR_CREEP_END_RPM)
    ki += base_ki * (MOTOR_CREEP_KI_MULTIPLIER - MOTOR_LOW_SPEED_KI_MULTIPLIER) * creep_weight(speed);
  return ki > MOTOR_CONFIG_KI_MAX ? MOTOR_CONFIG_KI_MAX : ki;
}
static int running(const MotorControl *c, uint8_t i)
{
  return c->feedback.mode == MOTOR_SPEED
             ? c->feedback.motor[i].target_rpm != 0.0f
             : (c->feedback.mode == MOTOR_OPEN_LOOP && c->open_command[i] != 0);
}
static int any_running(const MotorControl *c)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (running(c, i))
      return 1;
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
  c->launch_pending[i] = 0;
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
  /* FL, RL, RR, FR. Calibration follows each motor and its encoder together. */
  static const int8_t encoder_sign[MOTOR_COUNT] = {MOTOR_ENCODER_SIGN_A, MOTOR_ENCODER_SIGN_B,
                                                   MOTOR_ENCODER_SIGN_C, MOTOR_ENCODER_SIGN_D};
  memset(c, 0, sizeof(*c));
  c->display_alpha =
      1.0f - powf(MOTOR_DISPLAY_FILTER_RETAIN, MOTOR_PERIOD_S / MOTOR_REFERENCE_PERIOD_S);
  c->period_s = MOTOR_PERIOD_S;
  c->mps_per_rpm = MOTOR_MPS_PER_RPM;
  c->ki_period_scale = MOTOR_PERIOD_S / MOTOR_REFERENCE_PERIOD_S;
  c->reference_counts_per_permille = MOTOR_REFERENCE_PWM_PERIOD / (float)MOTOR_PWM_FULL_SCALE;
  c->permille_per_reference_count = (float)MOTOR_PWM_FULL_SCALE / MOTOR_REFERENCE_PWM_PERIOD;
  for (uint8_t n = 1; n <= MOTOR_SPEED_WINDOW; ++n)
    c->speed_scale[n - 1U] = 60.0f / (MOTOR_COUNTS_PER_REV * MOTOR_PERIOD_S * (float)n);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    c->config[i] = (MotorConfig){MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI, MOTOR_DEFAULT_SLEW_RPM_S,
                                 MOTOR_DEFAULT_OUTPUT_LIMIT, encoder_sign[i]};
    c->previous[i] = counts[i];
    c->feedback.motor[i].raw_count = counts[i];
  }
}
void MotorControl_Stop(MotorControl *c)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    reset_axis(c, i);
  c->feedback.mode = MOTOR_IDLE;
}
void MotorControl_ClearFaults(MotorControl *c)
{
  MotorControl_Stop(c);
  c->feedback.faults = c->feedback.fault_channels = 0;
}
static int valid_rpm(float rpm)
{
  return isfinite(rpm);
}
static void set_target(MotorControl *c, uint8_t i, float rpm)
{
  MotorFeedback *f = &c->feedback.motor[i];
  if (rpm == 0.0f)
    reset_axis(c, i);
  else {
    if (sign(rpm) != sign(f->target_rpm)) {
      c->launch_pending[i] = (f->target_rpm == 0.0f);
      reset_pi(c, i);
      c->started_ms[i] = c->feedback.time_ms;
      c->no_feedback_ms[i] = 0;
    }
    f->target_rpm = rpm;
    f->target_mps = rpm * c->mps_per_rpm;
  }
  c->updated_ms[i] = c->feedback.time_ms;
}
MotorResult MotorControl_SetTargets(MotorControl *c, const float rpm[MOTOR_COUNT])
{
  if (!rpm)
    return MOTOR_INVALID;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (!valid_rpm(rpm[i]))
      return MOTOR_INVALID;
  if (c->feedback.faults)
    return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_OPEN_LOOP && any_running(c))
    return MOTOR_BUSY;
  c->feedback.mode = MOTOR_SPEED;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    set_target(c, i, rpm[i]);
  if (!any_running(c))
    c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_SetTarget(MotorControl *c, uint8_t motor, float rpm)
{
  if (motor >= MOTOR_COUNT || !valid_rpm(rpm))
    return MOTOR_INVALID;
  if (c->feedback.faults)
    return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_OPEN_LOOP && any_running(c))
    return MOTOR_BUSY;
  c->feedback.mode = MOTOR_SPEED;
  set_target(c, motor, rpm);
  if (!any_running(c))
    c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_SetOpen(MotorControl *c, uint8_t motor, int16_t duty)
{
  if (motor >= MOTOR_COUNT || duty > MOTOR_PWM_FULL_SCALE || duty < -MOTOR_PWM_FULL_SCALE)
    return MOTOR_INVALID;
  if (c->feedback.faults)
    return MOTOR_FAULT;
  if (c->feedback.mode == MOTOR_SPEED && any_running(c))
    return MOTOR_BUSY;
  c->feedback.mode = MOTOR_OPEN_LOOP;
  if (sign((float)duty) != sign((float)c->open_command[motor])) {
    c->started_ms[motor] = c->feedback.time_ms;
    c->no_feedback_ms[motor] = 0;
  }
  reset_pi(c, motor);
  c->open_command[motor] = (int16_t)clip((float)duty, (float)c->config[motor].output_limit);
  c->updated_ms[motor] = c->feedback.time_ms;
  if (!duty)
    reset_axis(c, motor);
  if (!any_running(c))
    c->feedback.mode = MOTOR_IDLE;
  return MOTOR_OK;
}
MotorResult MotorControl_KeepAlive(MotorControl *c)
{
  if (c->feedback.faults)
    return MOTOR_FAULT;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (running(c, i))
      c->updated_ms[i] = c->feedback.time_ms;
  return MOTOR_OK;
}
MotorResult MotorControl_Configure(MotorControl *c, uint8_t motor, const MotorConfig *p)
{
  if (motor >= MOTOR_COUNT || !p || !isfinite(p->kp) || !isfinite(p->ki) ||
      !isfinite(p->slew_rpm_s) || p->kp < 0.0f || p->kp > MOTOR_CONFIG_KP_MAX || p->ki < 0.0f ||
      p->ki > MOTOR_CONFIG_KI_MAX || p->slew_rpm_s <= 0.0f ||
      p->slew_rpm_s > MOTOR_CONFIG_SLEW_MAX_RPM_S || p->output_limit < 1 ||
      p->output_limit > MOTOR_PWM_FULL_SCALE || (p->encoder_sign != 1 && p->encoder_sign != -1))
    return MOTOR_INVALID;
  if (running(c, motor) || c->feedback.motor[motor].pwm_permille)
    return MOTOR_BUSY;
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
    f->raw_rpm = (float)f->delta * c->speed_scale[0];
    /* Fixed physical display time constant: preserve the former 0.25/10ms.
       PI gets a short count window, not the slower display filter. */
    f->filtered_rpm += c->display_alpha * (f->raw_rpm - f->filtered_rpm);
    c->speed_sum[i] += f->delta - c->speed_history[i][c->speed_at[i]];
    c->speed_history[i][c->speed_at[i]] = f->delta;
    c->speed_at[i] = (uint8_t)((c->speed_at[i] + 1U) % MOTOR_SPEED_WINDOW);
    if (c->speed_used[i] < MOTOR_SPEED_WINDOW)
      ++c->speed_used[i];
    f->control_rpm = (float)c->speed_sum[i] * c->speed_scale[c->speed_used[i] - 1U];
    f->raw_mps = f->raw_rpm * c->mps_per_rpm;
    f->filtered_mps = f->filtered_rpm * c->mps_per_rpm;
    if (running(c, i) && (uint32_t)(s->time_ms - c->updated_ms[i]) >= MOTOR_TIMEOUT_MS) {
      s->faults |= MOTOR_FAULT_TIMEOUT;
      s->fault_channels |= 1UL << i;
    }
  }
  if (s->faults) {
    MotorControl_Stop(c);
    return;
  }
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    MotorFeedback *f = &s->motor[i];
    const MotorConfig *p = &c->config[i];
    int16_t previous_pwm = f->pwm_permille;
    float output = 0.0f;
    float launch = 0.0f;
    /* Init, zero commands, stop and faults already reset inactive axes.
       Keep sampling counts above, without rewriting the same PI state at 1kHz. */
    if (!running(c, i))
      continue;
    if (s->mode == MOTOR_SPEED) {
      /* Only a fresh zero-to-motion command can arm launch.
         A full quiet speed window prevents preload on a rolling restart. */
      if (MOTOR_LAUNCH_PERMILLE && c->launch_pending[i] && !previous_pwm &&
          p->ki > 0.0f && fabsf(f->target_rpm) < MOTOR_CREEP_END_RPM &&
          c->speed_used[i] == MOTOR_SPEED_WINDOW && c->speed_sum[i] == 0) {
        float speed = fabsf(f->target_rpm);
        for (unsigned k = 0; k < MOTOR_SPEED_WINDOW; ++k)
          if (c->speed_history[i][k])
            speed = 0.0f;
        float weight = speed < MOTOR_LAUNCH_RAMP_RPM ? speed / MOTOR_LAUNCH_RAMP_RPM
                                                      : creep_weight(speed);
        launch = clip(sign(f->target_rpm) * (float)MOTOR_LAUNCH_PERMILLE * weight,
                      (float)p->output_limit) * c->reference_counts_per_permille;
        c->pi[i].integral = c->pi[i].output = launch;
      }
      c->launch_pending[i] = 0;
      float step = p->slew_rpm_s * c->period_s;
      f->ramp_rpm += clip(f->target_rpm - f->ramp_rpm, step);
      f->error_rpm = f->ramp_rpm - f->control_rpm;
      f->ramp_mps = f->ramp_rpm * c->mps_per_rpm;
      /* The base Ki is in per-10ms units. Apply the speed schedule before
         scaling by dt; the accumulated PI state remains continuous. */
      f->error_mps = f->error_rpm * c->mps_per_rpm;
      float ki = speed_loop_ki(p->ki, f->target_rpm);
      output = MotorPI_UpdateDiscrete(&c->pi[i], f->error_mps, p->kp, ki * c->ki_period_scale,
                                      /* Keep multiply-then-divide rounding for the editable limit. */
                                      (float)p->output_limit * MOTOR_REFERENCE_PWM_PERIOD /
                                          (float)MOTOR_PWM_FULL_SCALE);
      f->integral_counts = c->pi[i].integral;
      f->pi_output_counts = c->pi[i].output;
      f->previous_error_mps = c->pi[i].previous_error;
      output *= c->permille_per_reference_count;
      f->integral = c->pi[i].integral * c->permille_per_reference_count;
      f->pi_output = output;
      f->previous_error = c->pi[i].previous_error / c->mps_per_rpm;
    } else
      output = (float)c->open_command[i];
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
          /* Retain only a fresh launch across the mandatory blank tick. */
          c->pi[i].integral = c->pi[i].output = launch;
          c->no_feedback_ms[i] = 0;
        }
        if ((uint32_t)(s->time_ms - c->blank_ms[i]) < MOTOR_PERIOD_MS)
          duty = 0;
        else {
          f->direction = dir;
          f->reversing = 0;
          c->started_ms[i] = s->time_ms;
        }
      } else {
        f->reversing = 0;
        if (dir)
          f->direction = dir;
      }
      f->pwm_permille = duty;
      f->pwm_reference_counts = (float)duty * c->reference_counts_per_permille;
    }
    /* Any active target needs encoder feedback once output reaches 20%.
       A <30 RPM target must not bypass this check and wind up to full PWM. */
    if ((f->pwm_permille >= MOTOR_NO_FEEDBACK_DUTY || f->pwm_permille <= -MOTOR_NO_FEEDBACK_DUTY) &&
        (previous_pwm >= MOTOR_NO_FEEDBACK_DUTY || previous_pwm <= -MOTOR_NO_FEEDBACK_DUTY) &&
        (uint32_t)(s->time_ms - c->started_ms[i]) > MOTOR_GRACE_MS && !f->delta) {
      /* The sampled interval must be fully outside grace, and its preceding
         committed output must also meet the detection threshold. */
      c->no_feedback_ms[i] += MOTOR_PERIOD_MS;
      if (c->no_feedback_ms[i] >= MOTOR_NO_FEEDBACK_MS) {
        s->faults |= MOTOR_FAULT_NO_FEEDBACK;
        s->fault_channels |= 1UL << i;
      }
    } else
      c->no_feedback_ms[i] = 0;
  }
  /* All channels must be stopped before ANY hardware output is committed. */
  if (s->faults)
    MotorControl_Stop(c);
}
