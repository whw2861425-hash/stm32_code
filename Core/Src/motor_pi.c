#include "motor_pi.h"

static float limit(float value, float amplitude)
{
  return value > amplitude ? amplitude : (value < -amplitude ? -amplitude : value);
}

void MotorPI_Reset(MotorPIState *state)
{
  state->output = 0.0f;
  state->previous_error = 0.0f;
  state->integral = 0.0f;
}

float MotorPI_UpdateDiscrete(MotorPIState *state, float error, float kp, float ki_discrete,
                             float output_limit)
{
  /* 增量式 PI；参数在 app_config.h，Ki 已由调用方按实际周期换算。
     Manufacturer's recurrence:
       Pwm += Kp * (Bias - Last_bias) + Ki_discrete * Bias;
     Production error is m/s and output is reference PWM counts. Retain the
     floating-point accumulated PWM through the final hardware conversion. */
  float proportional_delta = kp * (error - state->previous_error);
  float integral_candidate = limit(state->integral + ki_discrete * error, output_limit);
  float integral_delta = integral_candidate - state->integral;
  float base = state->output + proportional_delta;
  float candidate = base + integral_delta;

  /* 抗积分饱和：仅抑制继续推向饱和方向的积分增量，误差历史仍更新。
     Preserve existing protection: do not add an integral increment pushing
     farther into saturation. Always retain the current error for the next
     proportional difference, including when PWM is clamped. */
  if ((candidate > output_limit && error > 0.0f) || (candidate < -output_limit && error < 0.0f)) {
    integral_delta = 0.0f;
  } else
    state->integral = integral_candidate;

  state->output = limit(base + integral_delta, output_limit);
  state->previous_error = error;
  return state->output;
}

float MotorPI_Update(MotorPIState *state, float error_rpm, float kp, float ki_per_second,
                     float period_s, float output_limit)
{
  return MotorPI_UpdateDiscrete(state, error_rpm, kp, ki_per_second * period_s, output_limit);
}
