#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H

#include "motor_control.h"
#include <math.h>

/* 统一静止判据：停止命令、实际 PWM 和两种速度估计必须同时满足。
 * 不在这里检查 faults：清故障流程也需要判断轮子是否已停止。
 * max_rpm 是调用方选择的容差；NaN/Inf 不得被误判为静止。 */
static inline int MotorFeedback_IsStopped(const MotorSnapshot *snapshot, float max_rpm)
{
  if (!snapshot || snapshot->mode != MOTOR_IDLE) return 0;
  for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
    const MotorFeedback *wheel = &snapshot->motor[i];
    if (wheel->target_rpm || wheel->pwm_permille ||
        !isfinite(wheel->control_rpm) || fabsf(wheel->control_rpm) > max_rpm ||
        !isfinite(wheel->filtered_rpm) || fabsf(wheel->filtered_rpm) > max_rpm)
      return 0;
  }
  return 1;
}

#endif
