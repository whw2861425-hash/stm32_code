#ifndef MOTOR_PI_H
#define MOTOR_PI_H

/* WHEELTEC balance.c Incremental_PI_A/B/C/D algorithm. Production uses
   m/s error and reference PWM counts. Caller converts reference Ki/10ms to dt. */
typedef struct {
  float output;
  float previous_error;
  float integral; /* Accepted integral increments, bounded diagnostic state. */
} MotorPIState;

void MotorPI_Reset(MotorPIState *state);
float MotorPI_UpdateDiscrete(MotorPIState *state, float error, float kp, float ki_discrete,
                             float output_limit);
/* Generic per-second helper retained for unit/regression tests. */
float MotorPI_Update(MotorPIState *state, float error_rpm, float kp, float ki_per_second,
                     float period_s, float output_limit);
#endif
