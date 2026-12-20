#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <stdint.h>
#include "motor_pi.h"

#include "app_config.h"

typedef enum { MOTOR_OK = 0, MOTOR_INVALID, MOTOR_BUSY, MOTOR_FAULT } MotorResult;
typedef enum { MOTOR_IDLE = 0, MOTOR_SPEED, MOTOR_OPEN_LOOP } MotorMode;
enum { MOTOR_FAULT_TIMEOUT = 1U, MOTOR_FAULT_NO_FEEDBACK = 2U, MOTOR_FAULT_TIMING = 4U };
typedef struct {
  float kp; /* reference PWM counts / (m/s) */
  float ki; /* base reference PWM counts / (m/s) per 10 ms, before speed scheduling */
  float slew_rpm_s;
  int16_t output_limit; /* 1..1000 permille */
  int8_t encoder_sign;  /* raw -> physical forward; see MOTOR_ENCODER_SIGN_A..D */
} MotorConfig;
typedef struct {
  uint16_t raw_count;
  int32_t delta;
  int64_t total_count;
  float target_rpm, ramp_rpm, raw_rpm, filtered_rpm, error_rpm;
  float control_rpm; /* trailing <=5 ms count estimate used by PI */
  float target_mps, ramp_mps, raw_mps, filtered_mps, error_mps;
  float integral_counts, pi_output_counts, previous_error_mps;
  float pwm_reference_counts; /* actual committed duty in reference units */
  float integral;             /* legacy display: accepted increments, permille */
  float pi_output;            /* floating-point accumulated PI PWM, permille */
  float previous_error;       /* PI history, RPM; cleared on stop/reversal */
  int16_t pwm_permille;       /* committed logical duty: + chassis forward */
  int8_t direction;
  uint8_t reversing;
} MotorFeedback;
typedef struct {
  MotorFeedback motor[MOTOR_COUNT];
  uint32_t time_ms, faults, fault_channels;
  MotorMode mode;
} MotorSnapshot;

/* Coherent status-only view for command arbitration; no wheel data copy. */
typedef struct {
  uint32_t time_ms, faults, fault_channels;
  MotorMode mode;
} MotorStatus;
typedef struct {
  MotorConfig config[MOTOR_COUNT];
  float display_alpha;
  float speed_scale[MOTOR_SPEED_WINDOW]; /* Init-only conversion for each window size. */
  /* Constant unit conversions, computed once with the original expressions.
     Full FP mode otherwise evaluates constant divisions inside the 1kHz loop. */
  float period_s, mps_per_rpm, ki_period_scale;
  float reference_counts_per_permille, permille_per_reference_count;
  MotorSnapshot feedback;
  MotorPIState pi[MOTOR_COUNT];
  int16_t open_command[MOTOR_COUNT];
  uint32_t updated_ms[MOTOR_COUNT], started_ms[MOTOR_COUNT];
  uint32_t blank_ms[MOTOR_COUNT], no_feedback_ms[MOTOR_COUNT];
  uint16_t previous[MOTOR_COUNT];
  int32_t speed_history[MOTOR_COUNT][MOTOR_SPEED_WINDOW];
  int32_t speed_sum[MOTOR_COUNT];
  uint8_t speed_at[MOTOR_COUNT], speed_used[MOTOR_COUNT];
  uint8_t launch_pending[MOTOR_COUNT];
} MotorControl;

void MotorControl_Init(MotorControl *c, const uint16_t counts[MOTOR_COUNT]);
MotorResult MotorControl_SetTargets(MotorControl *c, const float rpm[MOTOR_COUNT]);
MotorResult MotorControl_SetTarget(MotorControl *c, uint8_t motor, float rpm);
MotorResult MotorControl_SetOpen(MotorControl *c, uint8_t motor, int16_t duty);
MotorResult MotorControl_KeepAlive(MotorControl *c);
MotorResult MotorControl_Configure(MotorControl *c, uint8_t motor, const MotorConfig *config);
void MotorControl_Stop(MotorControl *c);
void MotorControl_ClearFaults(MotorControl *c);
/* Exactly one call per MOTOR_PERIOD_MS; no HAL or blocking communication. */
void MotorControl_Tick(MotorControl *c, const uint16_t counts[MOTOR_COUNT]);
#endif
