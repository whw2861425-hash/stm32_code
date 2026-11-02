#ifndef MOTOR_TUNING_EXAMPLE_H
#define MOTOR_TUNING_EXAMPLE_H
#include <stdint.h>
#include "motor_control.h"
/* Service-task debug CLIENT; manual request only, bounded wheel/body test.
   Channels 0..3 select one wheel; MOTOR_TUNING_ALL selects all four at
   the same finite nonzero RPM, five seconds. No software speed cap.
   Default channel is A; never runs automatically at boot.
   While running in RPM mode, commit a new RPM for the SAME channel/mode by
   increasing request_seq. Zero stops; updates do not extend five seconds.
   Stop through g_motor_stop_request regardless of the active owner. */
enum { MOTOR_TUNING_ALL = MOTOR_COUNT };
enum { MOTOR_TUNING_RPM = 0, MOTOR_TUNING_BODY = 1 };
enum {
  MOTOR_TUNING_IDLE = 0,
  MOTOR_TUNING_RUNNING,
  MOTOR_TUNING_DONE,
  MOTOR_TUNING_CANCELLED,
  MOTOR_TUNING_FAULT,
  MOTOR_TUNING_REJECTED
};
extern volatile uint32_t g_tuning_request_seq, g_tuning_ack_seq, g_tuning_channel;
extern volatile uint32_t g_tuning_state;
extern volatile MotorResult g_tuning_result;
extern volatile float g_tuning_rpm;
/* Read-back values; write the request fields above, not these mirrors. */
extern volatile uint32_t g_tuning_applied_channel, g_tuning_applied_mode;
extern volatile uint32_t g_tuning_remaining_ms;
extern volatile float g_tuning_applied_rpm;
/* mode=0 preserves single/all wheel RPM; mode=1 selects an X-mecanum body
   velocity. Same manual sequence, five-second deadline and stop protections.
   Body inputs must be finite; conversion overflow is rejected. */
extern volatile uint32_t g_tuning_mode;
extern volatile float g_tuning_vx_mps, g_tuning_vy_mps, g_tuning_yaw_rad_s;
void MotorTuningExample_Process(void);
#endif
