#ifndef MOTOR_TELEMETRY_H
#define MOTOR_TELEMETRY_H
#include <stdint.h>

#include "app_config.h"

#define MOTOR_TELEMETRY_CHANNELS 32U
#define MOTOR_TELEMETRY_MOTION_CHANNELS (MOTOR_TELEMETRY_CHANNELS + 4U)
#define MOTOR_TELEMETRY_POSE_CHANNELS (MOTOR_TELEMETRY_MOTION_CHANNELS + 5U)
/* 0=time(s); 1..24: A/B/C/D blocks of six floats, in this order:
   target_mps, ramp_mps, raw_mps, filtered_mps, pwm_reference_counts,
   integral_counts (default units=1). units=0 selects the previous RPM,
   permille mapping in the same slots. Switch only while stopped and start
   a new recording: the wire format has no units identifier.
   25=faults, 26=fault_channels, 27=mode, 28=voltage(V), 29=voltage_valid,
   30=manual test state, 31=five-second tuning state.
   With motion_enabled=1 (default), append 32..35: A/B/C/D signed cumulative
   encoder travel in metres, always metres regardless of units. Derived from
   the coherent 64-bit count snapshot; nominal wheel perimeter, not ground
   travel. Counts include coasting while stopped and reset only at boot.
   The wire values are float32; subtract two positions within the same boot. */
extern volatile uint8_t g_telemetry_enabled;        /* Default 1, data only. */
extern volatile uint8_t g_telemetry_units;          /* 1=native m/s/counts, 0=RPM/permille */
extern volatile uint8_t g_telemetry_motion_enabled; /* 1=wheel travel enabled;
                                                    pose flag selects 36/41.
                                                    0=legacy 32. Change only
                                                    stopped, new recording. */
/* With motion=1 and pose=1 (default), send 41 slots. Append 36=x(m), 37=y(m),
   38=yaw(rad), 39=pose sample time(s), 40=valid. Local frame since pose reset;
   encoder-only estimate, not a guaranteed ground position. Pose updates at
   100Hz in service; timestamp can precede motor fields by ~10ms. */
extern volatile uint8_t g_telemetry_pose_enabled;
extern volatile uint32_t g_telemetry_frames, g_telemetry_dropped, g_telemetry_errors;
/* Optional AutoDebug idle postcondition report. A host test explicitly commits
   request_seq only after its motor checks pass. Default equal seqs emit nothing;
   normal VOFA stays binary. Run this only in a separate diagnostic capture. */
extern volatile uint32_t g_autodebug_report_request_seq, g_autodebug_report_ack_seq;
extern volatile uint32_t g_autodebug_report_result; /* 0 idle checks pass, 1 fail */
void MotorTelemetry_Init(void);
void MotorTelemetry_Process(void); /* Serial task only; never sets/renews RPM. */
#endif
