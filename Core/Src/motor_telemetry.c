#include "motor_telemetry.h"
#include "motor_driver.h"
#include "motor_feedback.h"
#include "motor_tuning_example.h"
#include "chassis_command.h"
#include "vofa.h"
#include "debug_uart.h"
#include "chassis_serial.h"
#include <string.h>
#ifdef UART_HOST_TEST
#include "mock_uart_hal.h"
#else
#include "voltage_monitor.h"
#endif

volatile uint8_t g_telemetry_enabled = TELEMETRY_ENABLE;
volatile uint8_t g_telemetry_units = TELEMETRY_NATIVE_UNITS;
volatile uint8_t g_telemetry_motion_enabled = TELEMETRY_MOTION_ENABLE;
volatile uint8_t g_telemetry_pose_enabled = TELEMETRY_POSE_ENABLE;
volatile uint32_t g_telemetry_frames, g_telemetry_dropped, g_telemetry_errors;
volatile uint32_t g_autodebug_report_request_seq, g_autodebug_report_ack_seq;
volatile uint32_t g_autodebug_report_result;
static uint32_t last_ms;
_Static_assert(MOTOR_TELEMETRY_POSE_CHANNELS <= VOFA_MAX_CHANNELS,
               "Telemetry channel count exceeds VOFA capacity");

void MotorTelemetry_Init(void)
{
  last_ms = HAL_GetTick();
}

void MotorTelemetry_Process(void)
{
  uint32_t now = HAL_GetTick(), key, voltage_mv, voltage_ms;
  uint8_t voltage_valid, native_units, motion_enabled, pose_enabled;
  float values[MOTOR_TELEMETRY_POSE_CHANNELS];
  MotorSnapshot s;
  ChassisPose pose;
  HAL_StatusTypeDef result;
  UART2_Process();
  if (g_chassis_csv_enabled)
    return;
  if ((uint32_t)(now - last_ms) < MOTOR_TELEMETRY_PERIOD_MS)
    return;
  last_ms = now; /* Skip old periods, never burst a backlog of stale samples. */
  if (!g_telemetry_enabled && g_autodebug_report_request_seq == g_autodebug_report_ack_seq)
    return;
  if (Motor_GetFeedback(&s) != MOTOR_OK) {
    ++g_telemetry_errors;
    return;
  }
  if (g_autodebug_report_request_seq != g_autodebug_report_ack_seq) {
    uint32_t seq = g_autodebug_report_request_seq;
    uint8_t healthy = (uint8_t)(!s.faults && s.time_ms >= DIAGNOSTIC_IDLE_MIN_MS &&
                                MotorFeedback_IsStopped(&s, DIAGNOSTIC_IDLE_MAX_RPM));
    const char *line =
        healthy ? "\r\n[ALL TESTS PASSED] host control suite; firmware idle checks OK\r\n"
                : "\r\n[TEST FAILED] firmware idle/fault/output checks\r\n";
    if (UART2_SendAsync((const uint8_t *)line, (uint16_t)strlen(line)) == HAL_OK) {
      g_autodebug_report_result = healthy ? 0U : 1U;
      g_autodebug_report_ack_seq = seq;
    }
    return;
  }
  key = __get_PRIMASK();
  __disable_irq();
  voltage_mv = g_d24a_voltage_filtered_mv;
  voltage_ms = g_d24a_voltage_last_sample_ms;
  voltage_valid = g_d24a_voltage_valid;
  pose = g_chassis_pose;
  __set_PRIMASK(key);
  /* now was read before the snapshot; recompute after the ADC snapshot so a
     newer conversion cannot look stale due to unsigned subtraction. */
  voltage_valid =
      (uint8_t)(voltage_valid && (uint32_t)(HAL_GetTick() - voltage_ms) <= VOLTAGE_STALE_MS);
  values[0] = (float)s.time_ms / 1000.0f;
  native_units = g_telemetry_units;
  motion_enabled = g_telemetry_motion_enabled;
  pose_enabled = (uint8_t)(motion_enabled && g_telemetry_pose_enabled);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    uint8_t at = (uint8_t)(1U + 6U * i);
    values[at] = native_units ? s.motor[i].target_mps : s.motor[i].target_rpm;
    values[at + 1U] = native_units ? s.motor[i].ramp_mps : s.motor[i].ramp_rpm;
    values[at + 2U] = native_units ? s.motor[i].raw_mps : s.motor[i].raw_rpm;
    values[at + 3U] = native_units ? s.motor[i].filtered_mps : s.motor[i].filtered_rpm;
    values[at + 4U] =
        native_units ? s.motor[i].pwm_reference_counts : (float)s.motor[i].pwm_permille;
    values[at + 5U] = native_units ? s.motor[i].integral_counts : s.motor[i].integral;
    if (motion_enabled) {
      /* Scale before converting to float32: do not truncate the 64-bit
         signed count or integrate decimated/display-filtered speed. */
      values[MOTOR_TELEMETRY_CHANNELS + i] =
          (float)((double)s.motor[i].total_count * (double)MOTOR_WHEEL_PERIMETER_M /
                  (double)MOTOR_COUNTS_PER_REV);
    }
  }
  values[25] = (float)s.faults;
  values[26] = (float)s.fault_channels;
  values[27] = (float)s.mode;
  values[28] = voltage_valid ? (float)voltage_mv / 1000.0f : 0.0f;
  values[29] = (float)voltage_valid;
  values[30] = (float)g_test_state;
  values[31] = (float)g_tuning_state;
  if (pose_enabled) {
    values[36] = (float)pose.x_m;
    values[37] = (float)pose.y_m;
    values[38] = (float)pose.yaw_rad;
    values[39] = (float)pose.time_ms / 1000.0f;
    values[40] = (float)(pose.valid && (uint32_t)(s.time_ms - pose.time_ms) <= ODOM_STALE_MS);
  }
  result = Vofa_JustFloat(values, pose_enabled     ? MOTOR_TELEMETRY_POSE_CHANNELS
                                  : motion_enabled ? MOTOR_TELEMETRY_MOTION_CHANNELS
                                                   : MOTOR_TELEMETRY_CHANNELS);
  if (result == HAL_OK)
    ++g_telemetry_frames;
  else if (result == HAL_BUSY)
    ++g_telemetry_dropped;
  else
    ++g_telemetry_errors;
}
