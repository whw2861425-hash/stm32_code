#include "chassis_serial.h"
#include "motor_driver.h"
#include "motor_feedback.h"
#include "motor_tuning_example.h"
#include <math.h>
#include <string.h>
static uint8_t frame[CHASSIS_SERIAL_FRAME_CAPACITY];
static size_t used;
static uint32_t now, started, gap_seen, stop_seen;
enum { SERIAL_VELOCITY, SERIAL_RPM, SERIAL_CLEAR };
static uint8_t last_kind;
static uint8_t motion_allowed = 1;
static ChassisVelocity last_velocity;
static float last_rpm[MOTOR_COUNT];
volatile uint32_t g_chassis_rx_bytes, g_chassis_accepted, g_chassis_rejected;
volatile uint32_t g_chassis_rx_resets, g_chassis_partial_timeouts;
volatile uint32_t g_chassis_target_updates, g_chassis_renewals;
volatile uint8_t g_chassis_serial_active;
volatile uint8_t g_chassis_csv_enabled, g_chassis_odom_reset_request;
volatile ChassisResult g_chassis_last_result = CHASSIS_UNSUPPORTED;

void Chassis_SerialInit(void)
{
  motion_allowed = 1;
  g_chassis_csv_enabled = g_chassis_odom_reset_request = 0;
  used = 0;
  now = started = gap_seen = 0;
  stop_seen = g_motor_stop_generation;
  g_chassis_serial_active = 0;
  g_chassis_rx_bytes = g_chassis_accepted = g_chassis_rejected = 0;
  g_chassis_rx_resets = g_chassis_partial_timeouts = 0;
  g_chassis_target_updates = g_chassis_renewals = 0;
  g_chassis_last_result = CHASSIS_UNSUPPORTED;
}
void Chassis_SerialSetMotionAllowed(uint8_t allowed)
{
  motion_allowed = allowed;
}
void Chassis_SerialPoll(uint32_t now_ms, uint32_t rx_gap_epoch)
{
  MotorStatus s;
  now = now_ms;
  if (gap_seen != rx_gap_epoch) {
    gap_seen = rx_gap_epoch;
    used = 0;
    ++g_chassis_rx_resets;
  }
  if (used && (uint32_t)(now - started) >= CHASSIS_SERIAL_PARTIAL_TIMEOUT_MS) {
    used = 0;
    ++g_chassis_partial_timeouts;
    ++g_chassis_rejected;
    g_chassis_last_result = CHASSIS_INVALID;
  }
  if (stop_seen != g_motor_stop_generation) {
    stop_seen = g_motor_stop_generation;
    g_chassis_serial_active = 0;
    used = 0;
  }
  if (g_chassis_serial_active &&
      (Motor_GetStatus(&s) != MOTOR_OK || s.faults || s.mode != MOTOR_SPEED))
    g_chassis_serial_active = 0;
}
static ChassisResult available(MotorStatus *s)
{
  if (!motion_allowed)
    return CHASSIS_BUSY;
  if (Motor_GetStatus(s) != MOTOR_OK || s->faults)
    return CHASSIS_MOTOR_REJECTED;
  if (g_tuning_state == MOTOR_TUNING_RUNNING || (g_test_state >= 1 && g_test_state <= 3) ||
      (!g_chassis_serial_active && s->mode != MOTOR_IDLE))
    return CHASSIS_BUSY;
  return CHASSIS_OK;
}
static ChassisResult renew(void)
{
  if (Motor_KeepAlive() != MOTOR_OK)
    return CHASSIS_MOTOR_REJECTED;
  ++g_chassis_renewals;
  return CHASSIS_OK;
}
static void stop(void)
{
  Motor_StopAll();
  stop_seen = g_motor_stop_generation;
  g_chassis_serial_active = 0;
}
static ChassisResult apply(const ChassisVelocity *v)
{
  MotorStatus s;
  if (!isfinite(v->vx_mps) || !isfinite(v->vy_mps) || !isfinite(v->yaw_rad_s))
    return CHASSIS_INVALID;
  if (v->vx_mps == 0 && v->vy_mps == 0 && v->yaw_rad_s == 0) {
    stop();
    return CHASSIS_OK; /* Stop cancels diagnostic clients; faults remain latched. */
  }
  ChassisResult status = available(&s);
  if (status != CHASSIS_OK)
    return status;
  if (g_chassis_serial_active && s.mode == MOTOR_SPEED && last_kind == SERIAL_VELOCITY &&
      v->vx_mps == last_velocity.vx_mps && v->vy_mps == last_velocity.vy_mps &&
      v->yaw_rad_s == last_velocity.yaw_rad_s)
    return renew();
  ChassisResult result = Chassis_SetVelocity(v);
  if (result == CHASSIS_OK) {
    g_chassis_serial_active = 1;
    last_kind = SERIAL_VELOCITY;
    last_velocity = *v;
    ++g_chassis_target_updates;
  }
  return result;
}
static int checked_payload(const uint8_t *p, size_t n, size_t *end)
{
  if (n < 8 || p[n - 1] != '\n')
    return 0;
  size_t at = n - 1;
  if (p[at - 1] == '\r')
    --at;
  if (at < 7 || p[at - 5] != '*')
    return 0;
  *end = at - 5;
  uint16_t crc = 0;
  for (size_t i = at - 4; i < at; ++i) {
    uint8_t c = p[i];
    unsigned digit;
    if (c >= '0' && c <= '9')
      digit = c - '0';
    else if (c >= 'a' && c <= 'f')
      digit = c - 'a' + 10U;
    else if (c >= 'A' && c <= 'F')
      digit = c - 'A' + 10U;
    else
      return 0;
    crc = (uint16_t)((crc << 4) | digit);
  }
  return crc == Chassis_CRC16(p + 1, *end - 1);
}
static ChassisResult rpm_command(const uint8_t *p, size_t n, uint8_t *stopped)
{
  size_t end, at = 5;
  int sign = 1, number = 0;
  unsigned digits = 0;
  if (!checked_payload(p, n, &end) || end < 6 || p[2] != ',' || p[3] < '0' || p[3] > '4' ||
      p[4] != ',')
    return CHASSIS_INVALID;
  if (at < end && (p[at] == '-' || p[at] == '+')) {
    if (p[at] == '-')
      sign = -1;
    ++at;
  }
  while (at < end && p[at] >= '0' && p[at] <= '9') {
    if (++digits > 5)
      return CHASSIS_INVALID;
    number = number * 10 + p[at++] - '0';
  }
  if (!digits || at != end)
    return CHASSIS_INVALID;
  if (!number) {
    stop();
    *stopped = 1;
    return CHASSIS_OK;
  }
  MotorStatus s;
  ChassisResult result = available(&s);
  if (result != CHASSIS_OK)
    return result;
  float targets[MOTOR_COUNT] = {0};
  uint8_t channel = (uint8_t)(p[3] - '0');
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    if (channel == MOTOR_COUNT || channel == i)
      targets[i] = (float)(number * sign);
  if (g_chassis_serial_active && s.mode == MOTOR_SPEED && last_kind == SERIAL_RPM &&
      memcmp(targets, last_rpm, sizeof targets) == 0)
    return renew();
  if (Motor_SetTargetsRPM(targets) != MOTOR_OK)
    return CHASSIS_MOTOR_REJECTED;
  memcpy(last_rpm, targets, sizeof targets);
  last_kind = SERIAL_RPM;
  g_chassis_serial_active = 1;
  ++g_chassis_target_updates;
  return CHASSIS_OK;
}
static ChassisResult log_command(const uint8_t *p, size_t n)
{
  size_t end;
  if (!checked_payload(p, n, &end) || end != 6 || memcmp(p + 1, "LOG,", 4) != 0 ||
      (p[5] != '0' && p[5] != '1'))
    return CHASSIS_INVALID;
  g_chassis_csv_enabled = (uint8_t)(p[5] - '0');
  return CHASSIS_OK;
}
static ChassisResult odom_reset(const uint8_t *p, size_t n, uint8_t *stopped)
{
  size_t end;
  if (!checked_payload(p, n, &end) || end != 10 || memcmp(p + 1, "ODOMRESET", 9) != 0)
    return CHASSIS_INVALID;
  MotorSnapshot s;
  if (Motor_GetFeedback(&s) != MOTOR_OK)
    return CHASSIS_MOTOR_REJECTED;
  if (!MotorFeedback_IsStopped(&s, ODOM_RESET_MAX_RPM))
    return CHASSIS_BUSY;
  g_chassis_odom_reset_request = 1;
  *stopped = 1;
  return CHASSIS_OK;
}
static ChassisResult clear_command(const uint8_t *p, size_t n, uint8_t *stopped)
{
  size_t end;
  if (!checked_payload(p, n, &end) || end != 6 || memcmp(p + 1, "CLEAR", 5) != 0)
    return CHASSIS_INVALID;
  MotorSnapshot s;
  if (Motor_GetFeedback(&s) != MOTOR_OK)
    return CHASSIS_MOTOR_REJECTED;
  if (!MotorFeedback_IsStopped(&s, DIAGNOSTIC_IDLE_MAX_RPM))
    return CHASSIS_BUSY;
  Motor_ClearFaults();
  stop_seen = g_motor_stop_generation;
  g_chassis_serial_active = 0;
  *stopped = 1;
  return CHASSIS_OK;
}
void Chassis_ReceiveBytes(const uint8_t *p, size_t n)
{
  if (!p || !n)
    return;
  g_chassis_rx_bytes += (uint32_t)n;
  for (size_t i = 0; i < n; ++i) {
    uint8_t c = p[i];
    if (c == '$') {
      if (used) {
        ++g_chassis_rejected;
        g_chassis_last_result = CHASSIS_INVALID;
      }
      used = 0;
      started = now;
    } else if (!used)
      continue; /* Noise never forms a command. */
    if (used >= sizeof frame) {
      used = 0;
      ++g_chassis_rejected;
      g_chassis_last_result = CHASSIS_INVALID;
      continue;
    }
    frame[used++] = c;
    if (c == '\n') {
      ChassisVelocity v = {NAN, NAN, NAN};
      uint8_t stopped = 0;
      if (used > 1 && frame[1] == 'R')
        g_chassis_last_result = rpm_command(frame, used, &stopped);
      else if (used > 1 && frame[1] == 'L')
        g_chassis_last_result = log_command(frame, used);
      else if (used > 1 && frame[1] == 'O')
        g_chassis_last_result = odom_reset(frame, used, &stopped);
      else if (used > 1 && frame[1] == 'C')
        g_chassis_last_result = clear_command(frame, used, &stopped);
      else {
        g_chassis_last_result = Chassis_ParseBytes(frame, used, &v);
        if (g_chassis_last_result == CHASSIS_OK) {
          g_chassis_last_result = apply(&v);
          stopped = (uint8_t)(g_chassis_last_result == CHASSIS_OK && v.vx_mps == 0 &&
                              v.vy_mps == 0 && v.yaw_rad_s == 0);
        }
      }
      used = 0;
      if (g_chassis_last_result == CHASSIS_OK)
        ++g_chassis_accepted;
      else
        ++g_chassis_rejected;
      /* STOP has priority over trailing commands already copied in this batch.
         Service also flushes the unread ring on the stop-generation change. */
      if (stopped)
        return;
    }
  }
}
