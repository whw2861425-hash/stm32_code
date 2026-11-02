#include "chassis_command.h"
#include "motor_driver.h"
#include <math.h>
#include <limits.h>
#include <string.h>
/* ARM weak hooks can be overridden by a later protocol/geometry module.
   Host hook tests omit these definitions (COFF weak symbols differ from ELF). */
#if defined(__arm__) || defined(__thumb__)
#define CHASSIS_WEAK __attribute__((weak))
#else
#define CHASSIS_WEAK
#endif
#ifndef CHASSIS_TEST_HOOKS
CHASSIS_WEAK ChassisResult Chassis_MapWheels(const ChassisVelocity *v, float wheel_mps[4])
{
  if (!v || !wheel_mps || !isfinite(v->vx_mps) || !isfinite(v->vy_mps) || !isfinite(v->yaw_rad_s))
    return CHASSIS_INVALID;
  float turn = CHASSIS_YAW_LEVER_M * v->yaw_rad_s;
  /* Physical connector order: A rear-left, B rear-right, C front-right, D front-left. */
  float candidate[4] = {v->vx_mps + v->vy_mps - turn, v->vx_mps - v->vy_mps + turn,
                        v->vx_mps + v->vy_mps + turn, v->vx_mps - v->vy_mps - turn};
  for (unsigned i = 0; i < 4; ++i)
    if (!isfinite(candidate[i]))
      return CHASSIS_INVALID;
  memcpy(wheel_mps, candidate, sizeof candidate);
  return CHASSIS_OK;
}
CHASSIS_WEAK ChassisResult Chassis_ParseBytes(const uint8_t *p, size_t n, ChassisVelocity *v)
{
  size_t end, star, at;
  uint16_t crc = 0;
  int32_t values[3];
  if (!p || !v || n < 8 || n > CHASSIS_SERIAL_FRAME_CAPACITY || p[0] != '$' || p[n - 1] != '\n')
    return CHASSIS_INVALID;
  end = n - 1;
  if (p[end - 1] == '\r')
    --end;
  if (end < 7)
    return CHASSIS_INVALID;
  star = end - 5;
  if (p[star] != '*')
    return CHASSIS_INVALID;
  for (size_t i = star + 1; i < end; ++i) {
    uint8_t c = p[i];
    unsigned digit;
    if (c >= '0' && c <= '9')
      digit = c - '0';
    else if (c >= 'A' && c <= 'F')
      digit = c - 'A' + 10U;
    else if (c >= 'a' && c <= 'f')
      digit = c - 'a' + 10U;
    else
      return CHASSIS_INVALID;
    crc = (uint16_t)((crc << 4) | digit);
  }
  if (crc != Chassis_CRC16(p + 1, star - 1))
    return CHASSIS_INVALID;
  if (star == 5 && memcmp(p + 1, "STOP", 4) == 0) {
    *v = (ChassisVelocity){0, 0, 0};
    return CHASSIS_OK;
  }
  if (star < 7 || p[1] != 'V' || p[2] != ',')
    return CHASSIS_INVALID;
  at = 3;
  for (unsigned field = 0; field < 3; ++field) {
    int sign = 1;
    unsigned digits = 0;
    int32_t number = 0;
    if (at < star && (p[at] == '-' || p[at] == '+')) {
      if (p[at] == '-')
        sign = -1;
      ++at;
    }
    while (at < star && p[at] >= '0' && p[at] <= '9') {
      if (++digits > 5)
        return CHASSIS_INVALID;
      number = number * 10 + (p[at++] - '0');
      if (number > 32767)
        return CHASSIS_INVALID;
    }
    if (!digits)
      return CHASSIS_INVALID;
    values[field] = sign * number;
    if (field < 2 && (at >= star || p[at++] != ','))
      return CHASSIS_INVALID;
  }
  if (at != star)
    return CHASSIS_INVALID;
  *v = (ChassisVelocity){values[0] / 1000.0f, values[1] / 1000.0f, values[2] / 1000.0f};
  return CHASSIS_OK;
}
#endif
uint16_t Chassis_CRC16(const uint8_t *p, size_t n)
{
  uint16_t crc = 0xffffU;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)((uint16_t)p[i] << 8);
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (uint16_t)((crc & 0x8000U) ? ((uint32_t)crc << 1) ^ 0x1021U : (uint32_t)crc << 1);
  }
  return crc;
}
ChassisResult Chassis_SetVelocity(const ChassisVelocity *v)
{
  float wheels[4] = {NAN, NAN, NAN, NAN};
  ChassisResult result;
  if (!v || !isfinite(v->vx_mps) || !isfinite(v->vy_mps) || !isfinite(v->yaw_rad_s))
    return CHASSIS_INVALID;
  result = Chassis_MapWheels(v, wheels);
  if (result != CHASSIS_OK)
    return result;
  for (unsigned i = 0; i < 4; ++i)
    if (!isfinite(wheels[i]))
      return CHASSIS_INVALID;
  return Motor_SetTargetsMPS(wheels) == MOTOR_OK ? CHASSIS_OK : CHASSIS_MOTOR_REJECTED;
}

static const double chassis_pi = 3.14159265358979323846;
void Chassis_OdometryInit(ChassisOdometry *state)
{
  if (state)
    memset(state, 0, sizeof(*state));
}

ChassisResult Chassis_OdometryReset(ChassisOdometry *state, const MotorSnapshot *s, double x_m,
                                    double y_m, double yaw_rad)
{
  if (!state || !s || !isfinite(x_m) || !isfinite(y_m) || !isfinite(yaw_rad))
    return CHASSIS_INVALID;
  state->pose = (ChassisPose){x_m, y_m, remainder(yaw_rad, 2.0 * chassis_pi), s->time_ms, 1};
  for (unsigned i = 0; i < 4; ++i)
    state->previous_count[i] = s->motor[i].total_count;
  state->initialized = 1;
  return CHASSIS_OK;
}

ChassisResult Chassis_OdometryUpdate(ChassisOdometry *state, const MotorSnapshot *s)
{
  double d[4], dx, dy, angle, a, b, x_step, y_step, sine, cosine;
  ChassisPose next;
  if (!state || !s)
    return CHASSIS_INVALID;
  if (!state->initialized)
    return Chassis_OdometryReset(state, s, 0, 0, 0);
  if (!state->pose.valid)
    return CHASSIS_INVALID; /* Explicit reset required. */
  uint32_t elapsed = s->time_ms - state->pose.time_ms;
  if (elapsed > INT32_MAX)
    goto invalid; /* Reset/backward time; uint32 wrap is OK. */
  for (unsigned i = 0; i < 4; ++i) {
    int64_t previous = state->previous_count[i], current = s->motor[i].total_count;
    if ((!elapsed && current != previous) || (previous > 0 && current < INT64_MIN + previous) ||
        (previous < 0 && current > INT64_MAX + previous))
      goto invalid;
    /* Subtract as int64 BEFORE float conversion, retaining small increments
       even when the absolute cumulative count exceeds 2^53. */
    d[i] = (double)(current - previous) * (double)MOTOR_WHEEL_PERIMETER_M /
           (double)MOTOR_COUNTS_PER_REV;
  }
  dx = (d[0] + d[1] + d[2] + d[3]) * 0.25;
  dy = (d[0] - d[1] + d[2] - d[3]) * 0.25;
  angle = (-d[0] + d[1] + d[2] - d[3]) / (4.0 * (double)CHASSIS_YAW_LEVER_M);
  if (fabs(angle) < ODOM_SMALL_ANGLE_RAD) {
    double square = angle * angle;
    a = 1.0 - square / 6.0;
    b = angle * 0.5 - angle * square / 24.0;
  } else {
    a = sin(angle) / angle;
    b = (1.0 - cos(angle)) / angle;
  }
  x_step = a * dx - b * dy;
  y_step = b * dx + a * dy;
  sine = sin(state->pose.yaw_rad);
  cosine = cos(state->pose.yaw_rad);
  next = state->pose;
  next.x_m += cosine * x_step - sine * y_step;
  next.y_m += sine * x_step + cosine * y_step;
  next.yaw_rad = remainder(next.yaw_rad + angle, 2.0 * chassis_pi);
  next.time_ms = s->time_ms;
  if (!isfinite(next.x_m) || !isfinite(next.y_m) || !isfinite(next.yaw_rad))
    goto invalid;
  state->pose = next;
  for (unsigned i = 0; i < 4; ++i)
    state->previous_count[i] = s->motor[i].total_count;
  return CHASSIS_OK;
invalid:
  state->pose.valid = 0;
  return CHASSIS_INVALID;
}
