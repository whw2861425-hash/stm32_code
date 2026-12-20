#include "ms901m.h"
#include <string.h>
/* Wire format/scales follow ALIENTEK ATK-MS901M H743 example, 2022-06-21.
   Bounded streaming implementation; no polling delay or persistent writes. */
static const double pi = 3.14159265358979323846;
static int16_t i16(const uint8_t *p)
{
  uint16_t u = (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
  return (int16_t)(u <= 32767U ? (int32_t)u : (int32_t)u - 65536);
}
static int saturated(int16_t value)
{
  return value <= -32760 || value >= 32760;
}
void MS901M_Init(MS901MParser *p)
{
  if (p)
    memset(p, 0, sizeof *p);
}
void MS901M_ResetStream(MS901MParser *p)
{
  p->used = 0;
  p->ranges_valid = 0;
  p->sample.valid_mask = 0;
  ++p->sample.epoch;
}
void MS901M_Poll(MS901MParser *p, uint32_t now)
{
  if (p && p->used && (uint32_t)(now - p->started_ms) >= IMU_FRAME_TIMEOUT_MS) {
    p->used = 0;
    ++p->timeouts;
  }
}
void MS901M_ReadRangeCommand(uint8_t reg, uint8_t out[6])
{
  out[0] = 0x55;
  out[1] = 0xAF;
  out[2] = (uint8_t)(reg | 0x80U);
  out[3] = 1;
  out[4] = 0;
  out[5] = (uint8_t)(out[0] + out[1] + out[2] + 1U);
}
static void decode(MS901MParser *p, uint32_t now)
{
  uint8_t id = p->bytes[2], n = p->bytes[3];
  const uint8_t *d = p->bytes + 4;
  if (p->bytes[1] == 0xAF) {
    if ((id == 3 || id == 4) && n == 1 && d[0] < 4) {
      uint8_t *range = id == 3 ? &p->gyro_range : &p->accel_range;
      if (*range != d[0]) {
        p->sample.valid_mask &= MS901M_ANGLE | MS901M_QUATERNION | MS901M_MAG;
        ++p->sample.epoch;
      }
      *range = d[0];
      p->ranges_valid |= (uint8_t)(id == 3 ? 1U : 2U);
    } else
      ++p->unknown_packets;
    return;
  }
  if (id == 1 && n == 6) {
    for (unsigned i = 0; i < 3; ++i)
      p->sample.angle_rad[i] = i16(d + 2 * i) * pi / 32768.0;
    p->sample.angle_ms = now;
    ++p->sample.angle_seq;
    p->sample.valid_mask |= MS901M_ANGLE;
  } else if (id == 2 && n == 8) {
    for (unsigned i = 0; i < 4; ++i)
      p->sample.quaternion[i] = i16(d + 2 * i) / 32768.0;
    p->sample.quaternion_ms = now;
    ++p->sample.quaternion_seq;
    p->sample.valid_mask |= MS901M_QUATERNION;
  } else if (id == 3 && n == 12) {
    /* Never silently assume the factory full-scale configuration. */
    if (p->ranges_valid != 3)
      return;
    p->sample.accel_saturated = p->sample.gyro_saturated = 0;
    for (unsigned i = 0; i < 3; ++i) {
      int16_t accel = i16(d + 2 * i), gyro = i16(d + 6 + 2 * i);
      p->sample.accel_saturated |= saturated(accel);
      p->sample.gyro_saturated |= saturated(gyro);
      p->sample.acceleration_g[i] = accel * (double)(2U << p->accel_range) / 32768.0;
      p->sample.gyro_rad_s[i] =
          gyro * (double)(250U << p->gyro_range) / 32768.0 * pi / 180.0;
    }
    p->sample.acceleration_ms = p->sample.gyro_ms = now;
    ++p->sample.gyro_seq;
    p->sample.valid_mask |= MS901M_ACCEL | MS901M_GYRO;
  } else if (id == 4 && n == 8) {
    for (unsigned i = 0; i < 3; ++i)
      p->sample.magnetic_counts[i] = i16(d + 2 * i);
    p->sample.magnetic_temp_cdeg = i16(d + 6);
    p->sample.magnetic_ms = now;
    p->sample.valid_mask |= MS901M_MAG;
  } else {
    ++p->unknown_packets;
    return;
  }
  ++p->packets;
}
static void drop_prefix(MS901MParser *p, unsigned n)
{
  p->used = (uint8_t)(p->used - n);
  memmove(p->bytes, p->bytes + n, p->used);
}
void MS901M_Feed(MS901MParser *p, const uint8_t *data, size_t n, uint32_t now)
{
  if (!p || !data)
    return;
  MS901M_Poll(p, now);
  for (size_t i = 0; i < n; ++i) {
    if (!p->used)
      p->started_ms = now;
    p->bytes[p->used++] = data[i];
    for (;;) {
      if (!p->used)
        break;
      if (p->bytes[0] != 0x55) {
        drop_prefix(p, 1);
        continue;
      }
      if (p->used < 2)
        break;
      if (p->bytes[1] != 0x55 && p->bytes[1] != 0xAF) {
        drop_prefix(p, 1);
        continue;
      }
      if (p->used < 4)
        break;
      if (p->bytes[3] > 28) {
        ++p->length_errors;
        drop_prefix(p, 1);
        continue;
      }
      unsigned total = 5U + p->bytes[3];
      if (p->used < total)
        break;
      uint8_t sum = 0;
      for (unsigned j = 0; j < total - 1; ++j)
        sum = (uint8_t)(sum + p->bytes[j]);
      if (sum == p->bytes[total - 1]) {
        decode(p, now);
        drop_prefix(p, total);
      } else {
        ++p->checksum_errors;
        drop_prefix(p, 1);
      }
    }
  }
}
