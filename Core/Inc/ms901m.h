#ifndef MS901M_H
#define MS901M_H
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
enum { MS901M_ACCEL = 1U, MS901M_GYRO = 2U, MS901M_ANGLE = 4U,
       MS901M_QUATERNION = 8U, MS901M_MAG = 16U };
typedef struct {
  /* Sensor frame. Mounting and heading sign are applied by planar odometry. */
  double acceleration_g[3], gyro_rad_s[3], angle_rad[3];
  double quaternion[4]; /* w, x, y, z */
  int16_t magnetic_counts[3], magnetic_temp_cdeg;
  uint32_t acceleration_ms, gyro_ms, angle_ms;
  uint32_t gyro_seq, angle_seq, epoch;
  uint32_t quaternion_ms, quaternion_seq, magnetic_ms;
  uint8_t valid_mask, gyro_saturated, accel_saturated;
} MS901MSample;
typedef struct {
  MS901MSample sample;
  uint8_t bytes[33], used, ranges_valid, gyro_range, accel_range;
  uint32_t started_ms, packets, checksum_errors, unknown_packets, timeouts, length_errors;
} MS901MParser;
void MS901M_Init(MS901MParser *p);
void MS901M_ResetStream(MS901MParser *p);
void MS901M_Poll(MS901MParser *p, uint32_t now);
void MS901M_Feed(MS901MParser *p, const uint8_t *data, size_t n, uint32_t now);
/* Read-only commands from the supplied ATK-MS901M example (registers 3,4). */
void MS901M_ReadRangeCommand(uint8_t reg, uint8_t out[6]);
#endif
