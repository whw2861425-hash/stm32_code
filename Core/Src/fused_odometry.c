#include "fused_odometry.h"
#include <math.h>
#include <limits.h>
#include <string.h>
static const double pi = 3.14159265358979323846;
static double wrap(double a)
{
  return remainder(a, 2.0 * pi);
}
static uint8_t planar_heading(const MS901MSample *imu, double up[3], double *heading)
{
  const double roll = imu->angle_rad[0], pitch = imu->angle_rad[1], yaw = imu->angle_rad[2];
  if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw))
    return 0;
  const double sr = sin(roll), cr = cos(roll), sp = sin(pitch), cp = cos(pitch);
  /* Third row of Rz(yaw) Ry(pitch) Rx(roll): world up in sensor axes. */
  up[0] = -sp;
  up[1] = sr * cp;
  up[2] = cr * cp;
  const int axis = IMU_MOUNT_UP_AXIS;
  if (up[axis > 0 ? axis - 1 : -axis - 1] * (axis > 0 ? 1.0 : -1.0) < IMU_MIN_UP_COS)
    return 0;
  /* Heading of a fixed horizontal reference. With sensor X near vertical,
     use projected sensor Y, whose XY components before Rz are (sp*sr, cr). */
  const double reference = (axis == 1 || axis == -1) ? atan2(cr, sp * sr) : 0.0;
  *heading = wrap((yaw + reference) * IMU_YAW_SIGN);
  return 1;
}
void FusedOdometry_Init(FusedOdometry *s)
{
  memset(s, 0, sizeof *s);
}
ChassisResult FusedOdometry_Reset(FusedOdometry *s, const MotorSnapshot *m)
{
  if (!s || !m)
    return CHASSIS_INVALID;
  memset(s, 0, sizeof *s);
  s->feedback.pose = (ChassisPose){0, 0, 0, m->time_ms, 1};
  s->feedback.imu_age_ms = UINT32_MAX;
  s->feedback.flags = IMU_ENABLE ? ODOM_IMU_STALE : ODOM_IMU_DISABLED;
  for (unsigned i = 0; i < 4; ++i)
    s->counts[i] = m->motor[i].total_count;
  s->initialized = 1;
  return CHASSIS_OK;
}
static void anchor(FusedOdometry *s, const MS901MSample *imu, double heading)
{
  s->imu_anchor = heading;
  s->fused_anchor = s->feedback.pose.yaw_rad;
  s->previous_imu_yaw = heading;
  s->previous_imu_ms = imu->angle_ms;
  s->imu_seq = imu->angle_seq;
  s->imu_epoch = imu->epoch;
  s->imu_aligned = 1;
}
/* Learn only from distinct, fresh sensor packets after a continuous stationary
   window. Acceleration and all gyro axes reject vibration/tilt transitions. */
static uint8_t stationary_bias(FusedOdometry *s, const MS901MSample *imu, uint32_t now,
                               uint8_t stopped, uint8_t gyro_good, double yaw_rate)
{
  uint8_t quiet = (uint8_t)(stopped && gyro_good && (imu->valid_mask & MS901M_ACCEL) &&
                            (uint32_t)(now - imu->acceleration_ms) <= IMU_STALE_MS);
  double norm2 = 0;
  if (quiet)
    for (unsigned i = 0; i < 3; ++i) {
      if (!isfinite(imu->acceleration_g[i]) || !isfinite(imu->gyro_rad_s[i]) ||
          fabs(imu->gyro_rad_s[i]) > IMU_STILL_GYRO_MAX_RAD_S)
        quiet = 0;
      norm2 += imu->acceleration_g[i] * imu->acceleration_g[i];
    }
  if (!quiet || !isfinite(norm2) || fabs(sqrt(norm2) - 1.0) > IMU_STILL_ACCEL_TOL_G) {
    s->bias_count = 0;
    s->still_active = 0;
    return 0;
  }
  if (imu->gyro_seq == s->still_gyro_seq)
    return s->still_active;
  uint32_t sample_dt = imu->gyro_ms - s->still_gyro_ms;
  s->still_gyro_seq = imu->gyro_seq;
  s->still_gyro_ms = imu->gyro_ms;
  if (!s->bias_count || sample_dt > IMU_STALE_MS) {
    s->still_started_ms = imu->gyro_ms;
    s->bias_count = 0;
    s->bias_mean = s->bias_m2 = 0;
    s->still_active = 0;
  }
  /* Welford 在线统计：仅使用新收到的静止样本，重复轮询不会增加样本数。 */
  ++s->bias_count;
  double error = yaw_rate - s->bias_mean;
  s->bias_mean += error / s->bias_count;
  s->bias_m2 += error * (yaw_rate - s->bias_mean);
  if (s->bias_count > 1 && s->bias_m2 / (s->bias_count - 1) > IMU_BIAS_VARIANCE_MAX) {
    s->bias_count = 0;
    s->still_active = 0;
    return 0;
  }
  if ((uint32_t)(imu->gyro_ms - s->still_started_ms) >= IMU_STILL_DWELL_MS &&
      s->bias_count >= IMU_STILL_MIN_SAMPLES) {
    if (!s->bias_ready)
      s->feedback.gyro_bias_rad_s = s->bias_mean;
    else {
      double dt = sample_dt * 0.001;
      s->feedback.gyro_bias_rad_s +=
          dt / (IMU_BIAS_TRACK_TAU_S + dt) * (yaw_rate - s->feedback.gyro_bias_rad_s);
    }
    s->bias_ready = 1;
    s->still_active = 1;
    /* Keep statistics bounded during indefinitely long stationary operation. */
    if (s->bias_count >= IMU_BIAS_MAX_SAMPLES) {
      s->bias_count = IMU_STILL_MIN_SAMPLES;
      s->bias_m2 = 0;
    }
  }
  return s->still_active;
}
ChassisResult FusedOdometry_Update(FusedOdometry *s, const MotorSnapshot *m,
                                   const MS901MSample *imu, uint32_t now)
{
  if (!s || !m)
    return CHASSIS_INVALID;
  /* Enforce the build setting here as well as at the application boundary:
     even an accidental fresh/bogus sensor sample cannot alter wheel-only pose. */
  if (!IMU_ENABLE)
    imu = NULL;
  if (!s->initialized)
    return FusedOdometry_Reset(s, m);
  if (!s->feedback.pose.valid)
    return CHASSIS_INVALID;
  uint32_t ms = m->time_ms - s->feedback.pose.time_ms;
  if (ms > INT32_MAX)
    goto invalid;
  double d[4], dt = ms * 0.001;
  uint8_t stationary = 1;
  for (unsigned i = 0; i < 4; ++i) {
    int64_t before = s->counts[i], after = m->motor[i].total_count;
    if ((!ms && after != before) || (before > 0 && after < INT64_MIN + before) ||
        (before < 0 && after > INT64_MAX + before))
      goto invalid;
    int64_t delta = after - before;
    d[i] = (double)delta * (double)MOTOR_WHEEL_PERIMETER_M / (double)MOTOR_COUNTS_PER_REV;
    if (delta || m->motor[i].target_rpm != 0 || m->motor[i].pwm_permille != 0)
      stationary = 0;
  }
  if (!ms)
    return CHASSIS_OK;
  double dx = (d[0] + d[1] + d[2] + d[3]) * 0.25;
  double dy = (d[0] - d[1] + d[2] - d[3]) * 0.25;
  double wheel = (-d[0] + d[1] + d[2] - d[3]) / (4.0 * (double)CHASSIS_YAW_LEVER_M);
  double angle = wheel;
  uint32_t flags = IMU_ENABLE ? ODOM_IMU_STALE : ODOM_IMU_DISABLED, age = UINT32_MAX;
  uint8_t good = 0, gyro_good = 0;
  double heading = 0.0, yaw_rate = 0.0, up[3];
  if (imu && (imu->valid_mask & MS901M_ANGLE)) {
    age = now - imu->angle_ms;
    good = age <= IMU_STALE_MS && planar_heading(imu, up, &heading);
    if (good && (imu->valid_mask & MS901M_GYRO) && (uint32_t)(now - imu->gyro_ms) <= IMU_STALE_MS) {
      yaw_rate = (up[0] * imu->gyro_rad_s[0] + up[1] * imu->gyro_rad_s[1] +
                  up[2] * imu->gyro_rad_s[2]) * IMU_YAW_SIGN;
      gyro_good = isfinite(yaw_rate) && fabs(yaw_rate) <= IMU_MAX_YAW_RATE_RAD_S;
    }
  }
  /* 轮编码器给出平移/回退航向；IMU 有效时叠加角速度预测与航向纠正。
   * 重连只重建航向锚点，绝不把模块的绝对角直接写入底盘位姿。 */
  if (good) {
    flags = ODOM_IMU_USED;
    if (s->imu_epoch != imu->epoch) {
      s->bias_ready = s->still_active = 0;
      s->bias_count = 0;
      s->feedback.gyro_bias_rad_s = 0;
    }
    if (!s->imu_aligned || s->imu_epoch != imu->epoch || ms > IMU_STALE_MS) {
      anchor(s, imu, heading);
      flags |= ODOM_REANCHORED;
      /* First/reconnected sample establishes an offset, never a heading jump. */
    } else {
      if (gyro_good)
        angle = IMU_GYRO_WEIGHT * (yaw_rate - s->feedback.gyro_bias_rad_s) * dt +
                (1.0 - IMU_GYRO_WEIGHT) * wheel;
      if (s->imu_seq != imu->angle_seq) {
        uint32_t imu_ms = imu->angle_ms - s->previous_imu_ms;
        double change = wrap(heading - s->previous_imu_yaw);
        if (imu_ms > IMU_STALE_MS ||
            fabs(change) > IMU_MAX_YAW_RATE_RAD_S * (imu_ms * 0.001) + IMU_YAW_JUMP_MARGIN_RAD) {
          anchor(s, imu, heading);
          flags |= ODOM_IMU_REJECTED | ODOM_REANCHORED;
          ++s->feedback.rejected_steps;
          angle = wheel;
        } else {
          double measured = wrap(s->fused_anchor + wrap(heading - s->imu_anchor));
          double error = wrap(measured - wrap(s->feedback.pose.yaw_rad + angle));
          double interval = imu_ms * 0.001, gain = interval / (IMU_YAW_CORRECTION_TAU_S + interval);
          angle += gain * error;
          s->previous_imu_yaw = heading;
          s->previous_imu_ms = imu->angle_ms;
          s->imu_seq = imu->angle_seq;
        }
      }
    }
    if (stationary_bias(s, imu, now, stationary, gyro_good, yaw_rate)) {
      angle = 0;
      anchor(s, imu, heading);
      flags |= ODOM_STATIONARY;
    }
    if (s->bias_ready)
      flags |= ODOM_BIAS_READY;
  } else {
    s->imu_aligned = 0;
    s->bias_count = 0;
    s->still_active = 0;
    if (imu && (imu->valid_mask & MS901M_ANGLE) && age <= IMU_STALE_MS) {
      flags |= ODOM_IMU_REJECTED;
      ++s->feedback.rejected_steps;
    }
  }
  /* SE(2) 恒定扭量积分。接近零角时展开，避免 (1-cos(angle))/angle 消减。 */
  double a, b;
  if (fabs(angle) < ODOM_SMALL_ANGLE_RAD) {
    double q = angle * angle;
    a = 1.0 - q / 6.0;
    b = angle * 0.5 - angle * q / 24.0;
  } else {
    a = sin(angle) / angle;
    b = (1.0 - cos(angle)) / angle;
  }
  double x = a * dx - b * dy, y = b * dx + a * dy;
  double yaw = s->feedback.pose.yaw_rad;
  double nx = s->feedback.pose.x_m + cos(yaw) * x - sin(yaw) * y;
  double ny = s->feedback.pose.y_m + sin(yaw) * x + cos(yaw) * y;
  double distance = s->feedback.distance_m + hypot(dx, dy);
  if (!isfinite(nx) || !isfinite(ny) || !isfinite(angle) || !isfinite(distance))
    goto invalid;
  s->feedback.pose = (ChassisPose){nx, ny, wrap(yaw + angle), m->time_ms, 1};
  s->feedback.distance_m = distance;
  s->feedback.yaw_rate_rad_s = angle / dt;
  s->feedback.wheel_yaw_rad = wrap(s->feedback.wheel_yaw_rad + wheel);
  s->feedback.imu_age_ms = age;
  s->feedback.flags = flags;
  for (unsigned i = 0; i < 4; ++i)
    s->counts[i] = m->motor[i].total_count;
  return CHASSIS_OK;
invalid:
  s->feedback.pose.valid = 0;
  return CHASSIS_INVALID;
}
