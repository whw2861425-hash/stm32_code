#include "fused_odometry.h"
#include <math.h>
#include <limits.h>
#include <string.h>
static const double pi = 3.14159265358979323846;
/* Keep the fast path in one place: it is called throughout the fusion step. */
static __attribute__((noinline)) double wrap(double a)
{
  if (a >= -pi && a <= pi)
    return a;
  if (a > pi && a < 3.0 * pi)
    return a - 2.0 * pi;
  if (a < -pi && a > -3.0 * pi)
    return a == -2.0 * pi ? -0.0 : a + 2.0 * pi;
  return remainder(a, 2.0 * pi);
}
enum { ATTITUDE_EULER = 1, ATTITUDE_QUAT = 2 };
static const int up_axis = IMU_MOUNT_UP_AXIS > 0 ? IMU_MOUNT_UP_AXIS - 1 : -IMU_MOUNT_UP_AXIS - 1;
/* A fixed sensor-frame reference with a well-conditioned horizontal projection. */
static const int forward_ref = IMU_MOUNT_UP_AXIS == 1 || IMU_MOUNT_UP_AXIS == -1 ? 1 : 0;

static double dot3(const double a[3], const double b[3])
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static int mount_valid(const OdometryAttitude *a)
{
  return a->up[up_axis] * (IMU_MOUNT_UP_AXIS > 0 ? 1.0 : -1.0) >= IMU_MIN_UP_COS;
}
static int euler_attitude(const MS901MSample *imu, OdometryAttitude *a)
{
  const double roll = imu->angle_rad[0], pitch = imu->angle_rad[1], yaw = imu->angle_rad[2];
  if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw))
    return 0;
  const double sr = sin(roll), cr = cos(roll), sp = sin(pitch), cp = cos(pitch);
  /* Third row of Rz(yaw) Ry(pitch) Rx(roll): world up in sensor axes. */
  *a = (OdometryAttitude){{-sp, sr * cp, cr * cp},
                  wrap((yaw + (forward_ref ? atan2(cr, sp * sr) : (cp < 0 ? pi : 0))) * IMU_YAW_SIGN),
                  imu->angle_ms, imu->angle_seq, ATTITUDE_EULER};
  return mount_valid(a);
}
static int quaternion_attitude(const MS901MSample *imu, OdometryAttitude *a)
{
  const double w = imu->quaternion[0], x = imu->quaternion[1];
  const double y = imu->quaternion[2], z = imu->quaternion[3];
  const double norm2 = w*w + x*x + y*y + z*z;
  if (!isfinite(norm2) || norm2 < 0.90 || norm2 > 1.10)
    return 0;
  const double k = 2.0 / norm2;
  const double hx = forward_ref ? k * (x*y - w*z) : 1.0 - k * (y*y + z*z);
  const double hy = forward_ref ? 1.0 - k * (x*x + z*z) : k * (x*y + w*z);
  *a = (OdometryAttitude){{k * (x*z - w*y), k * (y*z + w*x), 1.0 - k * (x*x + y*y)},
                  atan2(hy, hx) * IMU_YAW_SIGN,
                  imu->quaternion_ms, imu->quaternion_seq, ATTITUDE_QUAT};
  return mount_valid(a);
}
static int select_attitude(FusedOdometry *s, const MS901MSample *imu, uint32_t now, uint32_t *age)
{
  uint32_t euler_age = (imu->valid_mask & MS901M_ANGLE) ? now - imu->angle_ms : UINT32_MAX;
  uint32_t quat_age = (imu->valid_mask & MS901M_QUATERNION) ? now - imu->quaternion_ms : UINT32_MAX;
  uint8_t available = (uint8_t)((euler_age <= IMU_STALE_MS ? ATTITUDE_EULER : 0) |
                               (quat_age <= IMU_QUAT_MAX_AGE_MS ? ATTITUDE_QUAT : 0));
  if (available != s->attitude_available || s->attitude_epoch != imu->epoch ||
      s->euler_seq != imu->angle_seq || s->euler_stamp != imu->angle_ms ||
      s->quaternion_seq != imu->quaternion_seq || s->quaternion_stamp != imu->quaternion_ms) {
    s->attitude_available = available;
    s->attitude_epoch = imu->epoch;
    s->euler_seq = imu->angle_seq;
    s->euler_stamp = imu->angle_ms;
    s->quaternion_seq = imu->quaternion_seq;
    s->quaternion_stamp = imu->quaternion_ms;
    OdometryAttitude euler;
    s->attitude.source = 0;
    int have_quat = (available & ATTITUDE_QUAT) && quaternion_attitude(imu, &s->attitude);
    int have_euler = (available & ATTITUDE_EULER) && euler_attitude(imu, &euler);
    if (have_quat && have_euler) {
      uint32_t skew = quat_age > euler_age ? quat_age - euler_age : euler_age - quat_age;
      if (skew <= 30U && (dot3(s->attitude.up, euler.up) < 0.95 ||
          fabs(wrap(s->attitude.heading - euler.heading)) > 0.12 + IMU_MAX_YAW_RATE_RAD_S * skew * 0.001))
        have_quat = 0;
    }
    if (!have_quat) {
      if (have_euler)
        s->attitude = euler;
      else
        s->attitude.source = 0;
    }
  }
  *age = s->attitude.source == ATTITUDE_QUAT ? quat_age :
         (s->attitude.source == ATTITUDE_EULER || euler_age < quat_age ? euler_age : quat_age);
  return s->attitude.source != 0;
}
static double heading_rate(const OdometryAttitude *a, const double gyro[3])
{
  /* Time derivative of the azimuth of a body-fixed projected reference. */
  double z = a->up[forward_ref];
  return (dot3(a->up, gyro) - z * gyro[forward_ref]) / (1.0 - z*z) * IMU_YAW_SIGN;
}
static int gravity_consistent(const MS901MSample *imu, const OdometryAttitude *a)
{
  if (imu->accel_saturated)
    return 0;
  double residual[3];
  for (unsigned i = 0; i < 3; ++i)
    residual[i] = imu->acceleration_g[i] - a->up[i];
  const double low = 1.0 - IMU_STILL_ACCEL_TOL_G, high = 1.0 + IMU_STILL_ACCEL_TOL_G;
  const double norm2 = dot3(imu->acceleration_g, imu->acceleration_g);
  return norm2 >= low * low && norm2 <= high * high &&
         dot3(residual, residual) <= IMU_STILL_GRAVITY_RESIDUAL_G * IMU_STILL_GRAVITY_RESIDUAL_G;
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
  s->feedback.gyro_age_ms = UINT32_MAX;
  s->feedback.flags = IMU_ENABLE ? ODOM_IMU_STALE : ODOM_IMU_DISABLED;
  for (unsigned i = 0; i < 4; ++i)
    s->counts[i] = m->motor[i].total_count;
  s->initialized = 1;
  return CHASSIS_OK;
}
static void anchor(FusedOdometry *s, const MS901MSample *imu, const OdometryAttitude *a,
                   double predicted_yaw, int gyro_good)
{
  s->imu_anchor = s->previous_imu_yaw = a->heading;
  s->fused_anchor = predicted_yaw;
  s->previous_imu_ms = a->stamp;
  s->imu_seq = a->seq;
  s->imu_epoch = imu->epoch;
  s->imu_source = a->source;
  s->gyro_angle_delta = 0;
  s->gyro_delta_valid = (uint8_t)gyro_good;
}
/* Learn only from distinct, fresh sensor packets after a continuous stationary
   window. Acceleration and all gyro axes reject vibration/tilt transitions. */
static uint8_t stationary_bias(FusedOdometry *s, const MS901MSample *imu,
                               int stopped, int gravity_good)
{
  if (!stopped || !gravity_good ||
      fabs(imu->gyro_rad_s[0]) > IMU_STILL_GYRO_MAX_RAD_S ||
      fabs(imu->gyro_rad_s[1]) > IMU_STILL_GYRO_MAX_RAD_S ||
      fabs(imu->gyro_rad_s[2]) > IMU_STILL_GYRO_MAX_RAD_S) {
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
    memset(s->bias_mean, 0, sizeof s->bias_mean);
    memset(s->bias_m2, 0, sizeof s->bias_m2);
    s->still_active = 0;
  }
  /* Welford 在线统计：仅使用新收到的静止样本，重复轮询不会增加样本数。 */
  ++s->bias_count;
  for (unsigned i = 0; i < 3; ++i) {
    double error = imu->gyro_rad_s[i] - s->bias_mean[i];
    s->bias_mean[i] += error / s->bias_count;
    s->bias_m2[i] += error * (imu->gyro_rad_s[i] - s->bias_mean[i]);
    if (s->bias_count >= IMU_STILL_MIN_SAMPLES &&
        s->bias_m2[i] > IMU_BIAS_VARIANCE_MAX * (s->bias_count - 1)) {
      s->bias_count = 0;
      s->still_active = 0;
      return 0;
    }
  }
  if ((uint32_t)(imu->gyro_ms - s->still_started_ms) >= IMU_STILL_DWELL_MS &&
      s->bias_count >= IMU_STILL_MIN_SAMPLES) {
    double dt = sample_dt * 0.001;
    double gain = s->bias_ready ? dt / (IMU_BIAS_TRACK_TAU_S + dt) : 1.0;
    for (unsigned i = 0; i < 3; ++i)
      s->gyro_bias[i] += gain * (s->bias_mean[i] - s->gyro_bias[i]);
    s->bias_ready = 1;
    s->still_active = 1;
    /* Keep statistics bounded during indefinitely long stationary operation. */
    if (s->bias_count >= IMU_BIAS_MAX_SAMPLES) {
      s->bias_count = IMU_STILL_MIN_SAMPLES;
      memset(s->bias_m2, 0, sizeof s->bias_m2);
    }
  }
  return s->still_active;
}
static int magnetic_disturbed(FusedOdometry *s, const MS901MSample *imu, uint32_t now, int still)
{
  if (!(imu->valid_mask & MS901M_MAG) || (uint32_t)(now - imu->magnetic_ms) > IMU_STALE_MS)
    return 0;
  double magnitude2 = 0;
  for (unsigned i = 0; i < 3; ++i) {
    double counts = imu->magnetic_counts[i];
    if (fabs(counts) >= 32760.0)
      return 1;
    magnitude2 += counts * counts;
  }
  if (magnitude2 == 0)
    return 1;
  if (still && s->magnetic_ref_norm2 == 0)
    s->magnetic_ref_norm2 = magnitude2;
  const double low = 1.0 - IMU_MAG_TOL_FRACTION, high = 1.0 + IMU_MAG_TOL_FRACTION;
  return s->magnetic_ref_norm2 > 0 &&
         (magnitude2 < low * low * s->magnetic_ref_norm2 || magnitude2 > high * high * s->magnetic_ref_norm2);
}

static uint32_t fuse_heading(FusedOdometry *s, const MS901MSample *imu, const OdometryAttitude *a,
                             uint32_t now, uint32_t ms, double wheel, int stationary, double *angle)
{
  double dt = ms * 0.001, yaw = s->feedback.pose.yaw_rad;
  uint32_t flags = ODOM_IMU_USED;
  if (a->source == ATTITUDE_QUAT)
    flags |= ODOM_ATTITUDE_QUAT;
  if (s->imu_epoch != imu->epoch) {
    memset(s->gyro_bias, 0, sizeof s->gyro_bias);
    s->bias_ready = s->still_active = s->gyro_rate_valid = 0;
    s->bias_count = 0;
    s->magnetic_ref_norm2 = 0;
  }
  int accel_fresh = (imu->valid_mask & MS901M_ACCEL) && (uint32_t)(now - imu->acceleration_ms) <= IMU_STALE_MS;
  int gravity_good = accel_fresh && gravity_consistent(imu, a);
  if (accel_fresh && !gravity_good)
    flags |= ODOM_ACCEL_DYNAMIC;

  s->feedback.gyro_age_ms = (imu->valid_mask & MS901M_GYRO) ? now - imu->gyro_ms : UINT32_MAX;
  double gyro[3];
  for (unsigned i = 0; i < 3; ++i)
    gyro[i] = imu->gyro_rad_s[i] - s->gyro_bias[i];
  double gyro_rate = heading_rate(a, gyro);
  int gyro_good = s->feedback.gyro_age_ms <= IMU_STALE_MS && !imu->gyro_saturated &&
                  isfinite(gyro_rate) && fabs(gyro_rate) <= IMU_MAX_YAW_RATE_RAD_S &&
                  dot3(gyro, gyro) <= IMU_MAX_YAW_RATE_RAD_S * IMU_MAX_YAW_RATE_RAD_S;
  int still = stationary_bias(s, imu, stationary && gyro_good, gravity_good);
  int mag_bad = magnetic_disturbed(s, imu, now, still);
  if (mag_bad)
    flags |= ODOM_MAG_DISTURBED;

  if (!s->imu_source || s->imu_epoch != imu->epoch || ms > IMU_STALE_MS) {
    anchor(s, imu, a, yaw + wheel, gyro_good);
    flags |= ODOM_REANCHORED;
  } else {
    if (gyro_good) {
      double gyro_step = gyro_rate * dt;
      double weight = IMU_GYRO_WEIGHT;
      if (fabs(gyro_step - wheel) > IMU_WHEEL_YAW_MISMATCH_RAD_S * dt) {
        flags |= ODOM_WHEEL_YAW_DISAGREE;
        weight = 1.0;
      }
      *angle = weight * gyro_step + (1 - weight) * wheel;
      s->gyro_angle_delta += gyro_step;
    }
    s->gyro_delta_valid &= (uint8_t)gyro_good;
    if (s->imu_source != a->source) {
      anchor(s, imu, a, yaw + *angle, gyro_good);
      flags |= ODOM_REFERENCE_GATED;
    } else if (s->imu_seq != a->seq) {
      uint32_t elapsed = a->stamp - s->previous_imu_ms;
      double interval = elapsed * 0.001;
      double change = wrap(a->heading - s->previous_imu_yaw);
      double reference = wrap(s->fused_anchor + wrap(a->heading - s->imu_anchor));
      double error = wrap(reference - wrap(yaw + *angle));
      if (elapsed > IMU_STALE_MS || fabs(change) > IMU_MAX_YAW_RATE_RAD_S * interval + IMU_YAW_JUMP_MARGIN_RAD) {
        anchor(s, imu, a, yaw + *angle, gyro_good);
        flags |= ODOM_IMU_REJECTED | ODOM_REANCHORED;
        ++s->feedback.rejected_steps;
      } else if (mag_bad || (accel_fresh && !gravity_good) ||
          (s->gyro_delta_valid && (fabs(change - s->gyro_angle_delta) >
           IMU_REFERENCE_DELTA_MARGIN_RAD + IMU_REFERENCE_RATE_MISMATCH_RAD_S * interval ||
           fabs(error) > IMU_REFERENCE_MAX_INNOVATION_RAD))) {
        /* Discard the unreliable increment and its absolute offset. The next
           good update cannot pull the pose back towards this disturbance. */
        anchor(s, imu, a, yaw + *angle, gyro_good);
        flags |= ODOM_REFERENCE_GATED;
        ++s->feedback.rejected_steps;
      } else if (elapsed) {
        *angle += interval / (IMU_YAW_CORRECTION_TAU_S + interval) * error;
        s->previous_imu_yaw = a->heading;
        s->previous_imu_ms = a->stamp;
        s->imu_seq = a->seq;
        s->gyro_delta_valid = (uint8_t)gyro_good;
        s->gyro_angle_delta = 0;
      }
    }
  }
  if (still) {
    *angle = 0;
    anchor(s, imu, a, yaw, gyro_good);
    flags |= ODOM_STATIONARY;
  }
  if (s->bias_ready)
    flags |= ODOM_BIAS_READY;
  if (gyro_good)
    flags |= ODOM_GYRO_VALID;
  s->feedback.gyro_bias_rad_s = heading_rate(a, s->gyro_bias);
  if (!gyro_good || still)
    s->feedback.gyro_yaw_rate_rad_s = 0;
  else if (!s->gyro_rate_valid)
    s->feedback.gyro_yaw_rate_rad_s = gyro_rate;
  else
    s->feedback.gyro_yaw_rate_rad_s += dt / (IMU_RATE_FILTER_TAU_S + dt) *
                                     (gyro_rate - s->feedback.gyro_yaw_rate_rad_s);
  s->gyro_rate_valid = (uint8_t)gyro_good;
  return flags;
}
/* Initial thresholds, to be calibrated with the IMU fixed to the chassis.
 * Average encoder increments over 40 ms to suppress count quantization. */
static void detect_spin(FusedOdometry *s, const MS901MSample *imu, uint32_t now,
                        uint32_t ms, const double d[4], uint32_t flags)
{
  WheelSpinDetector *p = &s->spin;
  if (!imu || !(flags & ODOM_GYRO_VALID) || s->feedback.gyro_age_ms > 60U ||
      ms > 40U || p->epoch != imu->epoch) {
    memset(p, 0, sizeof *p);
    if (imu)
      p->epoch = imu->epoch;
    return;
  }
  const double gyro = s->feedback.gyro_yaw_rate_rad_s;
  int accel_ok = (imu->valid_mask & MS901M_ACCEL) && !imu->accel_saturated &&
                 now - imu->acceleration_ms <= 60U;
  double residual2 = 0;
  for (unsigned i = 0; accel_ok && i < 3; ++i) {
    double a = imu->acceleration_g[i] - s->attitude.up[i];
    residual2 += a * a;
  }
  accel_ok = accel_ok && isfinite(residual2);
  if (!p->window_ms)
    p->quiet = 1;
  if (!accel_ok || residual2 > 0.025 * 0.025 || fabs(gyro) > 0.10) {
    p->quiet = p->armed = 0;
    p->rest_ms = p->translation_ms = 0;
    p->report.suspected &= ~SPIN_LAUNCH;
    p->report.available &= ~SPIN_LAUNCH;
  }
  for (unsigned i = 0; i < 4; ++i)
    p->travel[i] += d[i];
  p->gyro_angle += gyro * ms * 0.001;
  p->window_ms += ms;
  if (p->window_ms < 40U)
    return;

  uint32_t elapsed = p->window_ms;
  double dt = elapsed * 0.001;
  double *w = p->travel;
  int stopped = 1, all_turning = 1;
  for (unsigned i = 0; i < 4; ++i) {
    stopped &= fabs(w[i]) < 0.01 * dt;
    all_turning &= fabs(w[i]) >= 0.06 * dt;
  }
  double yaw = fabs(Chassis_Yaw(w));
  double shift = fmax(fabs(w[0] + w[1] + w[2] + w[3]) * 0.25, fabs(Chassis_Left(w)));
  int turning = all_turning && yaw >= 0.45 * dt && fabs(p->gyro_angle) < 0.25 * yaw;
  if (!turning)
    p->yaw_ms = 0;
  else if (p->yaw_ms < 160U)
    p->yaw_ms += elapsed;

  /* Only infer translation slip following observed rest. Constant velocity
   * and stationary spinning are indistinguishable from inertial data alone. */
  if (stopped && p->quiet) {
    if (p->rest_ms < 120U)
      p->rest_ms += elapsed;
    p->armed = p->rest_ms >= 120U;
    p->launch_ms = p->translation_ms = 0;
  } else {
    p->rest_ms = 0;
    if (p->armed) {
      p->launch_ms += elapsed;
      if (p->launch_ms > 400U || yaw > 0.15 * dt)
        p->armed = 0;
    }
    if (!all_turning || shift < 0.14 * dt || yaw > 0.15 * dt ||
        (!p->armed && p->translation_ms < 160U))
      p->translation_ms = 0;
    else if (p->translation_ms < 160U)
      p->translation_ms += elapsed;
  }
  p->report.time_ms = s->feedback.pose.time_ms;
  p->report.available = SPIN_YAW | ((p->armed || p->translation_ms >= 160U) ? SPIN_LAUNCH : 0U);
  p->report.suspected = (p->yaw_ms >= 160U ? SPIN_YAW : 0U) |
                        (p->translation_ms >= 160U ? SPIN_LAUNCH : 0U);
  memset(p->travel, 0, sizeof p->travel);
  p->window_ms = 0;
  p->gyro_angle = 0;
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
  double dy = Chassis_Left(d);
  double wheel = Chassis_Yaw(d);
  double angle = wheel;
  uint32_t flags = IMU_ENABLE ? ODOM_IMU_STALE : ODOM_IMU_DISABLED, age = UINT32_MAX;
  /* 轮编码器给出平移/回退航向；IMU 有效时叠加角速度预测与航向纠正。
   * 重连只重建航向锚点，绝不把模块的绝对角直接写入底盘位姿。 */
  if (imu && select_attitude(s, imu, now, &age)) {
    flags = fuse_heading(s, imu, &s->attitude, now, ms, wheel, stationary, &angle);
  } else {
    s->imu_source = s->gyro_rate_valid = 0;
    s->bias_count = 0;
    s->still_active = 0;
    s->feedback.gyro_yaw_rate_rad_s = 0;
    s->feedback.gyro_age_ms = UINT32_MAX;
    if (age <= IMU_STALE_MS) {
      flags |= ODOM_IMU_REJECTED;
      ++s->feedback.rejected_steps;
    }
  }
  double yaw = s->feedback.pose.yaw_rad;
  double nx = s->feedback.pose.x_m, ny = s->feedback.pose.y_m;
  double distance = s->feedback.distance_m;
  if (dx || dy) {
    /* Exact SE(2) arc. A small-angle expansion avoids cancellation. */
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
    double c = cos(yaw), sn = sin(yaw);
    nx = nx + c * x - sn * y;
    ny = ny + sn * x + c * y;
    distance += hypot(dx, dy);
  }
  if (!isfinite(nx) || !isfinite(ny) || !isfinite(angle) || !isfinite(distance))
    goto invalid;
  s->feedback.pose = (ChassisPose){nx, ny, wrap(yaw + angle), m->time_ms, 1};
  s->feedback.distance_m = distance;
  s->feedback.yaw_rate_rad_s = angle / dt;
  s->feedback.wheel_yaw_rad = wrap(s->feedback.wheel_yaw_rad + wheel);
  s->feedback.imu_age_ms = age;
  s->feedback.flags = flags;
  detect_spin(s, imu, now, ms, d, flags);
  for (unsigned i = 0; i < 4; ++i)
    s->counts[i] = m->motor[i].total_count;
  return CHASSIS_OK;
invalid:
  memset(&s->spin, 0, sizeof s->spin);
  s->feedback.pose.valid = 0;
  return CHASSIS_INVALID;
}
