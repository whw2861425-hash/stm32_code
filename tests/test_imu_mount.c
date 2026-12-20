#include "fused_odometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const double pi = 3.14159265358979323846;
static FusedOdometry state;
static MotorSnapshot motors;
static MS901MSample imu;

static void step(double roll, double pitch, double yaw, double gyro_x, unsigned ms)
{
  motors.time_ms += ms;
  imu.angle_ms = imu.gyro_ms = imu.acceleration_ms = motors.time_ms;
  imu.angle_rad[0] = roll;
  imu.angle_rad[1] = pitch;
  imu.angle_rad[2] = yaw;
  imu.gyro_rad_s[0] = gyro_x;
  imu.acceleration_g[0] = 1;
  imu.valid_mask |= MS901M_ANGLE | MS901M_ACCEL | MS901M_GYRO;
  ++imu.angle_seq;
  ++imu.gyro_seq;
  assert(FusedOdometry_Update(&state, &motors, &imu, motors.time_ms) == CHASSIS_OK);
}

static void x_up_quaternion(double yaw, unsigned ms)
{
  const double c = sqrt(.5) * cos(yaw / 2), s = sqrt(.5) * sin(yaw / 2);
  imu.quaternion[0]=c;imu.quaternion[1]=s;imu.quaternion[2]=-c;imu.quaternion[3]=s;
  imu.quaternion_ms=motors.time_ms+ms;
  ++imu.quaternion_seq;
  imu.valid_mask|=MS901M_QUATERNION;
}

/* Each 2 ms sample at 42 counts corresponds to about 0.19 m/s. */
static void spin_steps(unsigned ms, int a, int b, int c, int d, double gyro)
{
  const int delta[4] = {a, b, c, d};
  for (unsigned t = 0; t < ms; t += 2) {
    for (unsigned i = 0; i < 4; ++i)
      motors.motor[i].total_count += delta[i];
    step(0, -pi / 2, imu.angle_rad[2] + gyro * .002, gyro, 2);
  }
}

static void test_spin(void)
{
  assert(FusedOdometry_Reset(&state, &motors) == CHASSIS_OK);
  WheelSpinReport *r = &state.spin.report;
  spin_steps(600,42,42,42,42,0); /* Already cruising, no observed start. */
  assert(!r->suspected);
  spin_steps(120,0,0,0,0,0);
  imu.acceleration_g[1] = .09;
  spin_steps(80,42,42,42,42,0);
  imu.acceleration_g[1] = 0;
  spin_steps(600,42,42,42,42,0);
  assert(!r->suspected);
  spin_steps(120,0,0,0,0,0);
  spin_steps(120,42,42,42,42,0);
  assert(!r->suspected);
  spin_steps(400,42,42,42,42,0);
  assert(r->suspected == SPIN_LAUNCH);
  spin_steps(120,0,0,0,0,0);
  assert(!r->suspected);
  spin_steps(160,42,-42,42,-42,0);
  assert(r->suspected == SPIN_LAUNCH);
  imu.accel_saturated = 1;
  spin_steps(40,42,-42,42,-42,0);
  assert(!r->suspected && !(r->available & SPIN_LAUNCH));
  spin_steps(400,-42,-42,0,42,0);
  assert(!r->suspected);
  spin_steps(400,-42,-42,42,42,1);
  assert(!r->suspected && (r->available & SPIN_YAW));
  spin_steps(400,42,42,-42,-42,0);
  assert(r->suspected == SPIN_YAW && r->time_ms == motors.time_ms);
  motors.time_ms += 10;
  assert(FusedOdometry_Update(&state,&motors,&imu,motors.time_ms+100) == CHASSIS_OK);
  assert(!r->available && !r->suspected);
  motors = (MotorSnapshot){0};
  imu = (MS901MSample){0};
  puts("SPIN PASS X-up launch, lateral, yaw, debounce, recovery and invalid IMU");
}

int main(void)
{
  assert(IMU_MOUNT_UP_AXIS == 1);
  test_spin();
  FusedOdometry_Init(&state);
  assert(FusedOdometry_Reset(&state, &motors) == CHASSIS_OK);
  motors.motor[0].target_rpm = 12; /* Bypass stationary bias while exercising turns. */
  step(0.7, -pi / 2, -0.7, 0, 10);
  assert(state.feedback.flags & ODOM_IMU_USED);
  assert(state.feedback.pose.yaw_rad == 0);
  /* At sensor pitch -90 deg, the same physical heading can be represented
     by different roll/yaw splits. Their projected heading remains continuous. */
  step(-0.2, -pi / 2, 0.3, 1, 100);
  double yaw = state.feedback.pose.yaw_rad * IMU_YAW_SIGN;
  assert(yaw > .095 && yaw < .101 && !(state.feedback.flags & ODOM_IMU_REJECTED));
  step(0.5, -pi / 2, -0.5, -1, 100);
  assert(fabs(state.feedback.pose.yaw_rad) < .002);
  step(0.5, -pi / 4, -0.5, 1, 10);
  assert((state.feedback.flags & ODOM_IMU_REJECTED) && !(state.feedback.flags & ODOM_IMU_USED));
  /* A 180-degree yaw remount changes the absolute reference but leaves
     the up axis and the signed relative heading unchanged. */
  motors = (MotorSnapshot){0};
  imu = (MS901MSample){0};
  assert(FusedOdometry_Reset(&state, &motors) == CHASSIS_OK);
  motors.motor[0].target_rpm = 12;
  step(0, -pi / 2, pi, 0, 10);
  assert(state.feedback.pose.yaw_rad == 0);
  step(0, -pi / 2, pi + .1, 1, 100);
  assert(fabs(state.feedback.pose.yaw_rad * IMU_YAW_SIGN - yaw) < 1e-12);
  x_up_quaternion(pi + .12, 20);
  step(0, -pi / 2, pi + .12, 1, 20);
  assert(state.feedback.flags & ODOM_ATTITUDE_QUAT);
  assert(!(state.feedback.flags & ODOM_REANCHORED));
  x_up_quaternion(pi + .14, 20);
  step(0, -pi / 2, pi + .14, 1, 20);
  assert(fabs(state.feedback.pose.yaw_rad * IMU_YAW_SIGN - .14) < 1e-12);
  puts("IMU MOUNT PASS: X-up, signed projected gyro, Euler singularity, quaternion continuity and tilt rejection");
  return 0;
}
