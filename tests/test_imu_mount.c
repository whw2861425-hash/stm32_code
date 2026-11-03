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
  imu.valid_mask = MS901M_ANGLE | MS901M_ACCEL | MS901M_GYRO;
  ++imu.angle_seq;
  ++imu.gyro_seq;
  assert(FusedOdometry_Update(&state, &motors, &imu, motors.time_ms) == CHASSIS_OK);
}

int main(void)
{
  assert(IMU_MOUNT_UP_AXIS == 1);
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
  puts("IMU MOUNT PASS: X-up, signed projected gyro, Euler split continuity and vehicle tilt rejection");
  return 0;
}
