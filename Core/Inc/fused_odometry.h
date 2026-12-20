#ifndef FUSED_ODOMETRY_H
#define FUSED_ODOMETRY_H
#include "chassis_command.h"
#include "ms901m.h"
enum {
  ODOM_IMU_USED = 1U,
  ODOM_IMU_STALE = 2U,
  ODOM_IMU_REJECTED = 4U,
  ODOM_STATIONARY = 8U,
  ODOM_REANCHORED = 16U,
  ODOM_IMU_DISABLED = 32U,
  ODOM_BIAS_READY = 64U,
  ODOM_GYRO_VALID = 128U,
  ODOM_ATTITUDE_QUAT = 256U,
  ODOM_REFERENCE_GATED = 512U,
  ODOM_MAG_DISTURBED = 1024U,
  ODOM_ACCEL_DYNAMIC = 2048U,
  ODOM_WHEEL_YAW_DISAGREE = 4096U
};
typedef struct {
  ChassisPose pose; /* Internal axes remain forward/left, CCW; boot heading=0. */
  double distance_m, wheel_yaw_rad, yaw_rate_rad_s, gyro_bias_rad_s;
  double gyro_yaw_rate_rad_s; /* filtered physical rate, independent of pose correction */
  uint32_t imu_age_ms, flags, rejected_steps, gyro_age_ms;
} OdometryFeedback;
typedef struct {
  double up[3], heading;
  uint32_t stamp, seq;
  uint8_t source;
} OdometryAttitude;
/* Local diagnostics only. Zero suspicion does not prove ground contact. */
enum { SPIN_YAW = 1U, SPIN_LAUNCH = 2U };
typedef struct {
  uint32_t time_ms, suspected, available;
} WheelSpinReport;
typedef struct {
  WheelSpinReport report;
  double travel[4], gyro_angle;
  uint32_t epoch, window_ms, rest_ms, launch_ms, translation_ms, yaw_ms;
  uint8_t quiet, armed;
} WheelSpinDetector;
extern volatile WheelSpinReport g_wheel_spin_report;
typedef struct {
  OdometryFeedback feedback;
  WheelSpinDetector spin;
  OdometryAttitude attitude;
  uint32_t attitude_epoch, euler_seq, euler_stamp, quaternion_seq, quaternion_stamp;
  int64_t counts[4];
  double imu_anchor, fused_anchor, previous_imu_yaw;
  double gyro_angle_delta, magnetic_ref_norm2;
  uint32_t imu_seq, imu_epoch, previous_imu_ms;
  uint8_t initialized, imu_source, gyro_delta_valid, gyro_rate_valid;
  double gyro_bias[3], bias_mean[3], bias_m2[3];
  uint32_t still_started_ms, bias_count, still_gyro_seq, still_gyro_ms;
  uint8_t bias_ready, still_active, attitude_available;
} FusedOdometry;
/* Service-task publisher; copy under a bounded interrupt mask. */
extern volatile OdometryFeedback g_odometry_feedback;
void FusedOdometry_Init(FusedOdometry *state);
ChassisResult FusedOdometry_Reset(FusedOdometry *state, const MotorSnapshot *snapshot);
ChassisResult FusedOdometry_Update(FusedOdometry *state, const MotorSnapshot *snapshot,
                                   const MS901MSample *imu, uint32_t now_ms);
#endif
