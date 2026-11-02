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
  ODOM_BIAS_READY = 64U
};
typedef struct {
  ChassisPose pose; /* Internal axes remain forward/left, CCW; boot heading=0. */
  double distance_m, wheel_yaw_rad, yaw_rate_rad_s, gyro_bias_rad_s;
  uint32_t imu_age_ms, flags, rejected_steps;
} OdometryFeedback;
typedef struct {
  OdometryFeedback feedback;
  int64_t counts[4];
  double imu_anchor, fused_anchor, previous_imu_yaw;
  uint32_t imu_seq, imu_epoch, previous_imu_ms;
  uint8_t initialized, imu_aligned;
  double bias_mean, bias_m2;
  uint32_t still_started_ms, bias_count, still_gyro_seq, still_gyro_ms;
  uint8_t bias_ready, still_active;
} FusedOdometry;
/* Service-task publisher; copy under a bounded interrupt mask. */
extern volatile OdometryFeedback g_odometry_feedback;
void FusedOdometry_Init(FusedOdometry *state);
ChassisResult FusedOdometry_Reset(FusedOdometry *state, const MotorSnapshot *snapshot);
ChassisResult FusedOdometry_Update(FusedOdometry *state, const MotorSnapshot *snapshot,
                                   const MS901MSample *imu, uint32_t now_ms);
#endif
