#ifndef CHASSIS_COMMAND_H
#define CHASSIS_COMMAND_H
#include <stddef.h>
#include <stdint.h>
#include "motor_control.h"
#include "app_config.h"

/* Body axes: x forward, y left, yaw counterclockwise; m/s, m/s, rad/s. */
typedef struct {
  float vx_mps, vy_mps, yaw_rad_s;
} ChassisVelocity;
typedef enum {
  CHASSIS_OK,
  CHASSIS_INVALID,
  CHASSIS_UNSUPPORTED,
  CHASSIS_MOTOR_REJECTED,
  CHASSIS_BUSY
} ChassisResult;
/* Signed travel (m) or speed (m/s) in A/B/C/D order. */
static inline double Chassis_Left(const double w[4])
{
  return (-w[0] + w[1] - w[2] + w[3]) * 0.25;
}
static inline double Chassis_Yaw(const double w[4])
{
  return (-w[0] - w[1] + w[2] + w[3]) / (4.0 * CHASSIS_YAW_LEVER_M);
}

/* User-confirmed X mecanum; standard 45-degree rollers assumed.
   Order A FL / B RL / C RR / D FR.
   Serial: $V,vx_mm_s,vy_mm_s,yaw_mrad_s*CRC16\r\n or $STOP*CRC16\r\n.
   CRC-16/CCITT-FALSE covers payload between '$' and '*'. LF alone allowed.
   ParseBytes validates ONE complete frame; a zero velocity means STOP. */
ChassisResult Chassis_MapWheels(const ChassisVelocity *velocity, float wheel_mps[4]);
ChassisResult Chassis_ParseBytes(const uint8_t *bytes, size_t length, ChassisVelocity *velocity);
ChassisResult Chassis_SetVelocity(const ChassisVelocity *velocity);
uint16_t Chassis_CRC16(const uint8_t *bytes, size_t length);

typedef struct {
  double x_m, y_m, yaw_rad; /* Forward/left local frame; published pose is fused. */
  uint32_t time_ms;
  uint8_t valid; /* Numerical/count history valid, not accuracy. */
} ChassisPose;
typedef struct {
  ChassisPose pose;
  int64_t previous_count[MOTOR_COUNT];
  uint8_t initialized;
} ChassisOdometry;
/* Pure math, caller owns state. Reset anchors current counts; never resets
   hardware encoders or starts motors. Update uses count DELTAS, including idle
   coasting, with an SE(2) constant-twist step. No gyro or slip correction. */
void Chassis_OdometryInit(ChassisOdometry *state);
ChassisResult Chassis_OdometryReset(ChassisOdometry *state, const MotorSnapshot *s, double x_m,
                                    double y_m, double yaw_rad);
ChassisResult Chassis_OdometryUpdate(ChassisOdometry *state, const MotorSnapshot *s);
/* Published by the service task; copy under a short interrupt mask. */
extern volatile ChassisPose g_chassis_pose;
extern volatile uint32_t g_chassis_pose_epoch;
extern volatile uint32_t g_chassis_pose_reset_request;
extern volatile ChassisResult g_chassis_pose_reset_result;
#endif
