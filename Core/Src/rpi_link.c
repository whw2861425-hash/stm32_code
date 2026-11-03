#include "rpi_link.h"
#include "control_uart.h"
#include "motor_driver.h"
#include "motor_tuning_example.h"
#include "chassis_command.h"
#include "chassis_serial.h"
#include "fused_odometry.h"
#include "servo.h"
#include <limits.h>
#include <math.h>
#include <string.h>
#ifdef UART_HOST_TEST
#include "mock_rpi_platform.h"
#else
#include "voltage_monitor.h"
#endif

const RPiActuator g_rpi_servo_action = {RPI_ACTUATORS_ENABLE, 1U, GIMBAL_UP_US, GIMBAL_DOWN_US};
const RPiActuator g_rpi_mech_action = {RPI_ACTUATORS_ENABLE, 0U, GRIPPER_OPEN_US, GRIPPER_CLOSE_US};
ProtoParser g_rpi_parser;
volatile uint32_t g_rpi_accepted, g_rpi_rejected, g_rpi_unknown;
volatile uint32_t g_rpi_watchdog_trips, g_rpi_tx_frames, g_rpi_tx_dropped;
volatile uint32_t g_rpi_unmapped_actions;
volatile uint8_t g_rpi_mode, g_rpi_online, g_rpi_last_seq;
static volatile uint32_t heartbeat_ms;
static uint32_t rx_epoch, stop_seen, tx_last_ms;
static uint8_t tx_seq, last_servo, last_mech;
static uint8_t have_target;
static int16_t last_v_y, last_v_x, last_omega;
static int16_t last_yaw_trim;
static int8_t lateral_direction;
static double lateral_heading;

void RPiLink_Init(void)
{
  memset(&g_rpi_parser, 0, sizeof g_rpi_parser);
  g_rpi_accepted = g_rpi_rejected = g_rpi_unknown = 0;
  g_rpi_watchdog_trips = g_rpi_tx_frames = g_rpi_tx_dropped = 0;
  g_rpi_unmapped_actions = 0;
  g_rpi_mode = PROTO_STOP;
  g_rpi_online = g_rpi_last_seq = 0;
  heartbeat_ms = 0;
  have_target = 0;
  lateral_direction = 0;
  rx_epoch = 0;
  stop_seen = g_motor_stop_generation;
  tx_last_ms = HAL_GetTick() - RPI_STATE_PERIOD_MS;
  tx_seq = 0;
  last_servo = last_mech = 0;
}
void RPiLink_WatchdogTick(uint32_t now)
{
  if (g_rpi_online && (uint32_t)(now - heartbeat_ms) >= RPI_WATCHDOG_MS) {
    g_rpi_online = 0;
    g_rpi_mode = PROTO_STOP;
    ++g_rpi_watchdog_trips;
    Motor_StopAll();
    g_chassis_serial_active = 0;
  }
}
int RPiLink_DebugMotionAllowed(void)
{
  return !g_rpi_online;
}
static void actuator(const RPiActuator *a, uint8_t action, uint8_t *previous)
{
  uint8_t applied = a->channel == 0U ? g_gripper_state : g_gimbal_state;
  if (action == *previous && (!action || !a->enabled || applied == action))
    return;
  if (!action) {
    *previous = 0;
    return;
  }
  /* Constant mappings/pulses are checked at build time in servo_config.h. */
  if (!a->enabled) {
    *previous = action;
    ++g_rpi_unmapped_actions;
    return;
  }
  HAL_StatusTypeDef result = a->channel == 0U ? Servo_SetGripperState((GripperState)action)
                                              : Servo_SetGimbalState((GimbalState)action);
  if (result != HAL_OK)
    ++g_rpi_unmapped_actions;
  else
    *previous = action; /* A failed application can retry on the next frame. */
}
/* Called under the command lock. A fresh IMU heading is required; a stale
   sample, explicit turn or a new lateral direction releases the old anchor. */
static int16_t lateral_yaw_trim(const proto_motion_t *m, uint32_t motor_ms)
{
  if (m->mode != PROTO_NAV || !m->v_x_mm_s || m->v_y_mm_s || m->omega_mrad_s) {
    lateral_direction = 0;
    return 0;
  }
  uint32_t flags = g_odometry_feedback.flags;
  ChassisPose pose = g_odometry_feedback.pose;
  double yaw_rate = g_odometry_feedback.yaw_rate_rad_s;
  if (!(flags & ODOM_IMU_USED) || (flags & (ODOM_IMU_REJECTED | ODOM_REANCHORED)) ||
      !pose.valid || (uint32_t)(motor_ms - pose.time_ms) > ODOM_STALE_MS ||
      !isfinite(pose.yaw_rad) || !isfinite(yaw_rate)) {
    lateral_direction = 0;
    return 0;
  }
  int8_t direction = m->v_x_mm_s > 0 ? 1 : -1;
  double lateral_mps = fabs((double)m->v_x_mm_s) / 1000.0;
  double trim = -direction * fmin(RPI_LATERAL_HOLD_FF_MAX_RAD_S,
                                  RPI_LATERAL_HOLD_FF_RAD_PER_M * lateral_mps);
  if (lateral_direction != direction) {
    lateral_heading = pose.yaw_rad;
    lateral_direction = direction;
  } else {
    const double pi = 3.14159265358979323846;
    double error = remainder(lateral_heading - pose.yaw_rad, 2.0 * pi);
    trim += RPI_LATERAL_HOLD_KP * error - RPI_LATERAL_HOLD_KD * yaw_rate;
  }
  /* Keep the trim smaller than the lateral wheel contribution so it cannot
     reverse a wheel or turn a tiny lateral request into a spin. */
  double limit = fmin(RPI_LATERAL_HOLD_MAX_RAD_S,
                      RPI_LATERAL_HOLD_MAX_WHEEL_FRACTION * lateral_mps / CHASSIS_YAW_LEVER_M);
  trim = fmin(limit, fmax(-limit, trim));
  return (int16_t)(trim * 1000.0);
}
static void motion(uint8_t type, const uint8_t *p, uint8_t n, void *context)
{
  (void)context;
  if (type != PROTO_TYPE_MOTION) {
    ++g_rpi_unknown;
    return;
  }
  proto_motion_t m;
  if (!Proto_DecodeMotion(p, n, &m)) {
    ++g_rpi_rejected;
    return;
  }
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  MotorStatus s;
  if (Motor_GetStatus(&s) != MOTOR_OK) {
    __set_PRIMASK(key);
    ++g_rpi_rejected;
    return;
  }
  if (!g_rpi_online)
    last_servo = last_mech = 0;
  if (m.mode == PROTO_STOP) {
    /* Idle STOP heartbeats renew the lease without repeatedly flushing debug
       LOG/CLEAR traffic; entering STOP still cancels all active motor clients. */
    if (have_target || s.mode != MOTOR_IDLE || g_chassis_serial_active ||
        g_tuning_state == MOTOR_TUNING_RUNNING || (g_test_state >= 1U && g_test_state <= 3U))
      Motor_StopAll();
    stop_seen = g_motor_stop_generation;
    have_target = 0;
    lateral_direction = 0;
    g_rpi_mode = PROTO_STOP;
    g_chassis_serial_active = 0;
  } else {
    if (s.faults || g_tuning_state == MOTOR_TUNING_RUNNING ||
        (g_test_state >= 1U && g_test_state <= 3U) || (!g_rpi_online && s.mode != MOTOR_IDLE)) {
      __set_PRIMASK(key);
      ++g_rpi_rejected;
      return;
    }
    /* Protocol velocities: forward/right. Chassis axes: forward/left. */
    int16_t trim = lateral_yaw_trim(&m, s.time_ms);
    ChassisVelocity v = {m.v_y_mm_s / 1000.0f, -m.v_x_mm_s / 1000.0f,
                         (m.omega_mrad_s + trim) / 1000.0f};
    MotorResult keep = MOTOR_INVALID;
    if (have_target && m.v_y_mm_s == last_v_y && m.v_x_mm_s == last_v_x &&
        m.omega_mrad_s == last_omega && trim == last_yaw_trim && s.mode == MOTOR_SPEED)
      keep = Motor_KeepAlive();
    if (keep != MOTOR_OK) {
      if (Chassis_SetVelocity(&v) != CHASSIS_OK) {
        __set_PRIMASK(key);
        ++g_rpi_rejected;
        return;
      }
    }
    have_target = 1;
    last_v_y = m.v_y_mm_s;
    last_v_x = m.v_x_mm_s;
    last_omega = m.omega_mrad_s;
    last_yaw_trim = trim;
    g_rpi_mode = m.mode;
    g_chassis_serial_active = 1; /* Also excludes existing manual motor clients. */
  }
  heartbeat_ms = HAL_GetTick();
  g_rpi_last_seq = m.seq;
  g_rpi_online = 1;
  __set_PRIMASK(key);
  ++g_rpi_accepted;
  actuator(&g_rpi_servo_action, m.servo, &last_servo);
  actuator(&g_rpi_mech_action, m.mech, &last_mech);
}
void RPiLink_Service(void)
{
  uint8_t bytes[UART1_RX_READ_MAX];
  uint32_t epoch;
  uint32_t now = HAL_GetTick();
  if (stop_seen != g_motor_stop_generation) {
    stop_seen = g_motor_stop_generation;
    have_target = 0;
    lateral_direction = 0;
    g_rpi_mode = PROTO_STOP;
    last_servo = last_mech = 0;
    (void)UART1_DiscardReceive();
    Proto_Reset(&g_rpi_parser);
  }
  uint16_t n = UART1_ReadStream(bytes, sizeof bytes, &epoch);
  if (epoch != rx_epoch) {
    Proto_Reset(&g_rpi_parser);
    rx_epoch = epoch;
  }
  Proto_Poll(&g_rpi_parser, now);
  if (n)
    Proto_Feed(&g_rpi_parser, bytes, n, now, motion, NULL);
}
static int32_t rounded(double v, double scale, int32_t low, int32_t high)
{
  double n = v * scale;
  if (!isfinite(n))
    return 0;
  if (n >= high)
    return high;
  if (n <= low)
    return low;
  /* Bounds above make the rounded 32-bit conversion safe; no int64 helper. */
  return (int32_t)(n < 0.0 ? n - 0.5 : n + 0.5);
}
void RPiLink_Transmit(void)
{
  UART1_Process();
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - tx_last_ms) < RPI_STATE_PERIOD_MS)
    return;
  tx_last_ms = now;
  MotorSnapshot snapshot;
  ChassisPose pose;
  OdometryFeedback odom;
  if (Motor_GetFeedback(&snapshot) != MOTOR_OK)
    return;
  uint32_t key = __get_PRIMASK(), voltage, sampled;
  uint8_t valid, mode, gripper;
  __disable_irq();
  pose = g_chassis_pose;
  mode = g_rpi_mode;
  odom = g_odometry_feedback;
  voltage = g_d24a_voltage_filtered_mv;
  sampled = g_d24a_voltage_last_sample_ms;
  valid = g_d24a_voltage_valid;
  gripper = g_gripper_state;
  __set_PRIMASK(key);
  double forward = 0, right, w;
  for (unsigned i = 0; i < 4; ++i)
    forward += snapshot.motor[i].control_rpm * MOTOR_MPS_PER_RPM * 0.25;
  right = (-snapshot.motor[0].control_rpm + snapshot.motor[1].control_rpm -
           snapshot.motor[2].control_rpm + snapshot.motor[3].control_rpm) *
          MOTOR_MPS_PER_RPM * 0.25;
  w = (-snapshot.motor[0].control_rpm + snapshot.motor[1].control_rpm +
       snapshot.motor[2].control_rpm - snapshot.motor[3].control_rpm) *
      MOTOR_MPS_PER_RPM / (4.0 * CHASSIS_YAW_LEVER_M);
  if (odom.pose.valid && (odom.flags & ODOM_IMU_USED) &&
      (uint32_t)(snapshot.time_ms - odom.pose.time_ms) <= ODOM_STALE_MS &&
      isfinite(odom.yaw_rate_rad_s))
    w = odom.yaw_rate_rad_s;
  proto_state_t s = {0};
  s.seq = tx_seq;
  s.mode = (uint8_t)((snapshot.faults || snapshot.mode == MOTOR_IDLE) ? PROTO_STOP : mode);
  if (pose.valid && (uint32_t)(snapshot.time_ms - pose.time_ms) <= ODOM_STALE_MS) {
    /* Official frame: x forward, y left (mm), yaw 0.01 deg CCW from the
       heading captured at boot. ChassisPose already uses these axes, so the
       position is published without any swap or sign flip. */
    s.x_mm = rounded(pose.x_m, 1000.0, INT32_MIN, INT32_MAX);
    s.y_mm = rounded(pose.y_m, 1000.0, INT32_MIN, INT32_MAX);
    s.yaw_cdeg = rounded(pose.yaw_rad, 18000.0 / 3.14159265358979323846, INT32_MIN, INT32_MAX);
  }
  s.v_y_mm_s = (int16_t)rounded(forward, 1000.0, INT16_MIN, INT16_MAX);
  s.v_x_mm_s = (int16_t)rounded(right, 1000.0, INT16_MIN, INT16_MAX);
  s.omega_mrad_s = (int16_t)rounded(w, 1000.0, INT16_MIN, INT16_MAX);
  if (valid && (uint32_t)(HAL_GetTick() - sampled) <= VOLTAGE_STALE_MS)
    s.voltage_mv = (uint16_t)(voltage > UINT16_MAX ? UINT16_MAX : voltage);
  /* User-selected semantics: applied code state, without position sensors. */
  s.flags = gripper == GRIPPER_CLOSE ? 1U : (gripper == GRIPPER_OPEN ? 2U : 0U);
  uint8_t frame[29];
  (void)Proto_EncodeState(&s, frame);
  if (UART1_SendAsync(frame, sizeof frame) == HAL_OK) {
    ++g_rpi_tx_frames;
    ++tx_seq;
  } else
    ++g_rpi_tx_dropped;
}
