#include "rpi_link.h"
#include "control_uart.h"
#include "motor_driver.h"
#include "motor_feedback.h"
#include "motor_tuning_example.h"
#include "chassis_command.h"
#include "chassis_serial.h"
#include "fused_odometry.h"
#include "servo.h"
#include "s288_servo.h"
#include <limits.h>
#include <math.h>
#include <string.h>
#ifdef UART_HOST_TEST
#include "mock_rpi_platform.h"
uint8_t GPIO_ReadStartKeys(void);
uint8_t GPIO_ReadDipSwitches(void);
#else
#include "voltage_monitor.h"
#include "gpio.h"
#endif

const RPiActuator g_rpi_servo_action = {RPI_ACTUATORS_ENABLE, 1U, GIMBAL_UP_US, GIMBAL_DOWN_US};
const RPiActuator g_rpi_mech_action = {RPI_ACTUATORS_ENABLE, 0U, GRIPPER_CLOSE_US, GRIPPER_OPEN_US};
ProtoParser g_rpi_parser;
volatile uint32_t g_rpi_accepted, g_rpi_rejected, g_rpi_unknown;
volatile uint32_t g_rpi_watchdog_trips, g_rpi_tx_frames, g_rpi_tx_dropped;
volatile uint32_t g_rpi_unmapped_actions;
volatile uint8_t g_rpi_mode, g_rpi_online, g_rpi_last_seq;
static volatile uint32_t heartbeat_ms;
static uint32_t rx_epoch, stop_seen, tx_last_ms;
static uint8_t tx_seq, last_servo, last_mech;
static uint8_t have_target;
static volatile uint8_t nav_stream;
static volatile uint32_t nav_session;
static volatile uint32_t nav_motion_stamp;
static uint32_t nav_epoch;
static int16_t last_v_y, last_v_x, last_omega;
static int16_t last_yaw_trim;
static int8_t lateral_direction;
static double lateral_heading;

/* Service publishes a single aligned word. Zero means no outstanding start.
 * Bits 0..7 sequence, 8..9 buttons, 16..19 DIP snapshot. */
static volatile uint32_t start_event;
static uint8_t key_sample, key_held, start_seq;
static uint32_t key_since, sent_event, start_last_ms;

static void poll_start(uint32_t now)
{
  uint8_t keys = GPIO_ReadStartKeys();
  if (keys != key_sample) {
    key_sample = keys;
    key_since = now;
    return;
  }
  if ((uint32_t)(now - key_since) < START_KEY_DEBOUNCE_MS)
    return;
  if (!keys) {
    key_held = 0;
    return;
  }
  if (key_held)
    return;
  key_held = 1;
  if (!start_event && Servo_SetArmState(ARM_UP) == HAL_OK) {
    uint8_t dip = GPIO_ReadDipSwitches();
    start_event = ++start_seq | ((uint32_t)keys << 8) | ((uint32_t)dip << 16);
  }
}

/* Use gaps between state frames. Busy DMA leaves the event due for retry. */
static void transmit_start(uint32_t now)
{
  uint32_t event = start_event;
  if (!event || (event == sent_event && (uint32_t)(now - start_last_ms) < RPI_START_RETRY_MS))
    return;
  uint8_t frame[PROTO_START_FRAME_SIZE];
  size_t n = Proto_EncodeStart((uint8_t)event, (uint8_t)(event >> 8), (uint8_t)(event >> 16), frame);
  if (n && event == start_event && UART1_SendAsync(frame, (uint16_t)n) == HAL_OK) {
    sent_event = event;
    start_last_ms = now;
  }
}

void RPiLink_Init(void)
{
  start_event = sent_event = start_last_ms = key_since = 0;
  key_sample = key_held = start_seq = 0;
  memset(&g_rpi_parser, 0, sizeof g_rpi_parser);
  g_rpi_accepted = g_rpi_rejected = g_rpi_unknown = 0;
  g_rpi_watchdog_trips = g_rpi_tx_frames = g_rpi_tx_dropped = 0;
  g_rpi_unmapped_actions = 0;
  g_rpi_mode = PROTO_STOP;
  g_rpi_online = g_rpi_last_seq = 0;
  heartbeat_ms = 0;
  have_target = 0;
  nav_stream = 0;
  nav_session = nav_epoch = 0;
  nav_motion_stamp = 0;
  lateral_direction = 0;
  rx_epoch = 0;
  stop_seen = g_motor_stop_generation;
  tx_last_ms = HAL_GetTick() - RPI_STATE_PERIOD_MS;
  tx_seq = 0;
  last_servo = last_mech = 0;
}
void RPiLink_WatchdogTick(uint32_t now)
{
  if (g_rpi_online && ((uint32_t)(now - heartbeat_ms) >= RPI_WATCHDOG_MS ||
      (nav_stream && g_rpi_mode == PROTO_NAV &&
       (uint32_t)(now - nav_motion_stamp) > RPI_NAV_FEEDBACK_MAX_MS))) {
    g_rpi_online = 0;
    g_rpi_mode = PROTO_STOP;
    nav_session = 0;
    nav_stream = 0;
    ++g_rpi_watchdog_trips;
    Motor_StopAll();
#if S288_ENABLE
    S288_OnWatchdogTrip();
#endif
    g_chassis_serial_active = 0;
  }
}
int RPiLink_DebugMotionAllowed(void)
{
  return !g_rpi_online;
}
static void actuator(const RPiActuator *a, uint8_t action, uint8_t *previous)
{
  /* The v3 gripper wire values differ from the servo driver and SWD states. */
  static const uint8_t gripper_state[] = {
    [PROTO_MECH_HOLD] = 0, [PROTO_CLOSE] = GRIPPER_CLOSE, [PROTO_OPEN] = GRIPPER_OPEN
  };
  uint8_t requested = a->channel == 0U ? gripper_state[action] : action;
  uint8_t applied = a->channel == 0U ? g_gripper_state : g_gimbal_state;
  if (action == *previous && (!action || !a->enabled || applied == requested))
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
  HAL_StatusTypeDef result = a->channel == 0U ? Servo_SetGripperState((GripperState)requested)
                                              : Servo_SetGimbalState((GimbalState)requested);
  if (result != HAL_OK)
    ++g_rpi_unmapped_actions;
  else
    *previous = action; /* A failed application can retry on the next frame. */
}
/* Called under the command lock. A fresh IMU heading is required; a stale
   sample, explicit turn or a new lateral direction releases the old anchor. */
static int16_t lateral_yaw_trim(const proto_motion_t *m, uint32_t motor_ms)
{
  if (!RPI_LATERAL_HOLD_ENABLE || m->mode != PROTO_NAV ||
      !m->v_x_mm_s || m->v_y_mm_s || m->omega_mrad_s) {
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
static int nav_ready(const volatile OdometryFeedback *odom, uint32_t motor_ms, uint32_t faults)
{
  uint32_t required = ODOM_IMU_USED | ODOM_BIAS_READY | ODOM_GYRO_VALID;
  uint32_t age = motor_ms - odom->pose.time_ms;
  return !faults && odom->pose.valid && age <= ODOM_STALE_MS &&
         (odom->flags & required) == required &&
         !(odom->flags & (ODOM_IMU_REJECTED | ODOM_REANCHORED)) &&
         age <= RPI_NAV_IMU_MAX_MS && odom->imu_age_ms <= RPI_NAV_IMU_MAX_MS - age &&
         odom->gyro_age_ms <= RPI_NAV_IMU_MAX_MS - age &&
         isfinite(odom->pose.x_m) && isfinite(odom->pose.y_m) &&
         isfinite(odom->pose.yaw_rad) && isfinite(odom->gyro_yaw_rate_rad_s);
}
/* Called with IRQs masked after the STOP has been applied. The fresh snapshot
   still has to show all four wheels idle, including their measured speeds. */
static int nav_still(void)
{
  MotorSnapshot snapshot;
  return (g_odometry_feedback.flags & ODOM_STATIONARY) &&
         Motor_GetFeedback(&snapshot) == MOTOR_OK &&
         MotorFeedback_IsStopped(&snapshot, ODOM_RESET_MAX_RPM);
}
static void motion(uint8_t type, const uint8_t *p, uint8_t n, void *context)
{
  (void)context;
  int guarded = type == PROTO_TYPE_NAV_COMMAND;
  if (!guarded && type != PROTO_TYPE_MOTION) {
    ++g_rpi_unknown;
    return;
  }
  proto_motion_t m;
  ProtoNavCommand nav = {0};
  if (!(guarded ? Proto_DecodeNavCommand(p, n, &m, &nav) : Proto_DecodeMotion(p, n, &m))) {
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
  uint32_t now = HAL_GetTick();
  if (!guarded && g_rpi_online && nav_stream && m.mode != PROTO_STOP) {
    __set_PRIMASK(key);
    ++g_rpi_rejected;
    return;
  }
  int arm = guarded && nav.flags == PROTO_NAV_ARM;
  int nav_current = guarded && nav.session && nav.epoch == g_chassis_pose_epoch &&
                    (uint32_t)(now - nav.stamp_ms) <= RPI_NAV_FEEDBACK_MAX_MS &&
                    nav_ready(&g_odometry_feedback, s.time_ms, s.faults);
  if (guarded && m.mode == PROTO_NAV &&
      (!nav_current || nav.session != nav_session || nav.epoch != nav_epoch ||
       (int32_t)m.v_x_mm_s * m.v_x_mm_s + (int32_t)m.v_y_mm_s * m.v_y_mm_s >
           RPI_NAV_MAX_MM_S * RPI_NAV_MAX_MM_S ||
       m.omega_mrad_s < -RPI_NAV_MAX_MRAD_S || m.omega_mrad_s > RPI_NAV_MAX_MRAD_S)) {
    __set_PRIMASK(key);
    ++g_rpi_rejected;
    return;
  }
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
    if (!guarded || !nav.session || arm) {
      nav_session = 0;
      if (arm && nav_current && s.mode == MOTOR_IDLE && nav_still()) {
        nav_session = nav.session;
        nav_epoch = nav.epoch;
      }
    }
  } else {
    if (s.faults || g_tuning_state == MOTOR_TUNING_RUNNING ||
        (g_test_state >= 1U && g_test_state <= 3U) || (!g_rpi_online && s.mode != MOTOR_IDLE)) {
      __set_PRIMASK(key);
      ++g_rpi_rejected;
      return;
    }
    /* Protocol velocities: forward/right. Chassis axes: forward/left. */
    /* The PC already closes the yaw loop on guarded commands. */
    int16_t trim = guarded ? 0 : lateral_yaw_trim(&m, s.time_ms);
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
    if (m.v_y_mm_s || m.v_x_mm_s || m.omega_mrad_s)
      start_event = 0;
    have_target = 1;
    last_v_y = m.v_y_mm_s;
    last_v_x = m.v_x_mm_s;
    last_omega = m.omega_mrad_s;
    last_yaw_trim = trim;
    if (guarded)
      nav_motion_stamp = nav.stamp_ms;
    g_rpi_mode = m.mode;
    g_chassis_serial_active = 1; /* Also excludes existing manual motor clients. */
  }
  if (!guarded)
    nav_session = 0;
  nav_stream = (uint8_t)guarded;
  heartbeat_ms = now;
  g_rpi_last_seq = m.seq;
  g_rpi_online = 1;
  __set_PRIMASK(key);
  ++g_rpi_accepted;
  /* Discovery and arm frames never move an actuator. */
  if (guarded && (nav.flags != PROTO_NAV_ACTUATORS || !nav_current || nav.session != nav_session))
    return;
  actuator(&g_rpi_servo_action, m.servo, &last_servo);
  actuator(&g_rpi_mech_action, m.mech, &last_mech);
#if RPI_GIMBAL_DEG_ENABLE && S288_ENABLE
  /* Decoder validates 0..300 degrees. PB11 is the independent PM25S arm. */
  S288_SetTargetDeg(m.gimbal_deg);
#endif
}
void RPiLink_Service(void)
{
  uint8_t bytes[UART1_RX_READ_MAX];
  uint32_t epoch;
  uint32_t now = HAL_GetTick();
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (nav_session) {
    MotorStatus s;
    if (nav_epoch != g_chassis_pose_epoch || Motor_GetStatus(&s) != MOTOR_OK ||
        !nav_ready(&g_odometry_feedback, s.time_ms, s.faults)) {
      nav_session = 0;
      if (g_rpi_mode != PROTO_STOP) {
        Motor_StopAll();
        g_chassis_serial_active = 0;
      }
    }
  }
  __set_PRIMASK(key);
  if (stop_seen != g_motor_stop_generation) {
    stop_seen = g_motor_stop_generation;
    have_target = 0;
    nav_session = 0;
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
  poll_start(now);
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
  if ((uint32_t)(now - tx_last_ms) < RPI_STATE_PERIOD_MS) {
    transmit_start(now);
    return;
  }
  tx_last_ms = now;
  MotorSnapshot snapshot;
  ChassisPose pose;
  OdometryFeedback odom;
  ProtoNavState nav;
  uint32_t key = __get_PRIMASK(), voltage, sampled;
  uint8_t valid;
  __disable_irq();
  /* The higher-priority service task may otherwise publish a pose newer than
     the sampled motor time, spuriously revoking a live navigation session. */
  if (Motor_GetFeedback(&snapshot) != MOTOR_OK) {
    __set_PRIMASK(key);
    return;
  }
  pose = g_chassis_pose;
  odom = g_odometry_feedback;
  uint8_t extended = nav_stream;
  nav = (ProtoNavState){nav_session, g_chassis_pose_epoch, now, odom.flags,
                        snapshot.faults, 0, g_rpi_mode};
  voltage = g_d24a_voltage_filtered_mv;
  sampled = g_d24a_voltage_last_sample_ms;
  valid = g_d24a_voltage_valid;
  __set_PRIMASK(key);
  double forward = 0, wheel[4];
  for (unsigned i = 0; i < 4; ++i) {
    wheel[i] = snapshot.motor[i].control_rpm * MOTOR_MPS_PER_RPM;
    forward += wheel[i] * 0.25;
  }
  double right = -Chassis_Left(wheel);
  double w = Chassis_Yaw(wheel);
  if (odom.pose.valid && (odom.flags & ODOM_IMU_USED) &&
      (uint32_t)(snapshot.time_ms - odom.pose.time_ms) <= ODOM_STALE_MS &&
      isfinite(odom.yaw_rate_rad_s))
    w = odom.yaw_rate_rad_s;
  proto_state_t s = {0};
  s.seq = tx_seq;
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
  s.stamp_ms = now;
#if S288_ENABLE
  s.servo_cdeg = S288_GetServoCdeg(now);
#else
  s.servo_cdeg = PROTO_SERVO_CDEG_UNKNOWN;
#endif
  uint8_t frame[PROTO_NAV_STATE_FRAME_SIZE];
  size_t length;
  if (extended) {
    if (nav_ready(&odom, snapshot.time_ms, snapshot.faults)) {
      nav.status = PROTO_NAV_READY;
      /* The PC differentiator uses physical gyro rate, without the discrete
         attitude innovation or a slipping wheel's angular-rate estimate. */
      s.omega_mrad_s = (int16_t)rounded(odom.gyro_yaw_rate_rad_s, 1000.0, INT16_MIN, INT16_MAX);
      if ((odom.flags & ODOM_STATIONARY) && MotorFeedback_IsStopped(&snapshot, ODOM_RESET_MAX_RPM))
        nav.status |= PROTO_NAV_STILL;
    } else
      nav.session = 0;
    length = Proto_EncodeNavState(&s, &nav, frame);
  } else
    length = Proto_EncodeState(&s, frame);
  if (UART1_SendAsync(frame, (uint16_t)length) == HAL_OK) {
    ++g_rpi_tx_frames;
    ++tx_seq;
  } else
    ++g_rpi_tx_dropped;
}
