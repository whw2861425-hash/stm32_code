#include "rpi_link.h"
#include "control_uart.h"
#include "motor_driver.h"
#include "chassis_command.h"
#include "fused_odometry.h"
#include "servo_config.h"
#include "servo.h"
#include "s288_servo.h"
#include <limits.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
uint32_t uart_mock_time,uart_mock_mask,uart_mock_ipsr;
volatile uint32_t g_d24a_voltage_filtered_mv,g_d24a_voltage_last_sample_ms;
volatile uint8_t g_d24a_voltage_valid;
volatile uint32_t g_motor_stop_generation,g_tuning_state,g_test_state;
volatile uint8_t g_chassis_serial_active;
volatile uint8_t g_gripper_state,g_gimbal_state;
volatile ChassisPose g_chassis_pose;
volatile uint32_t g_chassis_pose_epoch;
volatile OdometryFeedback g_odometry_feedback;
static MotorSnapshot feedback;
static unsigned stops,updates,renewals,servo_calls,tx_calls;
static uint8_t incoming[512],tx[PROTO_NAV_STATE_FRAME_SIZE];static uint16_t pending;
static uint32_t epoch;static HAL_StatusTypeDef send_result=HAL_OK;
static ChassisVelocity target;
static uint16_t servo_pulse[SERVO_COUNT];
static HAL_StatusTypeDef servo_result=HAL_OK;
static unsigned s288_set_calls, s288_wd_calls;
static int16_t s288_last_deg;
static int16_t mock_s288_cdeg = PROTO_SERVO_CDEG_UNKNOWN;
void S288_SetTargetDeg(int16_t deg) { ++s288_set_calls; s288_last_deg = deg; }
void S288_OnWatchdogTrip(void) { ++s288_wd_calls; }
int16_t S288_GetServoCdeg(uint32_t now_ms) { (void)now_ms; return mock_s288_cdeg; }
MotorResult Motor_GetStatus(MotorStatus *s)
{ *s=(MotorStatus){feedback.time_ms,feedback.faults,0,feedback.mode};return MOTOR_OK; }
MotorResult Motor_GetFeedback(MotorSnapshot *s) { *s=feedback;return MOTOR_OK; }
void Motor_StopAll(void) { ++stops;++g_motor_stop_generation;feedback.mode=MOTOR_IDLE; }
MotorResult Motor_KeepAlive(void) { ++renewals;return MOTOR_OK; }
MotorResult Motor_SetTargetsMPS(const float wheels[MOTOR_COUNT])
{
  target=(ChassisVelocity){(wheels[0]+wheels[1]+wheels[2]+wheels[3])*0.25f,
      (-wheels[0]+wheels[1]-wheels[2]+wheels[3])*0.25f,
      (-wheels[0]-wheels[1]+wheels[2]+wheels[3])/(4.0f*CHASSIS_YAW_LEVER_M)};
  ++updates;feedback.mode=MOTOR_SPEED;return MOTOR_OK;
}
HAL_StatusTypeDef Servo_SetPulseUs(uint8_t channel,uint16_t us)
{ assert(channel<SERVO_COUNT);++servo_calls;if(servo_result==HAL_OK)servo_pulse[channel]=us;return servo_result; }
HAL_StatusTypeDef Servo_SetGripperState(GripperState state)
{ HAL_StatusTypeDef r=Servo_SetPulseUs(0,state==GRIPPER_OPEN?GRIPPER_OPEN_US:GRIPPER_CLOSE_US);if(r==HAL_OK)g_gripper_state=(uint8_t)state;return r; }
HAL_StatusTypeDef Servo_SetGimbalState(GimbalState state)
{ HAL_StatusTypeDef r=Servo_SetPulseUs(1,state==GIMBAL_UP?GIMBAL_UP_US:GIMBAL_DOWN_US);if(r==HAL_OK)g_gimbal_state=(uint8_t)state;return r; }
uint32_t UART1_DiscardReceive(void) { pending=0;return ++epoch; }
uint16_t UART1_ReadStream(uint8_t *p,uint16_t cap,uint32_t *e)
{ uint16_t n=pending<cap?pending:cap;memcpy(p,incoming,n);pending-=n;memmove(incoming,incoming+n,pending);*e=epoch;return n; }
static uint8_t keys, dip;
static unsigned arm_calls;
uint8_t GPIO_ReadStartKeys(void) { return keys; }
uint8_t GPIO_ReadDipSwitches(void) { return dip; }
HAL_StatusTypeDef Servo_SetArmState(ArmState state)
{
  assert(state == ARM_UP);
  ++arm_calls;
  return Servo_SetPulseUs(SERVO_ARM, ARM_UP_US);
}
void UART1_Process(void) {}
HAL_StatusTypeDef UART1_SendAsync(const uint8_t *p,uint16_t n)
{ assert(n==PROTO_START_FRAME_SIZE || n==PROTO_STATE_FRAME_SIZE || n==PROTO_NAV_STATE_FRAME_SIZE);memcpy(tx,p,n);++tx_calls;return send_result; }
static uint16_t frame(uint8_t *p,uint8_t seq,uint8_t mode,int16_t v,int16_t x,int16_t w,uint8_t servo,uint8_t mech)
{
  p[0]=0xAA;p[1]=0x55;p[2]=0x10;p[3]=PROTO_MOTION_PAYLOAD_SIZE;p[4]=seq;p[5]=mode;
  p[6]=(uint8_t)v;p[7]=(uint8_t)((uint16_t)v>>8);p[8]=(uint8_t)x;p[9]=(uint8_t)((uint16_t)x>>8);
  p[10]=(uint8_t)w;p[11]=(uint8_t)((uint16_t)w>>8);
  p[12]=servo;p[13]=mech;p[14]=(uint8_t)150;p[15]=(uint8_t)(150>>8);
  uint16_t crc=proto_crc16(p+2,PROTO_MOTION_PAYLOAD_SIZE+2U);
  p[16]=(uint8_t)crc;p[17]=(uint8_t)(crc>>8);return PROTO_MOTION_FRAME_SIZE;
}
static void send(uint8_t seq,uint8_t mode,int16_t v,int16_t w,uint8_t servo,uint8_t mech)
{ assert(!pending);pending=frame(incoming,seq,mode,v,0,w,servo,mech);RPiLink_Service(); }
static void send_axes(uint8_t seq,uint8_t mode,int16_t forward,int16_t right,int16_t yaw)
{ assert(!pending);pending=frame(incoming,seq,mode,forward,right,yaw,0,0);RPiLink_Service(); }
static void reset(void)
{
  keys=dip=arm_calls=0;
  feedback=(MotorSnapshot){0};g_test_state=g_tuning_state=0;pending=0;epoch=0;
  uart_mock_time=100;RPiLink_Init();stops=updates=renewals=servo_calls=tx_calls=0;
  send_result=HAL_OK;g_chassis_pose=(ChassisPose){0};g_odometry_feedback=(OdometryFeedback){0};
  g_chassis_serial_active=0;servo_result=HAL_OK;memset(servo_pulse,0,sizeof servo_pulse);
  g_gripper_state=GRIPPER_OPEN;g_gimbal_state=GIMBAL_UP;
  g_chassis_pose_epoch=0;
  s288_set_calls=s288_wd_calls=0;s288_last_deg=0;mock_s288_cdeg=PROTO_SERVO_CDEG_UNKNOWN;
}
static void send_nav(uint8_t mode, int16_t forward, int16_t right, uint32_t session,
                     uint32_t generation, uint32_t stamp, uint8_t flags)
{
  assert(!pending);
  (void)frame(incoming, 42, mode, forward, right, 0, PROTO_UP, PROTO_OPEN);
  incoming[2] = PROTO_TYPE_NAV_COMMAND;
  incoming[3] = PROTO_NAV_COMMAND_PAYLOAD_SIZE;
  const uint32_t fields[] = {session, generation, stamp};
  for (unsigned i = 0; i < 3; ++i)
    for (unsigned j = 0; j < 4; ++j)
      incoming[16 + 4*i + j] = (uint8_t)(fields[i] >> (8*j));
  incoming[28] = flags;
  uint16_t crc = proto_crc16(incoming + 2, PROTO_NAV_COMMAND_PAYLOAD_SIZE + 2U);
  incoming[29] = (uint8_t)crc;
  incoming[30] = (uint8_t)(crc >> 8);
  pending = PROTO_NAV_COMMAND_PAYLOAD_SIZE + 6U;
  RPiLink_Service();
}
static void nav_ready(void)
{
  feedback.time_ms = uart_mock_time;
  g_odometry_feedback = (OdometryFeedback){.pose={0,0,0,feedback.time_ms,1},
    .flags=ODOM_IMU_USED | ODOM_BIAS_READY | ODOM_GYRO_VALID | ODOM_STATIONARY};
  g_chassis_pose = g_odometry_feedback.pose;
}
static int32_t i32(const uint8_t *p)
{ uint32_t u=(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);int32_t v;memcpy(&v,&u,4);return v; }
static int16_t i16(const uint8_t *p)
{ uint16_t u=(uint16_t)(p[0]|((uint16_t)p[1]<<8));int16_t v;memcpy(&v,&u,2);return v; }
int main(void)
{
  reset();assert(!g_rpi_online && g_rpi_mode==PROTO_STOP);
  send(0,PROTO_NAV,100,0,0,0);assert(updates==1 && g_rpi_accepted==1);
  assert(g_gripper_state==GRIPPER_OPEN && g_gimbal_state==GIMBAL_UP);
  send(1,PROTO_STOP,32767,-32768,0,0);assert(stops==1 && g_rpi_online && !RPiLink_DebugMotionAllowed());
  send(2,PROTO_NAV,100,-50,0,0);assert(updates==2 && fabsf(target.vx_mps-.1f)<1e-6 && target.vy_mps==0 && fabsf(target.yaw_rad_s+.05f)<1e-6);
  puts("RPI PASS 01 direct NAV after boot, forced-zero STOP speeds and body-forward command conversion");
  send(3,PROTO_NAV,100,-50,0,0);assert(updates==2 && renewals==1 && g_rpi_mode==PROTO_NAV);
  send(255,PROTO_NAV,300,800,0,0);send(0,PROTO_NAV,300,800,0,0);
  assert(updates==3 && renewals==2 && g_rpi_last_seq==0);
  puts("RPI PASS 02 duplicate target renewals, mode changes and sequence wrap");
  unsigned valid=g_rpi_accepted;
  send(1,PROTO_NAV,1400,0,3,0);send(1,PROTO_NAV,0,-6500,0,3);send(1,4,0,0,0,0);
  const uint8_t v3_motion[]={0xAA,0x55,0x10,11,1,1,100,0,0xEC,0xFF,0xCE,0xFF,1,2,90,0xA7,0xC5};
  memcpy(incoming,v3_motion,sizeof v3_motion);pending=sizeof v3_motion;RPiLink_Service();
  pending=frame(incoming,2,PROTO_NAV,100,0,0,0,0);
  incoming[14]=(uint8_t)301;incoming[15]=(uint8_t)(301>>8);
  uint16_t bad_angle_crc=proto_crc16(incoming+2,PROTO_MOTION_PAYLOAD_SIZE+2U);
  incoming[16]=(uint8_t)bad_angle_crc;incoming[17]=(uint8_t)(bad_angle_crc>>8);
  RPiLink_Service();
  pending=frame(incoming,2,PROTO_NAV,100,0,0,0,0);
  incoming[14]=0xFF;incoming[15]=0xFF; /* -1 rejected */
  bad_angle_crc=proto_crc16(incoming+2,PROTO_MOTION_PAYLOAD_SIZE+2U);
  incoming[16]=(uint8_t)bad_angle_crc;incoming[17]=(uint8_t)(bad_angle_crc>>8);
  RPiLink_Service();
  assert(g_rpi_accepted==valid);
  pending=frame(incoming,2,PROTO_NAV,1,0,1,0,0);incoming[16]^=1;RPiLink_Service();
  assert(g_rpi_accepted==valid && g_rpi_parser.crc_errors);
  uart_mock_time=299;RPiLink_WatchdogTick(uart_mock_time);assert(g_rpi_online);
  uart_mock_time=300;RPiLink_WatchdogTick(uart_mock_time);assert(!g_rpi_online && g_rpi_watchdog_trips==1 && feedback.mode==MOTOR_IDLE);
  RPiLink_WatchdogTick(301);assert(g_rpi_watchdog_trips==1);
  puts("RPI PASS 03 CRC, invalid fields and v2 frames never refresh the independent 200ms deadline");
  RPiLink_Service();send(3,PROTO_NAV,100,0,0,0);assert(g_rpi_accepted==valid+1);
  send(4,PROTO_STOP,0,0,0,0);send(5,PROTO_NAV,100,0,0,0);assert(g_rpi_mode==PROTO_NAV);
  Motor_StopAll();RPiLink_Service();valid=g_rpi_accepted;send(6,PROTO_NAV,100,0,0,0);assert(g_rpi_accepted==valid+1);
  send(7,PROTO_STOP,0,0,0,0);send(8,PROTO_NAV,100,0,0,0);assert(g_rpi_mode==PROTO_NAV);
  puts("RPI PASS 04 timeout/debug stop cancels queued commands; subsequent fresh NAV needs no private handshake");
  reset();pending=frame(incoming,0,PROTO_STOP,0,0,0,0,0);pending+=frame(incoming+pending,1,PROTO_NAV,100,0,0,0,0);
  RPiLink_Service();assert(updates==1 && g_rpi_accepted==2 && g_rpi_mode==PROTO_NAV);
  puts("RPI PASS 05 coalesced STOP then NAV processed in wire order");
  reset();send(1,PROTO_STOP,0,0,0,0);feedback.faults=4;send(2,PROTO_NAV,10,0,0,0);assert(!updates);
  feedback.faults=0;g_test_state=1;send(3,PROTO_NAV,10,0,0,0);assert(!updates);g_test_state=0;
  puts("RPI PASS 06 motor faults and an active manual client prevent motion");
  reset();send(1,PROTO_STOP,0,0,PROTO_UP,PROTO_OPEN);send(2,PROTO_STOP,0,0,PROTO_UP,PROTO_OPEN);
  assert(servo_calls == (RPI_ACTUATORS_ENABLE ? 2U : 0U));
  unsigned actuator_base=servo_calls;
#if RPI_ACTUATORS_ENABLE
  assert(!g_rpi_unmapped_actions);
  assert(servo_pulse[1]==GIMBAL_UP_US && servo_pulse[0]==GRIPPER_OPEN_US);
  send(3,PROTO_STOP,0,0,PROTO_DOWN,PROTO_CLOSE);
  assert(servo_calls==actuator_base+2 && servo_pulse[1]==GIMBAL_DOWN_US && servo_pulse[0]==GRIPPER_CLOSE_US);
  send(4,PROTO_STOP,0,0,0,0);assert(servo_calls==actuator_base+2); /* zero holds current pulse */
  servo_result=HAL_ERROR;send(5,PROTO_STOP,0,0,PROTO_UP,PROTO_OPEN);
  assert(servo_calls==actuator_base+4 && g_rpi_unmapped_actions==2);
  servo_result=HAL_OK;send(6,PROTO_STOP,0,0,PROTO_UP,PROTO_OPEN);
  assert(servo_calls==actuator_base+6 && servo_pulse[1]==GIMBAL_UP_US && servo_pulse[0]==GRIPPER_OPEN_US);
  RPiLink_WatchdogTick(uart_mock_time+200);RPiLink_Service();send(7,PROTO_STOP,0,0,PROTO_UP,PROTO_OPEN);
  assert(servo_calls==actuator_base+8); /* reconnect reapplies the same explicit actions */
  puts("RPI PASS 07 configured actuator mapping, deduplication, hold, failed-action retry and reconnect");
#else
  assert(servo_calls==actuator_base && g_rpi_unmapped_actions==2);
  assert(!g_rpi_servo_action.enabled && g_rpi_servo_action.channel==1 && !g_rpi_mech_action.enabled && g_rpi_mech_action.channel==0);
  puts("RPI PASS 07 compile-time actuator disable prevents all output requests");
#endif
  reset();uint8_t partial[PROTO_MOTION_FRAME_SIZE];frame(partial,1,PROTO_STOP,0,0,0,0,0);
  memcpy(incoming,partial,7);pending=7;RPiLink_Service();++epoch;
  pending=sizeof partial-7;memcpy(incoming,partial+7,pending);RPiLink_Service();assert(!g_rpi_accepted);
  send(2,PROTO_STOP,0,0,0,0);assert(g_rpi_accepted==1);
  puts("RPI PASS 08 UART continuity gaps cannot splice a valid command");
  reset();uart_mock_time=UINT32_MAX-100;send(1,PROTO_STOP,0,0,0,0);
  RPiLink_WatchdogTick(98);assert(g_rpi_online);RPiLink_WatchdogTick(99);assert(!g_rpi_online);
  puts("RPI PASS 09 watchdog uint32 wrap boundary");
  reset();feedback.time_ms=100;g_chassis_pose=(ChassisPose){2.85,-.15,-.7853981633974483,100,1};
  g_d24a_voltage_valid=1;g_d24a_voltage_last_sample_ms=100;g_d24a_voltage_filtered_mv=12000;
  mock_s288_cdeg=9000;
  RPiLink_Transmit();assert(tx_calls==1 && tx[0]==0xAA && tx[2]==0x11 && tx[3]==27);
  assert(i32(tx+5)==2850 && i32(tx+9)==-150 && i32(tx+13)==-4500 && i16(tx+19)==0);
  assert((tx[23]|((unsigned)tx[24]<<8))==12000 && (uint32_t)i32(tx+25)==100U && i16(tx+29)==9000);
  assert(proto_crc16(tx+2,29)==(tx[31]|((unsigned)tx[32]<<8)));
  RPiLink_Transmit();assert(tx_calls==1);uart_mock_time+=19;RPiLink_Transmit();assert(tx_calls==1);
  ++uart_mock_time;RPiLink_Transmit();assert(tx_calls==2 && tx[4]==1);
  puts("RPI PASS 10 active boot telemetry, forward/left position, retained heading zero and 50Hz pacing");
  uart_mock_time+=20;send_result=HAL_BUSY;RPiLink_Transmit();assert(g_rpi_tx_dropped==1);
  uart_mock_time+=20;send_result=HAL_OK;RPiLink_Transmit();assert(tx[4]==2);
  uart_mock_time=300;RPiLink_Transmit();assert(tx[23]==0 && tx[24]==0);
  g_chassis_pose=(ChassisPose){NAN,INFINITY,NAN,feedback.time_ms,1};uart_mock_time+=20;RPiLink_Transmit();assert(i32(tx+5)==0 && i32(tx+9)==0 && i32(tx+13)==0);
  puts("RPI PASS 11 busy TX does not consume sequence, stale ADC and nonfinite pose are bounded");
  reset();feedback.time_ms=100;for(unsigned i=0;i<4;++i) feedback.motor[i].control_rpm=.1f/MOTOR_MPS_PER_RPM;
  RPiLink_Transmit();assert(i16(tx+17)==100 && i16(tx+19)==0);
  uart_mock_time+=20;for(unsigned i=0;i<4;++i) feedback.motor[i].control_rpm=(i>=2?.2f:-.2f)*CHASSIS_YAW_LEVER_M/MOTOR_MPS_PER_RPM;
  RPiLink_Transmit();assert(i16(tx+17)==0 && i16(tx+21)==200);
  puts("RPI PASS 12 measured wheel inverse kinematics for current forward speed and yaw rate at v3 offsets");
  assert(!uart_mock_mask);
  reset();send(1,PROTO_STOP,0,0,0,0);unsigned generation=g_motor_stop_generation;
  send(2,PROTO_STOP,0,0,0,0);assert(g_motor_stop_generation==generation && g_rpi_accepted==2);
  puts("RPI PASS 13 idle STOP heartbeat does not repeatedly flush debug recording commands");
  reset();feedback.time_ms=100;g_odometry_feedback=(OdometryFeedback){.pose={0,0,0,100,1},.yaw_rate_rad_s=.3,.flags=ODOM_IMU_USED};
  RPiLink_Transmit();assert(i16(tx+21)==300 && tx[3]==27 && i16(tx+29)==PROTO_SERVO_CDEG_UNKNOWN);
  puts("RPI PASS 14 fresh fused angular rate uses the v4 27-byte state format with 0x7FFF fallback");
  reset();send(0,PROTO_STOP,0,0,0,0);
  send(1,PROTO_NAV,1000,0,0,0);send(2,PROTO_NAV,-1000,0,0,0);
  send(3,PROTO_NAV,0,6000,0,0);send(4,PROTO_NAV,0,-6000,0,0);
  assert(updates==4 && g_rpi_accepted==5);
  valid=g_rpi_accepted;
  for (int sign=-1;sign<=1;sign+=2) {
    send(5,PROTO_NAV,(int16_t)(sign*1000),2000,1,1);
    send(6,PROTO_NAV,(int16_t)(sign*1000),-2000,1,1);
  }
  send(7,PROTO_NAV,INT16_MIN,0,1,1);send(8,PROTO_NAV,0,INT16_MAX,1,1);
  assert(g_rpi_accepted==valid+4 && updates==8 && g_rpi_rejected==2);
  assert(fabsf(target.yaw_rad_s+2.0f)<1e-5);
  puts("RPI PASS 15 out-of-range inputs leave the last valid wheel target unchanged");
  reset();feedback.time_ms=100;
  g_chassis_pose=(ChassisPose){.0005,-.0005,0,100,1};RPiLink_Transmit();
  assert(i32(tx+5)==1 && i32(tx+9)==-1);
  g_chassis_pose=(ChassisPose){1e20,-1e20,0,100,1};uart_mock_time+=20;RPiLink_Transmit();
  assert(i32(tx+5)==INT32_MAX && i32(tx+9)==INT32_MIN);
  g_chassis_pose=(ChassisPose){((double)INT32_MAX-.25)/1000.0,((double)INT32_MIN+.25)/1000.0,0,100,1};
  uart_mock_time+=20;RPiLink_Transmit();assert(i32(tx+5)==INT32_MAX && i32(tx+9)==INT32_MIN);
  puts("RPI PASS 16 state rounding keeps ties away from zero and saturates signed 32-bit boundaries");
  reset();send_axes(1,PROTO_NAV,100,-20,-50);
  assert(fabsf(target.vx_mps-.1f)<1e-6 && fabsf(target.vy_mps-.02f)<1e-6 && fabsf(target.yaw_rad_s+.05f)<1e-6);
  send_axes(2,PROTO_NAV,100,20,-50);assert(updates==2 && target.vy_mps<0);
  send_axes(3,PROTO_NAV,100,20,-50);assert(updates==2 && renewals==1);
  send_axes(4,PROTO_NAV,100,-20,-50);assert(updates==3 && g_rpi_mode==PROTO_NAV);
  send_axes(5,PROTO_STOP,INT16_MIN,INT16_MAX,INT16_MIN);assert(feedback.mode==MOTOR_IDLE);
  puts("RPI PASS 17 v3 standard command axes, lateral-only changes bypass keepalive, STOP ignores all axes");
  reset();feedback.time_ms=100;
  for(int sign=-1;sign<=1;sign+=2) {
    for(unsigned i=0;i<4;++i)feedback.motor[i].control_rpm=(float)(sign*(i==0 || i==2?100:-100))*.001f/MOTOR_MPS_PER_RPM;
    RPiLink_Transmit();assert(i16(tx+17)==0 && i16(tx+19)==sign*100 && i16(tx+21)==0);uart_mock_time+=20;
  }
  /* Simultaneous forward=100, right=-20 and CCW=-50, independently expanded wheels. */
  const float wheels[]={.08827f,.12827f,.07173f,.11173f};
  for(unsigned i=0;i<4;++i)feedback.motor[i].control_rpm=wheels[i]/MOTOR_MPS_PER_RPM;
  RPiLink_Transmit();assert(i16(tx+17)==100 && i16(tx+19)==-20 && i16(tx+21)==-50);
  puts("RPI PASS 18 actual left/right and combined feedback; position axes remain forward/left");
  reset();send_axes(0,PROTO_NAV,0,1000,0);assert(updates==1);
  send_axes(1,PROTO_NAV,800,800,0);assert(updates==2 && !g_rpi_rejected);
  send_axes(2,PROTO_NAV,0,1400,0);assert(updates==3 && !g_rpi_rejected && fabsf(target.vy_mps+1.4f)<1e-6);
  puts("RPI PASS 19 combined and lateral speeds above the old wheel limit remain unscaled");
  reset();const uint8_t old[]={0xAA,0x55,0x10,8,1,1,100,0,0xCE,0xFF,1,1,1,0xF2};
  memcpy(incoming,old,sizeof old);pending=sizeof old;RPiLink_Service();
  assert(!g_rpi_online && !updates && g_rpi_rejected==1);
  pending=frame(incoming,1,PROTO_NAV,100,0,0,0,0);incoming[2]=0x99;
  uint16_t crc=proto_crc16(incoming+2,PROTO_MOTION_PAYLOAD_SIZE+2U);incoming[16]=(uint8_t)crc;incoming[17]=(uint8_t)(crc>>8);
  RPiLink_Service();assert(!g_rpi_online && !updates && g_rpi_unknown==1);
  puts("RPI PASS 20 legacy and unknown frames cannot move or renew heartbeat");
  reset();pending=frame(incoming,0,PROTO_NAV,100,20,50,0,0);
  pending+=frame(incoming+pending,1,PROTO_STOP,30000,-30000,30000,0,0);
  RPiLink_Service();assert(updates==1 && stops==1 && g_rpi_mode==PROTO_STOP);
  puts("RPI PASS 21 coalesced NAV then STOP ends stopped");
  reset();
  servo_pulse[SERVO_ARM] = ARM_DOWN_US;
  for (int16_t angle=0;angle<=300;angle=(int16_t)(angle+150)) {
    pending=frame(incoming,1,PROTO_STOP,0,0,0,PROTO_HOLD,PROTO_MECH_HOLD);
    incoming[14]=(uint8_t)angle;incoming[15]=(uint8_t)((uint16_t)angle>>8);
    uint16_t check=proto_crc16(incoming+2,PROTO_MOTION_PAYLOAD_SIZE+2U);
    incoming[16]=(uint8_t)check;incoming[17]=(uint8_t)(check>>8);
    RPiLink_Service();
    assert(servo_pulse[SERVO_ARM] == ARM_DOWN_US && !servo_calls);
#if RPI_GIMBAL_DEG_ENABLE && S288_ENABLE
    assert(s288_last_deg == angle);
#endif
  }
  assert(g_rpi_accepted==3);
#if RPI_ACTUATORS_ENABLE
  send(2,PROTO_STOP,0,0,PROTO_DOWN,PROTO_CLOSE);
  assert(g_gripper_state==GRIPPER_CLOSE && g_gimbal_state==GIMBAL_DOWN);
  g_gripper_state=GRIPPER_OPEN; /* Simulate a later debugger state command. */
  send(3,PROTO_STOP,0,0,PROTO_DOWN,PROTO_CLOSE);
  assert(g_gripper_state==GRIPPER_CLOSE);
  RPiLink_WatchdogTick(uart_mock_time+200);
  assert(g_gripper_state==GRIPPER_CLOSE && g_gimbal_state==GIMBAL_DOWN);
#endif
  puts("RPI PASS 22 STOP angle leaves the arm down; local state and HOLD are retained");
  reset();
  for(unsigned signs=0;signs<8;++signs) {
    int16_t f=(signs&1)?-PROTO_SPEED_LIMIT:PROTO_SPEED_LIMIT;
    int16_t r=(signs&2)?-PROTO_SPEED_LIMIT:PROTO_SPEED_LIMIT;
    int16_t w=(signs&4)?-PROTO_SPEED_LIMIT:PROTO_SPEED_LIMIT;
    send_axes((uint8_t)signs,PROTO_NAV,f,r,w);
    assert(g_rpi_accepted==signs+1 && !g_rpi_rejected);
    assert(fabsf(target.vx_mps-f*.001f)<.00001f && fabsf(target.vy_mps+r*.001f)<.00001f);
    assert(fabsf(target.yaw_rad_s-w*.001f)<.00002f);
  }
  puts("RPI PASS 23 all v3 three-axis speed limits accepted without scaling");
  reset();
#if RPI_LATERAL_HOLD_ENABLE
  g_odometry_feedback = (OdometryFeedback){.pose={0,0,3.138,0,1}, .flags=ODOM_IMU_USED};
  send_axes(1,PROTO_NAV,0,60,0);
  assert(fabsf(target.yaw_rad_s + .066f) < .00001f);
  g_odometry_feedback.pose.yaw_rad = -3.138;
  send_axes(2,PROTO_NAV,0,60,0);
  assert(updates==2 && target.yaw_rad_s < -.1f && target.yaw_rad_s > -.14f);
  send_axes(3,PROTO_NAV,0,60,0);
  assert(renewals==1);
  g_odometry_feedback.pose.yaw_rad = -2;
  send_axes(4,PROTO_NAV,0,60,0);
  assert(fabsf(target.yaw_rad_s + .272f) < .00001f); /* 0.75 * 0.06 / 0.1654, truncated to mrad/s. */
  feedback.time_ms = ODOM_STALE_MS + 1;
  send_axes(5,PROTO_NAV,0,60,0);
  assert(target.yaw_rad_s == 0);
  g_odometry_feedback.pose.time_ms = feedback.time_ms;
  send_axes(6,PROTO_NAV,0,-60,0);
  assert(fabsf(target.yaw_rad_s - .066f) < .00001f);
  g_odometry_feedback.pose.yaw_rad = -2.04;
  send_axes(7,PROTO_NAV,0,-60,0);
  assert(target.yaw_rad_s > .1f);
  send_axes(8,PROTO_NAV,0,-60,-100);
  assert(fabsf(target.yaw_rad_s + .1f) < .00001f);
  send_axes(9,PROTO_NAV,0,-60,0);
  assert(fabsf(target.yaw_rad_s - .066f) < .00001f);
  g_odometry_feedback.pose.yaw_rad = -2.08;
  send_axes(10,PROTO_NAV,0,0,0);
  assert(target.yaw_rad_s == 0);
  send_axes(11,PROTO_NAV,0,PROTO_SPEED_LIMIT,0);
  assert(fabsf(target.yaw_rad_s + .11f) < .00001f && fabsf(target.vy_mps + 30) < .00001f);
  for (int direction = -1; direction <= 1; direction += 2) {
    reset();
    g_odometry_feedback = (OdometryFeedback){.pose={0,0,0,0,1}, .flags=ODOM_IMU_USED};
    send_axes(1,PROTO_NAV,0,(int16_t)(250*direction),0);
    g_odometry_feedback.pose.yaw_rad = 0.3*direction;
    send_axes(2,PROTO_NAV,0,(int16_t)(250*direction),0);
    assert(fabsf(target.vy_mps + .250f*direction) < .00001f);
    assert(fabsf(target.yaw_rad_s + .900f*direction) < .00001f);
    send_axes(3,PROTO_NAV,0,(int16_t)(500*direction),0);
    assert(fabsf(target.yaw_rad_s + .900f*direction) < .00001f);
  }
  puts("RPI PASS 24 pure lateral NAV uses signed feedforward and bounded feedback, with wrap, stale fallback and turn precedence");
#else
  const uint32_t imu_flags[] = {0, ODOM_IMU_USED, ODOM_IMU_STALE,
      ODOM_IMU_REJECTED, ODOM_REANCHORED | ODOM_IMU_USED, ODOM_IMU_DISABLED};
  for (unsigned state = 0; state < sizeof imu_flags / sizeof imu_flags[0]; ++state) {
    for (int direction = -1; direction <= 1; direction += 2) {
      reset();
      g_odometry_feedback = (OdometryFeedback){
          .pose={0,0,0.5*direction,0,1}, .flags=imu_flags[state], .yaw_rate_rad_s=0.7};
      send_axes(1,PROTO_NAV,0,(int16_t)(450*direction),0);
      assert(g_rpi_accepted==1 && !g_rpi_rejected && !stops);
      assert(fabsf(target.vy_mps + .450f*direction) < .00001f);
      assert(fabsf(target.yaw_rad_s) < .00001f);
      feedback.time_ms = ODOM_STALE_MS + 1;
      g_odometry_feedback.pose.valid = 0;
      g_odometry_feedback.pose.yaw_rad = NAN;
      g_odometry_feedback.yaw_rate_rad_s = INFINITY;
      send_axes(2,PROTO_NAV,0,(int16_t)(450*direction),0);
      assert(g_rpi_accepted==2 && renewals==1 && !stops);
      send_axes(3,PROTO_NAV,0,(int16_t)(450*direction),-200);
      assert(fabsf(target.yaw_rad_s + .2f) < .00001f);
      send_axes(4,PROTO_STOP,0,0,0);
      assert(feedback.mode==MOTOR_IDLE && stops==1);
    }
  }
  puts("RPI PASS 24 IMU state cannot alter motor targets or stop NAV with lateral hold disabled");
#endif
#if RPI_GIMBAL_DEG_ENABLE
  reset();
  servo_pulse[SERVO_ARM] = ARM_UP_US;
  send(0,PROTO_NAV,0,0,0,0); /* frame() 里 gimbal_deg 固定 150 */
  assert(g_rpi_accepted==1 && servo_pulse[SERVO_ARM]==ARM_UP_US);
  unsigned gimbal_calls = servo_calls;
  for (unsigned i = 0; i < 4; ++i) {
    static const int16_t deg[] = {300, 300, 255, 0};
    pending = frame(incoming, (uint8_t)(i+1), PROTO_NAV, 0, 0, 0, 0, 0);
    incoming[14] = (uint8_t)deg[i];
    incoming[15] = (uint8_t)((uint16_t)deg[i] >> 8);
    uint16_t gimbal_crc = proto_crc16(incoming+2, PROTO_MOTION_PAYLOAD_SIZE+2U);
    incoming[16] = (uint8_t)gimbal_crc;
    incoming[17] = (uint8_t)(gimbal_crc >> 8);
    RPiLink_Service();
    assert(g_rpi_accepted == 2 + i);
    assert(servo_pulse[SERVO_ARM] == ARM_UP_US);
    assert(s288_last_deg == deg[i]);
  }
  assert(servo_calls == gimbal_calls);
  puts("RPI PASS 25 repeated and changing NAV angles drive S288 without writing arm PWM");
#endif
  reset();nav_ready();
  send_nav(PROTO_NAV, 0, 100, 17, 0, 100, 0);assert(updates==0);
  send_nav(PROTO_STOP, 0, 0, 0, 0, 0, 0);assert(!servo_calls);
  RPiLink_Transmit();assert(tx[2]==0x13 && tx[3]==43 && tx[45]==3 && tx[46]==0);
  assert(proto_crc16(tx+2,45)==(tx[47]|((unsigned)tx[48]<<8)));
  feedback.motor[0].filtered_rpm=1.0f;
  send_nav(PROTO_STOP, 0, 0, 17, 0, 100, PROTO_NAV_ARM);
  send_nav(PROTO_NAV, 0, 100, 17, 0, 100, 0);assert(updates==0);
  feedback.motor[0].filtered_rpm=0;
  send_nav(PROTO_STOP, 0, 0, 17, 0, 100, PROTO_NAV_ARM);assert(!servo_calls);
  send_nav(PROTO_NAV, 150, 150, 17, 0, 100, 0);assert(updates==0);
  send_axes(2,PROTO_NAV,100,0,0);assert(updates==0);
  send_nav(PROTO_NAV, 0, 100, 17, 0, 100, 0);
  assert(updates==1 && fabsf(target.vy_mps+.1f)<1e-6f && fabsf(target.yaw_rad_s)<1e-6f);
  g_odometry_feedback.yaw_rate_rad_s=.5;
  g_odometry_feedback.gyro_yaw_rate_rad_s=.12;
  uart_mock_time=120;RPiLink_Transmit();
  assert(i32(tx+25)==17 && i32(tx+33)==120 && tx[46]==1 && i16(tx+21)==120);
  puts("RPI PASS 26 guarded round trip, stopped arm, no actuator changes on discovery/arm, speed bound and signed lateral mapping");
  ++g_chassis_pose_epoch;RPiLink_Service();assert(feedback.mode==MOTOR_IDLE);
  send_nav(PROTO_NAV, 100, 0, 17, 1, 120, 0);assert(updates==1);
  nav_ready();send_nav(PROTO_STOP,0,0,18,1,120,PROTO_NAV_ARM);
  send_nav(PROTO_NAV,100,0,18,1,120,0);assert(updates==2);
  g_odometry_feedback.gyro_age_ms=RPI_NAV_IMU_MAX_MS+1;
  RPiLink_Service();assert(feedback.mode==MOTOR_IDLE);
  nav_ready();send_nav(PROTO_NAV,100,0,18,1,120,0);assert(updates==2);
  send_nav(PROTO_STOP,0,0,19,1,120,PROTO_NAV_ARM);
  send_nav(PROTO_NAV,100,0,19,1,120,0);assert(updates==3);
  RPiLink_WatchdogTick(220);assert(feedback.mode==MOTOR_SPEED);
  RPiLink_WatchdogTick(221);assert(feedback.mode==MOTOR_IDLE);
  reset();nav_ready();send_nav(PROTO_NAV,100,0,19,0,100,0);assert(!updates);
  puts("RPI PASS 27 odometry reset, stale gyro, motion feedback age and reboot invalidate the navigation session");
  reset();
  uart_mock_time=54321;feedback.time_ms=54321;mock_s288_cdeg=12345;
  RPiLink_Transmit();
  assert(tx[2]==0x11 && tx[3]==27 && (uint32_t)i32(tx+25)==54321U && i16(tx+29)==12345);
  uart_mock_time+=20;mock_s288_cdeg=PROTO_SERVO_CDEG_UNKNOWN;
  RPiLink_Transmit();
  assert((uint32_t)i32(tx+25)==54341U && i16(tx+29)==0x7FFF);
  send(1,PROTO_STOP,0,0,0,0);
  assert(s288_set_calls==1 && s288_last_deg==150);
  RPiLink_WatchdogTick(uart_mock_time+200);
  assert(s288_wd_calls==1);
  RPiLink_Service();
  send(2,PROTO_STOP,0,0,0,0);
  assert(s288_set_calls==2 && s288_last_deg==150);
  puts("RPI PASS 28 v4 stamp_ms, servo_cdeg valid/0x7FFF unknown, S288 target routing and watchdog disarm");
  reset();
  const uint8_t first[]={0xaa,0x55,0x14,3,1,1,5,0x84,0x14};
  const uint8_t second[]={0xaa,0x55,0x14,3,2,2,10,0x34,0xe0};
  keys=1;dip=5;RPiLink_Service();
  uart_mock_time+=10;keys=0;RPiLink_Service();
  uart_mock_time+=5;keys=1;RPiLink_Service();
  uart_mock_time+=29;RPiLink_Service();assert(!arm_calls);
  ++uart_mock_time;RPiLink_Service();
  assert(arm_calls==1 && servo_pulse[SERVO_ARM]==ARM_UP_US && !updates);
  RPiLink_Transmit();assert(tx[2]==0x11);
  send_result=HAL_BUSY;uart_mock_time+=2;RPiLink_Transmit();
  send_result=HAL_OK;uart_mock_time+=2;RPiLink_Transmit();
  assert(tx_calls==3 && !memcmp(tx,first,sizeof first));
  dip=10;send(1,PROTO_STOP,100,0,0,0);
  assert(feedback.mode==MOTOR_IDLE && !updates && g_rpi_mode==0);
  send_axes(2,2,100,0,0);send_axes(3,3,0,100,0);
  assert(!updates && g_rpi_rejected==2 && g_rpi_accepted==1 && g_rpi_mode==0);
  send_axes(2,PROTO_NAV,0,0,0);
  pending=frame(incoming,3,PROTO_NAV,100,0,0,0,0);incoming[16]^=1;RPiLink_Service();
  feedback.faults=4;send_axes(4,PROTO_NAV,100,0,0);feedback.faults=0;
  uart_mock_time+=96;RPiLink_Transmit();assert(tx[2]==0x11);
  uart_mock_time+=2;RPiLink_Transmit();assert(tx_calls==4);
  uart_mock_time+=2;RPiLink_Transmit();assert(tx_calls==5 && !memcmp(tx,first,sizeof first));
  send_axes(5,PROTO_NAV,0,0,-100);
  uart_mock_time+=100;RPiLink_Service();RPiLink_Transmit();
  uart_mock_time+=2;RPiLink_Transmit();assert(tx_calls==6 && arm_calls==1);
  keys=0;RPiLink_Service();uart_mock_time+=30;RPiLink_Service();
  keys=2;RPiLink_Service();uart_mock_time+=30;RPiLink_Service();
  RPiLink_Transmit();uart_mock_time+=2;RPiLink_Transmit();
  assert(arm_calls==2 && !memcmp(tx,second,sizeof second));
  send_axes(6,PROTO_NAV,0,50,0);
  uart_mock_time+=110;RPiLink_Transmit();uart_mock_time+=2;RPiLink_Transmit();
  assert(tx_calls==9);
  puts("RPI PASS 29 start debounce, arm, latch, busy retry, STOP/zero/CRC/fault, yaw and lateral ACK");
  reset();keys=3;dip=15;uart_mock_time=UINT32_MAX-10;RPiLink_Service();
  uart_mock_time=20;RPiLink_Service();nav_ready();
  send_nav(PROTO_STOP,0,0,17,0,20,PROTO_NAV_ARM);
  RPiLink_Transmit();uart_mock_time+=2;RPiLink_Transmit();
  assert(tx[2]==0x14 && tx[5]==3 && tx[6]==15 && arm_calls==1);
  send_nav(PROTO_NAV,100,0,17,0,20,0);assert(updates==1);
  uart_mock_time+=100;RPiLink_Transmit();uart_mock_time+=2;RPiLink_Transmit();
  assert(tx_calls==3 && tx[2]==0x13);
  puts("RPI PASS 30 combined keys, tick wrap, guarded navigation ACK");
  return 0;
}
