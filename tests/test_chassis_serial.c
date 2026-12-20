#include "chassis_serial.h"
#include "motor_driver.h"
#include "motor_tuning_example.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
volatile uint32_t g_motor_stop_generation, g_test_state, g_tuning_state;
static MotorSnapshot snapshot;
static MotorResult motor_result=MOTOR_OK, snapshot_result=MOTOR_OK;
static unsigned submits,stops,groups,renewals,clears,rpm_submits;
static float wheels[4];
MotorResult Motor_GetStatus(MotorStatus *s)
{
  *s=(MotorStatus){snapshot.time_ms,snapshot.faults,snapshot.fault_channels,snapshot.mode};
  return snapshot_result;
}
MotorResult Motor_SetTargetsMPS(const float v[4])
{
  ++submits;
  if(motor_result!=MOTOR_OK) return motor_result;
  memcpy(wheels,v,sizeof wheels); snapshot.mode=MOTOR_SPEED; return MOTOR_OK;
}
void Motor_StopAll(void)
{ ++stops; ++g_motor_stop_generation; snapshot.mode=MOTOR_IDLE; memset(wheels,0,sizeof wheels); }
MotorResult Motor_KeepAlive(void) { ++renewals; return motor_result; }
MotorResult Motor_SetTargetsRPM(const float v[4])
{ ++rpm_submits; if(motor_result!=MOTOR_OK) return motor_result;
  memcpy(wheels,v,sizeof wheels); snapshot.mode=MOTOR_SPEED; return MOTOR_OK; }
MotorResult Motor_GetFeedback(MotorSnapshot *s) { *s=snapshot; return snapshot_result; }
void Motor_ClearFaults(void) { ++clears; Motor_StopAll(); snapshot.faults=snapshot.fault_channels=0; }
static void pass(const char *s) { printf("COMMAND PASS %02u %s\n",++groups,s); }
static size_t make(char *out,const char *payload)
{ return (size_t)sprintf(out,"$%s*%04X\r\n",payload,Chassis_CRC16((const uint8_t *)payload,strlen(payload))); }
static void feed(const char *payload)
{ char out[96]; size_t n=make(out,payload); Chassis_ReceiveBytes((const uint8_t *)out,n); }
static void reset(void)
{
  memset(&snapshot,0,sizeof snapshot); snapshot.mode=MOTOR_IDLE;
  g_tuning_state=g_test_state=0; submits=stops=0; motor_result=snapshot_result=MOTOR_OK;
  renewals=clears=rpm_submits=0;
  Chassis_SerialInit(); Chassis_SerialPoll(0,0);
}
int main(void)
{
  char wire[128]; ChassisVelocity v;
  assert(Chassis_CRC16((const uint8_t *)"123456789",9)==0x29b1);
  /* Independent, hard-coded wire vectors, not only self-generated CRCs. */
  const char stop[]="$STOP*AF2E\r\n";
  assert(Chassis_ParseBytes((const uint8_t *)stop,sizeof stop-1,&v)==CHASSIS_OK);
  assert(v.vx_mps==0 && v.vy_mps==0 && v.yaw_rad_s==0);
  const char forward[]="$V,100,0,0*2E8D\r\n";
  assert(Chassis_ParseBytes((const uint8_t *)forward,sizeof forward-1,&v)==CHASSIS_OK && v.vx_mps==.1f);
  assert(Chassis_ParseBytes(NULL,0,&v)==CHASSIS_INVALID);
  assert(Chassis_ParseBytes((const uint8_t *)stop,sizeof stop-1,NULL)==CHASSIS_INVALID);
  reset();
  const char *valid[]={"V,100,0,0","V,-100,0,0","V,0,100,0","V,0,-100,0","V,0,0,300","V,0,0,-300","V,+090,-120,500","V,151,0,0","V,0,-151,0","V,150,150,0","V,91,120,0","V,0,0,501","V,0,0,-501","V,32767,-32767,32767"};
  for(unsigned i=0;i<sizeof valid/sizeof valid[0];++i) {
    size_t n=make(wire,valid[i]);
    assert(Chassis_ParseBytes((const uint8_t *)wire,n,&v)==CHASSIS_OK);
    wire[n-2]='\n'; assert(Chassis_ParseBytes((const uint8_t *)wire,n-1,&v)==CHASSIS_OK);
  }
  pass("CCITT-FALSE standard vector, STOP vector, signed integers, CRLF/LF and planar/yaw boundary");

  const char *bad[]={"V,0.1,0,0","V,1e2,0,0","V,nan,0,0","V,Inf,0,0","V,,0,0",
    "V,-,0,0","V,1,0","V,1,0,0,0","V,000001,0,0","V,32768,0,0","V,-99999,0,0",
    "V, 1,0,0","V,1,0,0 ","v,1,0,0","STOP,0","CLEAR,1","V,0,0,+"};
  for(unsigned i=0;i<sizeof bad/sizeof bad[0];++i) {
    size_t n=make(wire,bad[i]); v=(ChassisVelocity){7,8,9};
    assert(Chassis_ParseBytes((const uint8_t *)wire,n,&v)==CHASSIS_INVALID);
    assert(v.vx_mps==7 && v.vy_mps==8 && v.yaw_rad_s==9);
    Chassis_ReceiveBytes((const uint8_t *)wire,n);
  }
  assert(!submits && !g_chassis_accepted && g_chassis_rejected==sizeof bad/sizeof bad[0]);
  pass("CRC-valid malformed/overflow/noninteger/unknown/out-of-range frames never submit or mutate output");

  reset(); size_t n=make(wire,"V,100,0,0");
  for(size_t split=1;split<n;++split) {
    Chassis_ReceiveBytes((const uint8_t *)wire,split);
    assert(g_chassis_accepted==split-1);
    Chassis_ReceiveBytes((const uint8_t *)wire+split,n-split);
    assert(submits==1 && g_chassis_accepted==split);
  }
  reset();
  for(size_t i=0;i<n;++i) Chassis_ReceiveBytes((const uint8_t *)wire+i,1);
  assert(submits==1 && g_chassis_serial_active);
  char two[128]; size_t first=make(two,"V,0,100,0"); size_t second=make(two+first,"V,0,0,300");
  Chassis_ReceiveBytes((const uint8_t *)two,first+second);
  assert(submits==3 && g_chassis_accepted==3 && wheels[0]<0 && wheels[2]>0);
  pass("every possible split, byte-at-a-time and coalesced frames accept once; duplicate frames renew");

  reset(); n=make(wire,"V,100,0,0");
  /* Every single bit flip: only hex-letter case changes preserve the frame. */
  unsigned case_changes=0;
  for(size_t at=0;at<n;++at) for(unsigned bit=0;bit<8;++bit) {
    unsigned before=submits;
    char damaged[128]; memcpy(damaged,wire,n); damaged[at]^=(char)(1U<<bit);
    int valid=Chassis_ParseBytes((const uint8_t *)damaged,n,&v)==CHASSIS_OK;
    if(valid) {
      assert(at>=n-6 && at<n-2 && bit==5 && v.vx_mps==.1f && v.vy_mps==0 && v.yaw_rad_s==0);
      ++case_changes;
    }
    Chassis_ReceiveBytes((const uint8_t *)damaged,n);
    assert(submits==before+(unsigned)valid);
    Motor_StopAll(); Chassis_SerialPoll(0,0); /* Reset partial receiver and owner. */
  }
  assert(case_changes>0);
  reset();
  Chassis_ReceiveBytes((const uint8_t *)"noise123",8); assert(!submits);
  Chassis_ReceiveBytes((const uint8_t *)"$partial",8);
  Chassis_ReceiveBytes((const uint8_t *)wire,n); assert(submits==1);
  char long_frame[90]; memset(long_frame,'9',sizeof long_frame); long_frame[0]='$';
  Chassis_ReceiveBytes((const uint8_t *)long_frame,sizeof long_frame);
  Chassis_ReceiveBytes((const uint8_t *)wire,n); assert(submits==1 && g_chassis_accepted==2);
  pass("all single-bit payload/checksum corruptions rejected; hex case accepted; noise/start-marker/overlong recovery");

  reset(); n=make(wire,"V,100,0,0");
  Chassis_SerialPoll(UINT32_MAX-49U,0);
  Chassis_ReceiveBytes((const uint8_t *)wire,7);
  Chassis_SerialPoll(49U,0); assert(!g_chassis_partial_timeouts);
  Chassis_SerialPoll(50U,0); assert(g_chassis_partial_timeouts==1);
  Chassis_ReceiveBytes((const uint8_t *)wire+7,n-7); assert(!submits);
  Chassis_ReceiveBytes((const uint8_t *)wire,7);
  Chassis_SerialPoll(51U,1);
  Chassis_ReceiveBytes((const uint8_t *)wire+7,n-7); assert(!submits && g_chassis_rx_resets==1);
  Chassis_ReceiveBytes((const uint8_t *)wire,n); assert(submits==1);
  Motor_StopAll(); Chassis_SerialPoll(52U,1); assert(!g_chassis_serial_active);
  pass("100ms total partial-frame deadline across tick wrap, RX discontinuity and external stop reset");

  reset(); g_tuning_state=MOTOR_TUNING_RUNNING; feed("V,100,0,0");
  assert(!submits && g_chassis_last_result==CHASSIS_BUSY);
  feed("STOP"); assert(stops==1 && !g_chassis_serial_active);
  g_tuning_state=0; g_test_state=2; feed("V,100,0,0"); assert(!submits);
  feed("V,0,0,0"); assert(stops==2);
  g_test_state=0; snapshot.mode=MOTOR_SPEED; feed("V,100,0,0"); assert(!submits);
  snapshot.mode=MOTOR_IDLE; snapshot.faults=MOTOR_FAULT_TIMEOUT; feed("V,100,0,0"); assert(!submits);
  feed("STOP"); assert(snapshot.faults==MOTOR_FAULT_TIMEOUT && stops==3);
  snapshot.faults=0; motor_result=MOTOR_FAULT; feed("V,100,0,0");
  assert(submits==1 && !g_chassis_serial_active && g_chassis_last_result==CHASSIS_MOTOR_REJECTED);
  motor_result=MOTOR_OK; feed("V,100,0,0"); assert(g_chassis_serial_active);
  snapshot.faults=MOTOR_FAULT_TIMING; Chassis_SerialPoll(0,0); assert(!g_chassis_serial_active);
  snapshot.faults=0; snapshot_result=MOTOR_BUSY; feed("V,100,0,0"); assert(submits==2);
  pass("debug/manual/raw-client exclusion, STOP override, latched faults and failed motor submissions");
  reset(); feed("V,100,0,0");
  for(unsigned i=0;i<50;++i) feed("V,100,0,0");
  assert(submits==1 && renewals==50 && g_chassis_target_updates==1 && g_chassis_renewals==50);
  feed("V,50,0,0"); assert(submits==2 && g_chassis_target_updates==2);
  motor_result=MOTOR_FAULT; feed("V,50,0,0");
  assert(g_chassis_last_result==CHASSIS_MOTOR_REJECTED && g_chassis_renewals==50);
  pass("unchanged velocity renews watchdog only; changed targets apply once and renewal errors remain visible");

  reset();
  for(unsigned channel=0;channel<=4;++channel) {
    char payload[32]; sprintf(payload,"R,%u,30",channel); feed(payload);
    for(unsigned i=0;i<4;++i) assert(wheels[i]==((channel==4 || channel==i)?30:0));
    feed(payload); assert(g_chassis_renewals==channel+1);
    sprintf(payload,"R,%u,-12",channel); feed(payload);
    for(unsigned i=0;i<4;++i) assert(wheels[i]==((channel==4 || channel==i)?-12:0));
  }
  assert(rpm_submits==10 && g_chassis_target_updates==10);
  feed("R,0,0"); assert(!g_chassis_serial_active && snapshot.mode==MOTOR_IDLE);
  pass("serial RPM selects A-D or all, commits signed updates, renews duplicates and zero stops all");

  reset();
  const char *bad_rpm[]={"R,5,30","R,-1,30","R,00,30","R,A,30","R,0,100000","R,0,-100000", "R,0,nan","R,0,1.5","R,0,1e2","R,0,","R,0,+","R,0,30,0","R,0,000001","R,0, 30","CLEAR,0"};
  for(unsigned i=0;i<sizeof bad_rpm/sizeof bad_rpm[0];++i) feed(bad_rpm[i]);
  assert(!rpm_submits && !clears && !renewals && !g_chassis_accepted);
  size_t rpm_n=make(wire,"R,4,30"); wire[rpm_n-3]^=1;
  Chassis_ReceiveBytes((const uint8_t *)wire,rpm_n);
  assert(!rpm_submits);
  rpm_n=make(wire,"R,0,390");
  for(size_t split=1;split<rpm_n;++split) {
    Chassis_ReceiveBytes((const uint8_t *)wire,split);
    Chassis_ReceiveBytes((const uint8_t *)wire+split,rpm_n-split);
  }
  assert(g_chassis_accepted==rpm_n-1 && rpm_submits==1);
  pass("RPM/clear grammar, CRC, limits and every frame split reject malformed commands without side effects");

  reset(); snapshot.faults=MOTOR_FAULT_TIMEOUT;
  feed("R,0,30"); assert(g_chassis_last_result==CHASSIS_MOTOR_REJECTED && !rpm_submits);
  feed("CLEAR"); assert(clears==1 && !snapshot.faults && snapshot.mode==MOTOR_IDLE);
  assert(!g_chassis_serial_active && !rpm_submits);
  feed("R,0,30"); assert(rpm_submits==1);
  feed("CLEAR"); assert(g_chassis_last_result==CHASSIS_BUSY && clears==1);
  Motor_StopAll(); snapshot.motor[0].control_rpm=3.01f; feed("CLEAR"); assert(clears==1);
  snapshot.motor[0].control_rpm=NAN; feed("CLEAR"); assert(clears==1);
  snapshot.motor[0].control_rpm=0; snapshot.motor[1].filtered_rpm=4; feed("CLEAR"); assert(clears==1);
  snapshot.motor[1].filtered_rpm=0; snapshot.faults=MOTOR_FAULT_NO_FEEDBACK;
  char clear_batch[96]; size_t clear_n=make(clear_batch,"CLEAR"); clear_n+=make(clear_batch+clear_n,"R,4,30");
  Chassis_ReceiveBytes((const uint8_t *)clear_batch,clear_n);
  assert(clears==2 && !snapshot.faults && !g_chassis_serial_active && rpm_submits==1);
  pass("CLEAR only when idle and coasted; explicit fault recovery cannot restart or execute trailing moves");
  reset(); Chassis_SerialSetMotionAllowed(0);
  feed("R,4,30"); assert(!rpm_submits && g_chassis_last_result==CHASSIS_BUSY);
  feed("V,100,0,0"); assert(!g_chassis_serial_active && g_chassis_last_result==CHASSIS_BUSY);
  feed("STOP"); assert(g_chassis_last_result==CHASSIS_OK && snapshot.mode==MOTOR_IDLE);
  feed("CLEAR"); assert(g_chassis_last_result==CHASSIS_OK && clears==1);
  Chassis_SerialSetMotionAllowed(1);feed("R,4,30");assert(rpm_submits==1);
  pass("Pi ownership blocks debug motion while STOP/CLEAR remain available; explicit release restores debug control");
  reset();Chassis_SerialSetMotionAllowed(0);
  feed("LOG,1");assert(g_chassis_csv_enabled && g_chassis_last_result==CHASSIS_OK);
  feed("LOG,2");assert(g_chassis_csv_enabled && g_chassis_last_result==CHASSIS_INVALID);
  feed("LOG,0");assert(!g_chassis_csv_enabled && g_chassis_last_result==CHASSIS_OK);
  feed("ODOMRESET");assert(g_chassis_odom_reset_request);
  g_chassis_odom_reset_request=0;snapshot.mode=MOTOR_SPEED;feed("ODOMRESET");
  assert(!g_chassis_odom_reset_request && g_chassis_last_result==CHASSIS_BUSY);
  pass("CSV switch works during Pi ownership; odometry reset requires a stopped/coasted chassis");
  reset();feed("V,32767,-32767,32767");assert(g_chassis_last_result==CHASSIS_OK && submits==1);
  assert(fabsf(wheels[2]-(65.534f+CHASSIS_YAW_LEVER_M*32.767f))<.0001f);
  feed("STOP");feed("R,4,99999");assert(g_chassis_last_result==CHASSIS_OK && rpm_submits==1);
  for(unsigned i=0;i<4;++i)assert(wheels[i]==99999);
  feed("R,4,-99999");for(unsigned i=0;i<4;++i)assert(wheels[i]==-99999);
  pass("debug V and RPM accept their numeric field ranges without old speed caps");
  printf("ALL %u COMMAND TEST GROUPS PASSED\n",groups);
  return 0;
}
