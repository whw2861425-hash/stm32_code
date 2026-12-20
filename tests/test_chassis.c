#include "chassis_command.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
static unsigned submits;
static float last[4];
static MotorResult motor_result=MOTOR_OK;
#ifndef CHASSIS_TEST_HOOKS
static void near(double a,double b,double tolerance) { assert(fabs(a-b)<tolerance); }
static void move(ChassisOdometry *o,MotorSnapshot *s,int64_t a,int64_t b,int64_t c,int64_t d,uint32_t ms)
{
  int64_t counts[4]={a,b,c,d};
  s->time_ms+=ms;
  for(unsigned i=0;i<4;++i) s->motor[i].total_count+=counts[i];
  assert(Chassis_OdometryUpdate(o,s)==CHASSIS_OK && o->pose.valid);
}
#endif
MotorResult Motor_SetTargetsMPS(const float v[4])
{ ++submits; for(unsigned i=0;i<4;++i) last[i]=v[i]; return motor_result; }
#ifdef CHASSIS_TEST_HOOKS
static int invalid_map;
ChassisResult Chassis_MapWheels(const ChassisVelocity *v,float w[4])
{ for(unsigned i=0;i<4;++i) w[i]=v->vx_mps; if(invalid_map) w[3]=NAN; return CHASSIS_OK; }
ChassisResult Chassis_ParseBytes(const uint8_t *p,size_t n,ChassisVelocity *v)
{ (void)p; if(n!=3) return CHASSIS_INVALID; *v=(ChassisVelocity){.1f,0,0}; return CHASSIS_OK; }
#endif
int main(void)
{
  ChassisVelocity v={.1f,0,0};
  assert(Chassis_SetVelocity(NULL)==CHASSIS_INVALID);
  v.yaw_rad_s=NAN; assert(Chassis_SetVelocity(&v)==CHASSIS_INVALID);
  v.yaw_rad_s=0;
#ifdef CHASSIS_TEST_HOOKS
  assert(Chassis_SetVelocity(&v)==CHASSIS_OK && submits==1 && last[3]==.1f);
  invalid_map=1; assert(Chassis_SetVelocity(&v)==CHASSIS_INVALID && submits==1);
  invalid_map=0; v.vx_mps=2; assert(Chassis_SetVelocity(&v)==CHASSIS_OK && submits==2 && last[0]==2);
  v.vx_mps=.1f; motor_result=MOTOR_FAULT;
  assert(Chassis_SetVelocity(&v)==CHASSIS_MOTOR_REJECTED); motor_result=MOTOR_OK;
  assert(Chassis_ParseBytes((const uint8_t *)"abc",3,&v)==CHASSIS_OK);
  assert(Chassis_ParseBytes((const uint8_t *)"a",1,&v)==CHASSIS_INVALID);
  puts("CHASSIS PASS hooks: atomic validated wheels, uncapped speed, motor fault, complete/invalid frames");
#else
  assert(Chassis_SetVelocity(&v)==CHASSIS_OK && submits==1);
  for(unsigned i=0;i<4;++i) near(last[i],.1,1e-7);
  assert(Chassis_ParseBytes((const uint8_t *)"arbitrary motor bytes",21,&v)==CHASSIS_INVALID);
  assert(submits==1);
  v.vx_mps=2;
  assert(Chassis_SetVelocity(&v)==CHASSIS_OK && submits==2 && last[0]==2);
  v=(ChassisVelocity){.1f,0,0}; motor_result=MOTOR_FAULT;
  assert(Chassis_SetVelocity(&v)==CHASSIS_MOTOR_REJECTED); motor_result=MOTOR_OK;
  puts("CHASSIS PASS 01 X mapping atomic submit/uncapped speeds/faults; unframed bytes cannot command motors");

  float wheels[4];
  const ChassisVelocity directions[6]={{.1f,0,0},{-.1f,0,0},{0,.1f,0},{0,-.1f,0},{0,0,.3f},{0,0,-.3f}};
  /* A FL / B RL / C RR / D FR; independent physical direction expectations. */
  const int signs[6][4]={{1,1,1,1},{-1,-1,-1,-1},{-1,1,-1,1},{1,-1,1,-1},{-1,-1,1,1},{1,1,-1,-1}};
  near(CHASSIS_WHEELBASE_M,.140,1e-7);
  near(CHASSIS_TRACK_WIDTH_M,.1908,1e-7);
  near(CHASSIS_YAW_LEVER_M,.1654,1e-7);
  for(unsigned r=0;r<6;++r) {
    assert(Chassis_MapWheels(&directions[r],wheels)==CHASSIS_OK);
    for(unsigned i=0;i<4;++i) {
      double expected=(r<4 ? .1 : .3*.1654)*signs[r][i];
      near(wheels[i],expected,1e-7);
    }
  }
  v=(ChassisVelocity){.1f,-.04f,.2f};
  assert(Chassis_MapWheels(&v,wheels)==CHASSIS_OK);
  const double compound[4]={.10692,.02692,.17308,.09308};
  for(unsigned i=0;i<4;++i) near(wheels[i],compound[i],1e-7);
  assert(Chassis_MapWheels(NULL,wheels)==CHASSIS_INVALID);
  assert(Chassis_MapWheels(&v,NULL)==CHASSIS_INVALID);
  v.vy_mps=INFINITY; assert(Chassis_MapWheels(&v,wheels)==CHASSIS_INVALID);
  puts("CHASSIS PASS 02 six physical direction patterns and known combined command use confirmed geometry/order");

  ChassisOdometry o; MotorSnapshot s={0};
  Chassis_OdometryInit(&o);
  assert(!o.pose.valid && !o.initialized);
  s.time_ms=10;
  for(unsigned i=0;i<4;++i) s.motor[i].total_count=9007199254741092LL;
  assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_OK && o.pose.x_m==0);
  double perimeter=(double)MOTOR_WHEEL_PERIMETER_M;
  move(&o,&s,22569,22569,22569,22569,10);
  near(o.pose.x_m,perimeter,1e-12); near(o.pose.y_m,0,1e-12);
  move(&o,&s,-22569,-22569,-22569,-22569,10);
  near(o.pose.x_m,0,1e-12);
  move(&o,&s,-22569,22569,-22569,22569,10);
  near(o.pose.y_m,perimeter,1e-12);
  move(&o,&s,22569,-22569,22569,-22569,10);
  near(o.pose.y_m,0,1e-12);
  puts("CHASSIS PASS 03 count delta odometry: initial baseline, forward/reverse/sideways, counters beyond 2^53");

  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  move(&o,&s,-22569,-22569,22569,22569,10);
  near(o.pose.yaw_rad,perimeter/(double)CHASSIS_YAW_LEVER_M,1e-12);
  near(o.pose.x_m,0,1e-12); near(o.pose.y_m,0,1e-12);
  move(&o,&s,22569,22569,-22569,-22569,10); near(o.pose.yaw_rad,0,1e-12);
  assert(Chassis_OdometryReset(&o,&s,1,2,1.5707963267948966)==CHASSIS_OK);
  move(&o,&s,22569,22569,22569,22569,10);
  near(o.pose.x_m,1,1e-12); near(o.pose.y_m,2+perimeter,1e-12);
  move(&o,&s,-22569,22569,-22569,22569,10);
  near(o.pose.x_m,1-perimeter,1e-12);
  puts("CHASSIS PASS 04 both yaw directions, anchored reset and body-to-local-frame translation");

  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  move(&o,&s,0,0,2000,2000,100);
  double k=(double)CHASSIS_YAW_LEVER_M;
  double angle=2000.0*perimeter/22569.0/(2*k);
  near(o.pose.x_m,k*sin(angle),1e-12); near(o.pose.y_m,k*(1-cos(angle)),1e-12);
  ChassisPose once=o.pose;
  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  for(unsigned i=0;i<100;++i) move(&o,&s,0,0,20,20,1);
  near(o.pose.x_m,once.x_m,1e-12); near(o.pose.y_m,once.y_m,1e-12);
  move(&o,&s,0,0,-2000,-2000,100);
  near(o.pose.x_m,0,1e-12); near(o.pose.y_m,0,1e-12);
  puts("CHASSIS PASS 05 analytic circular arc, sample partition invariance and reverse path closure");

  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  move(&o,&s,100000,100000,-100000,-100000,1000);
  assert(fabs(o.pose.yaw_rad)<=3.14159265358979323846);
  s.time_ms=UINT32_MAX-5;
  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  move(&o,&s,1,1,1,1,10);
  assert(o.pose.time_ms==4);
  double before=o.pose.x_m;
  assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_OK); near(o.pose.x_m,before,1e-15);
  puts("CHASSIS PASS 06 yaw wrap, uint32 timestamp wrap and duplicate snapshots without extra travel");

  assert(Chassis_OdometryReset(NULL,&s,0,0,0)==CHASSIS_INVALID);
  assert(Chassis_OdometryReset(&o,NULL,0,0,0)==CHASSIS_INVALID);
  assert(Chassis_OdometryReset(&o,&s,NAN,0,0)==CHASSIS_INVALID);
  ++s.motor[0].total_count;
  assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_INVALID && !o.pose.valid);
  s.time_ms+=10; assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_INVALID);
  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  s.time_ms-=1;
  assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_INVALID);
  s.motor[0].total_count=INT64_MIN;
  assert(Chassis_OdometryReset(&o,&s,0,0,0)==CHASSIS_OK);
  s.time_ms+=10; s.motor[0].total_count=INT64_MAX;
  assert(Chassis_OdometryUpdate(&o,&s)==CHASSIS_INVALID && !o.pose.valid);
  puts("CHASSIS PASS 07 invalid inputs/count history/backward time/overflow latch invalid until explicit reset");
#endif
  return 0;
}
