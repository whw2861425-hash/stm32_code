#include "fused_odometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <limits.h>
static const double pi=3.14159265358979323846;
static const double tick=(double)MOTOR_WHEEL_PERIMETER_M/(double)MOTOR_COUNTS_PER_REV;
static FusedOdometry f;static MotorSnapshot m;static MS901MSample imu;
static void reset(void){m=(MotorSnapshot){0};imu=(MS901MSample){0};FusedOdometry_Init(&f);assert(FusedOdometry_Update(&f,&m,&imu,0)==CHASSIS_OK);}
static void counts(int a,int b,int c,int d,uint32_t dt)
{int v[4]={a,b,c,d};for(unsigned i=0;i<4;++i)m.motor[i].total_count+=v[i];m.time_ms+=dt;}
static void update(void){assert(FusedOdometry_Update(&f,&m,&imu,m.time_ms)==CHASSIS_OK);}
static void reading(double yaw,double gyro)
{imu.valid_mask=MS901M_ANGLE|MS901M_GYRO|MS901M_ACCEL;imu.acceleration_g[2]=1;imu.acceleration_ms=m.time_ms;imu.angle_rad[2]=yaw;imu.gyro_rad_s[2]=gyro;imu.angle_ms=imu.gyro_ms=m.time_ms;++imu.angle_seq;++imu.gyro_seq;}
static void moving(void){for(unsigned i=0;i<4;++i)m.motor[i].target_rpm=1;}
int main(void)
{
  reset();assert(f.feedback.pose.valid && f.feedback.distance_m==0 && f.feedback.pose.yaw_rad==0);
  puts("FUSION PASS 01 boot/reset anchors counts, pose, distance and heading without movement");
  counts(1000,1000,1000,1000,10);update();assert(fabs(f.feedback.pose.x_m-1000*tick)<1e-12);
  counts(-1000,-1000,-1000,-1000,10);update();assert(fabs(f.feedback.pose.x_m)<1e-12 && fabs(f.feedback.distance_m-2000*tick)<1e-12);
  puts("FUSION PASS 02 forward/back path accumulates positive distance while net displacement cancels");
  reset();counts(1000,-1000,1000,-1000,10);update();assert(fabs(f.feedback.pose.y_m-1000*tick)<1e-12 && fabs(f.feedback.distance_m-1000*tick)<1e-12);
  puts("FUSION PASS 03 sideways mecanum displacement contributes to center path length");
  reset();counts(-1000,1000,1000,-1000,10);update();assert(f.feedback.distance_m==0 && f.feedback.pose.x_m==0 && f.feedback.pose.y_m==0 && f.feedback.pose.yaw_rad>0);
  puts("FUSION PASS 04 pure in-place yaw has zero center path length");
  reset();counts(-500,1500,1500,-500,100);update();double theta=1000*tick/CHASSIS_YAW_LEVER_M,radius=CHASSIS_YAW_LEVER_M*.5;
  assert(fabs(f.feedback.pose.x_m-radius*sin(theta))<1e-10 && fabs(f.feedback.pose.y_m-radius*(1-cos(theta)))<1e-10);
  puts("FUSION PASS 05 exact constant-curvature arc in encoder-only fallback");
  reset();moving();counts(0,0,0,0,10);reading(2.2,1);update();assert(f.feedback.pose.yaw_rad==0 && (f.feedback.flags&ODOM_REANCHORED));
  counts(0,0,0,0,100);reading(2.3,1);update();assert(f.feedback.pose.yaw_rad>.095 && f.feedback.pose.yaw_rad<.101 && (f.feedback.flags&ODOM_IMU_USED));
  puts("FUSION PASS 06 arbitrary absolute IMU angle anchors without a jump; gyro/angle aids subsequent heading");
  reset();moving();counts(0,0,0,0,10);reading(179*pi/180,pi/9);update();
  counts(0,0,0,0,100);reading(-179*pi/180,pi/9);update();assert(f.feedback.pose.yaw_rad>.03 && f.feedback.pose.yaw_rad<.04 && !(f.feedback.flags&ODOM_IMU_REJECTED));
  puts("FUSION PASS 07 +179 to -179 degree wrap produces a small continuous rotation");
  double previous=f.feedback.pose.yaw_rad;counts(-100,100,100,-100,300);update();double wheel=100*tick/CHASSIS_YAW_LEVER_M;
  assert(fabs(f.feedback.pose.yaw_rad-previous-wheel)<1e-12 && (f.feedback.flags&ODOM_IMU_STALE));
  previous=f.feedback.pose.yaw_rad;counts(0,0,0,0,10);++imu.epoch;reading(-1,0);update();assert(fabs(f.feedback.pose.yaw_rad-previous)<1e-12 && (f.feedback.flags&ODOM_REANCHORED));
  puts("FUSION PASS 08 stale sensor falls back to wheel yaw; reconnect reanchors without position/heading reset");
  previous=f.feedback.pose.yaw_rad;counts(0,0,0,0,10);reading(1.5,0);update();assert(fabs(f.feedback.pose.yaw_rad-previous)<1e-12 && (f.feedback.flags&ODOM_IMU_REJECTED) && f.feedback.rejected_steps);
  puts("FUSION PASS 09 abrupt sensor yaw reset/spike is rejected and reanchored");
  reset();for(unsigned i=0;i<200;++i){counts(0,0,0,0,10);reading(.0002*i,.02);update();}
  assert(fabs(f.feedback.pose.yaw_rad)<.025 && f.feedback.distance_m==0 && fabs(f.feedback.gyro_bias_rad_s-.02)<1e-12 && (f.feedback.flags&ODOM_STATIONARY));
  puts("FUSION PASS 10 continuous stationary window freezes yaw and estimates gyro bias");
  moving();counts(10,10,10,10,10);reading(.1,0);imu.angle_rad[0]=pi/3;update();assert((f.feedback.flags&ODOM_IMU_REJECTED) && (f.feedback.flags&ODOM_IMU_STALE));
  imu.angle_rad[0]=NAN;counts(0,0,0,0,10);update();assert(f.feedback.pose.valid && (f.feedback.flags&ODOM_IMU_REJECTED));
  puts("FUSION PASS 11 excessive tilt and nonfinite attitude cannot contaminate planar odometry");
  reset();moving();counts(0,0,0,0,10);reading(0,0);imu.valid_mask=MS901M_ANGLE;update();counts(0,0,0,0,100);reading(.1,0);imu.valid_mask=MS901M_ANGLE;update();assert(f.feedback.pose.yaw_rad>0 && f.feedback.pose.yaw_rad<.1);
  puts("FUSION PASS 12 angle-only output still provides slow heading correction without a gyro packet");
  reset();counts(0,0,0,0,10);reading(0,0);imu.valid_mask=MS901M_ANGLE;update();
  for(unsigned i=0;i<200;++i){counts(0,0,0,0,10);reading(fmin(.1,.005*(i+1)),0);imu.valid_mask=MS901M_ANGLE;update();}
  assert(f.feedback.pose.yaw_rad>.095 && f.feedback.pose.yaw_rad<.101 && !(f.feedback.flags&ODOM_STATIONARY));
  reset();for(unsigned i=0;i<4;++i)m.motor[i].total_count=((int64_t)1<<54);assert(FusedOdometry_Reset(&f,&m)==CHASSIS_OK);counts(2,2,2,2,10);update();assert(fabs(f.feedback.distance_m-2*tick)<1e-12);
  puts("FUSION PASS 13 subtracting int64 counts before double conversion preserves small increments above 2^53");
  reset();m.time_ms=UINT32_MAX-10;FusedOdometry_Reset(&f,&m);counts(1,1,1,1,20);update();assert(f.feedback.pose.time_ms==9 && fabs(f.feedback.distance_m-tick)<1e-12);
  puts("FUSION PASS 14 millisecond clock wrap retains correct distance integration");
  counts(1,1,1,1,0);assert(FusedOdometry_Update(&f,&m,&imu,m.time_ms)==CHASSIS_INVALID && !f.feedback.pose.valid);
  counts(0,0,0,0,10);assert(FusedOdometry_Update(&f,&m,&imu,m.time_ms)==CHASSIS_INVALID);assert(FusedOdometry_Reset(&f,&m)==CHASSIS_OK);
  m.motor[0].total_count=INT64_MAX;FusedOdometry_Reset(&f,&m);m.motor[0].total_count=INT64_MIN;m.time_ms+=10;assert(FusedOdometry_Update(&f,&m,&imu,m.time_ms)==CHASSIS_INVALID);
  puts("FUSION PASS 15 impossible timestamps/count overflow latch invalid until explicit reset");

  reset();double held=0;
  for(unsigned i=0;i<6000;++i) {
    counts(0,0,0,0,10);reading(i*.0002,.02);update();
    if(i==199)held=f.feedback.pose.yaw_rad;
    if(i>199)assert(f.feedback.pose.yaw_rad==held);
  }
  assert(f.bias_ready && fabs(f.feedback.gyro_bias_rad_s-.02)<1e-12);
  printf("FUSION PASS 16 simulated 60s 0.02rad/s drift: raw=1.2rad, output=%.9frad, no growth after dwell\n",f.feedback.pose.yaw_rad);
  double learned=f.feedback.gyro_bias_rad_s;
  moving();counts(0,0,0,0,10);reading(1.2008,.12);update();
  assert(!(f.feedback.flags&ODOM_STATIONARY) && f.feedback.gyro_bias_rad_s==learned && f.feedback.yaw_rate_rad_s>.08);
  puts("FUSION PASS 17 commanded rotation exits hold immediately and preserves learned bias");
  reset();counts(0,0,0,0,10);reading(0,.02);update();
  for(unsigned i=0;i<100;++i){counts(0,0,0,0,10);update();}
  assert(!f.bias_ready && !(f.feedback.flags&ODOM_STATIONARY));
  puts("FUSION PASS 18 duplicate/stale sensor samples cannot qualify a stationary calibration");
  reset();for(unsigned i=0;i<400;++i){counts(0,0,0,0,10);reading(i*.0002,(i&1)?.03:.01);update();}
  assert(!f.bias_ready && !(f.feedback.flags&ODOM_STATIONARY));
  reset();for(unsigned i=0;i<400;++i){counts(0,0,0,0,10);reading(i*.0002,.02);imu.acceleration_g[2]=1.4;update();}
  assert(!f.bias_ready);
  reset();moving();for(unsigned i=0;i<400;++i){counts(0,0,0,0,10);reading(i*.0002,.02);update();}assert(!f.bias_ready);
  puts("FUSION PASS 19 vibration, non-gravity acceleration and commanded slow motion reject bias learning");
  reset();for(unsigned i=0;i<150;++i){counts(0,0,0,0,10);reading(i*.0002,.02);update();}assert(f.bias_ready);
  double yaw_before=f.feedback.pose.yaw_rad;
  ++imu.epoch;counts(0,0,0,0,10);reading(-1.8,.01);update();
  assert(!f.bias_ready && f.feedback.gyro_bias_rad_s==0 && f.feedback.pose.yaw_rad==yaw_before);
  puts("FUSION PASS 20 stream/range change discards calibration and reanchors without yaw jump");
  return 0;
}
