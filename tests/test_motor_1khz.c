#include "motor_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static MotorControl c;
static uint16_t counts[4];
static void init(void)
{
  memset(counts, 0, sizeof counts);
  MotorControl_Init(&c, counts);
  for (unsigned i=0; i<4; ++i) {
    MotorConfig p=c.config[i]; p.encoder_sign=1;
    assert(MotorControl_Configure(&c, (uint8_t)i, &p)==MOTOR_OK);
  }
}
static void step(int a,int b,int d,int e)
{
  int delta[4]={a,b,d,e};
  for(unsigned i=0;i<4;++i) counts[i]=(uint16_t)(counts[i]+delta[i]);
  MotorControl_Tick(&c,counts);
}
static void near(float a,float b,float eps) { assert(fabsf(a-b)<eps); }
int main(void)
{
  assert(MOTOR_PERIOD_MS==1 && MOTOR_SPEED_WINDOW==5);
  init(); counts[0]=65530; counts[1]=5; MotorControl_Init(&c,counts);
  c.config[0].encoder_sign=c.config[1].encoder_sign=1;
  step(16,-16,0,0); assert(c.feedback.motor[0].delta==16 && c.feedback.motor[1].delta==-16);
  step(-16,16,0,0); assert(c.feedback.motor[0].total_count==0 && c.feedback.motor[1].total_count==0);
  puts("1KHZ PASS 01 bidirectional counter wrap and 64-bit accumulation");
  init(); double max_window_error=0;
  for(unsigned k=1;k<=2000;++k) {
    int64_t total=llround(146.6985*k);
    step((int)(total-c.feedback.motor[0].total_count),0,0,0);
    if(k>=5) {
      double err=fabs(c.feedback.motor[0].control_rpm-390.0);
      if(err>max_window_error) max_window_error=err;
    }
  }
  assert(c.feedback.motor[0].total_count==293397);
  assert(max_window_error<.54);
  puts("1KHZ PASS 02 390 RPM quantization: 146.6985 counts/ms; 5ms estimator error <0.54 RPM");
  init(); MotorControl_SetTarget(&c,0,60); step(0,0,0,0);
  near(c.feedback.motor[0].ramp_rpm,.78f,.00001f);
  near(c.pi[0].output,737.0f*.78f*MOTOR_MPS_PER_RPM,.0001f);
  MotorPIState fast={0}, reference={0};
  for(unsigned i=0;i<1000;++i) MotorPI_UpdateDiscrete(&fast,.1f,700,37,16800);
  for(unsigned i=0;i<100;++i) MotorPI_UpdateDiscrete(&reference,.1f,700,370,16800);
  near(fast.output,reference.output,.05f);
  puts("1KHZ PASS 03 native Ki=370/10ms becomes 37/1ms; equal integration over one second");
  init(); for(unsigned i=0;i<10;++i) step(40,0,0,0);
  near(c.feedback.motor[0].filtered_rpm,c.feedback.motor[0].raw_rpm*.25f,.001f);
  puts("1KHZ PASS 04 display filter keeps the former physical time constant");
  init(); MotorControl_SetOpen(&c,0,100);
  for(unsigned i=0;i<499;++i) step(1,0,0,0);
  assert(!c.feedback.faults);
  assert(MotorControl_SetTarget(&c,0,NAN)==MOTOR_INVALID);
  step(1,0,0,0); assert(c.feedback.faults==MOTOR_FAULT_TIMEOUT);
  MotorControl_ClearFaults(&c); step(1,0,0,0);
  assert(c.feedback.mode==MOTOR_IDLE && c.feedback.motor[0].target_rpm==0);
  puts("1KHZ PASS 05 500ms timeout; invalid command cannot renew; fault clear cannot restart");
  init(); MotorControl_SetOpen(&c,0,200);
  for(unsigned i=0;i<799;++i) { MotorControl_KeepAlive(&c); step(0,0,0,0); }
  assert(!c.feedback.faults && c.no_feedback_ms[0]==499);
  MotorControl_KeepAlive(&c); step(0,0,0,0);
  assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK);
  for(unsigned i=0;i<4;++i) assert(c.feedback.motor[i].pwm_permille==0);
  puts("1KHZ PASS 06 exact 300ms grace + 500ms no-feedback stops all axes");
  init(); MotorControl_SetOpen(&c,0,200); step(1,0,0,0);
  MotorControl_SetOpen(&c,0,-200); step(-1,0,0,0);
  assert(c.feedback.motor[0].pwm_permille==0);
  step(-1,0,0,0); assert(c.feedback.motor[0].pwm_permille==-200);
  puts("1KHZ PASS 07 reversal holds PWM zero for one complete 1ms cycle");
  init(); float targets[4]={390,-390,60,-60}; MotorControl_SetTargets(&c,targets);
  for(unsigned k=0;k<2000;++k) { MotorControl_KeepAlive(&c); step(1,-1,1,-1); }
  for(unsigned i=0;i<4;++i) {
    assert(c.feedback.motor[i].pwm_permille<=1000 && c.feedback.motor[i].pwm_permille>=-1000);
    assert(c.feedback.motor[i].total_count==((i&1) ? -2000 : 2000));
  }
  MotorControl_Stop(&c);
  for(unsigned i=0;i<4;++i) assert(c.pi[i].output==0 && c.pi[i].integral==0);
  for(unsigned i=0;i<4;++i)
    assert(c.feedback.motor[i].total_count==((i&1) ? -2000 : 2000));
  step(3,-4,5,-6); /* Coasting/pushing still counted in idle mode. */
  const int64_t coast[4]={2003,-2004,2005,-2006};
  MotorControl_ClearFaults(&c);
  for(unsigned i=0;i<4;++i) {
    assert(c.feedback.motor[i].total_count==coast[i]);
    assert(c.feedback.motor[i].pwm_permille==0 && c.feedback.motor[i].target_rpm==0);
  }
  MotorControl_Init(&c,counts);
  for(unsigned i=0;i<4;++i) assert(c.feedback.motor[i].total_count==0);
  puts("1KHZ PASS 08 saturation/PI stop; cumulative position survives stop/clear, counts coasting, resets on init");
  for(int direction=1;direction>=-1;direction-=2) {
    init(); MotorConfig p=c.config[0]; p.kp=1000; p.ki=10000;
    assert(MotorControl_Configure(&c,0,&p)==MOTOR_OK);
    assert(MotorControl_SetTarget(&c,0,29.0f*direction)==MOTOR_OK);
    for(unsigned k=0;k<1500 && !c.feedback.faults;++k) {
      MotorControl_KeepAlive(&c); step(0,0,0,0);
    }
    assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK && c.feedback.fault_channels==1);
    for(unsigned i=0;i<4;++i) assert(c.feedback.motor[i].pwm_permille==0);
  }
  puts("1KHZ PASS 09 +/-29 RPM cannot bypass missing-encoder protection at high output");
  init(); MotorControl_SetOpen(&c,0,199);
  for(unsigned k=0;k<1500;++k) { MotorControl_KeepAlive(&c); step(0,0,0,0); }
  assert(!c.feedback.faults && c.no_feedback_ms[0]==0);
  MotorControl_SetOpen(&c,0,200);
  for(unsigned k=0;k<400;++k) { MotorControl_KeepAlive(&c); step(0,0,0,0); }
  assert(c.no_feedback_ms[0]>0 && !c.feedback.faults);
  step(1,0,0,0); assert(c.no_feedback_ms[0]==0);
  for(unsigned k=0;k<499;++k) { MotorControl_KeepAlive(&c); step(0,0,0,0); }
  assert(!c.feedback.faults);
  MotorControl_KeepAlive(&c); step(0,0,0,0);
  assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK);
  puts("1KHZ PASS 10 low-output threshold and movement reset preserve no-feedback timing");
  init();float high_targets[4]={10000,-10000,20000,-20000};
  assert(MotorControl_SetTargets(&c,high_targets)==MOTOR_OK);
  for(unsigned k=0;k<1500;++k) {
    assert(MotorControl_KeepAlive(&c)==MOTOR_OK);step(147,-147,147,-147);
    for(unsigned i=0;i<4;++i) {
      assert(c.feedback.motor[i].target_rpm==high_targets[i]);
      assert(isfinite(c.feedback.motor[i].pi_output));
      assert(c.feedback.motor[i].pwm_permille>=-1000 && c.feedback.motor[i].pwm_permille<=1000);
    }
  }
  assert(!c.feedback.faults && c.feedback.motor[0].ramp_rpm>1000 && c.feedback.motor[1].ramp_rpm<-1000);
  for(unsigned k=0;k<500;++k)step(147,-147,147,-147);
  assert(c.feedback.faults==MOTOR_FAULT_TIMEOUT && c.feedback.motor[0].pwm_permille==0);
  puts("1KHZ PASS 11 large targets stay unscaled, ramps exceed 390RPM, PWM stays valid and timeout still stops");
  const float scheduled_targets[] = {15.0f, -30.0f, 45.0f, -60.0f, 120.0f};
  const float scheduled_ki[] = {740.0f, 740.0f, 555.0f, 370.0f, 370.0f};
  for (unsigned i = 0; i < sizeof scheduled_targets / sizeof scheduled_targets[0]; ++i) {
    init();
    assert(MotorControl_SetTarget(&c, 0, scheduled_targets[i]) == MOTOR_OK);
    step(0, 0, 0, 0);
    near(c.pi[0].integral, scheduled_ki[i] * c.ki_period_scale * c.feedback.motor[0].error_mps,
         0.00001f);
  }
  init();
  MotorConfig no_i = c.config[0];
  no_i.ki = 0.0f;
  assert(MotorControl_Configure(&c, 0, &no_i) == MOTOR_OK);
  assert(MotorControl_SetTarget(&c, 0, 15.0f) == MOTOR_OK);
  step(0, 0, 0, 0);
  assert(c.pi[0].integral == 0.0f);
  puts("1KHZ PASS 12 signed low-speed Ki, linear fade, high-speed gain and zero-I override");
  for (int dir=-1; dir<=1; dir+=2) {
    init();
    for (int j=0;j<6;j++) step(0,0,0,0);
    assert(MotorControl_SetTarget(&c,0,dir*4.0f)==MOTOR_OK);
    step(0,0,0,0);
    float seed=dir*(float)MOTOR_LAUNCH_PERMILLE*c.reference_counts_per_permille;
    float ki=MOTOR_DEFAULT_KI*MOTOR_CREEP_KI_MULTIPLIER*c.ki_period_scale;
    near(c.pi[0].integral,seed+ki*c.feedback.motor[0].error_mps,.001f);
    float old=c.pi[0].integral;
    assert(MotorControl_SetTarget(&c,0,dir*4.5f)==MOTOR_OK);
    step(0,0,0,0);
    near(c.pi[0].integral,old+ki*c.feedback.motor[0].error_mps,.001f);
    MotorControl_Stop(&c);
    assert(!c.feedback.motor[0].pwm_permille && !c.pi[0].output);
    assert(MotorControl_SetTarget(&c,0,-dir*4.0f)==MOTOR_OK);
    step(0,0,0,0);
    assert(!c.feedback.motor[0].pwm_permille);
    step(0,0,0,0);
    assert(c.feedback.motor[0].pwm_permille*dir<=-(int)MOTOR_LAUNCH_PERMILLE);
    MotorControl_Stop(&c);
    step(2,0,0,0);step(-2,0,0,0);
    assert(MotorControl_SetTarget(&c,0,-dir*4.0f)==MOTOR_OK);
    step(0,0,0,0);
    assert(fabsf(c.pi[0].integral)<1);
  }
  init();
  for(int j=0;j<6;j++)step(0,0,0,0);
  assert(MotorControl_SetTarget(&c,0,10.5f)==MOTOR_OK);
  step(0,0,0,0);
  near(c.pi[0].integral, .5f*MOTOR_LAUNCH_PERMILLE*c.reference_counts_per_permille+
       .5f*(MOTOR_CREEP_KI_MULTIPLIER+MOTOR_LOW_SPEED_KI_MULTIPLIER)*
       MOTOR_DEFAULT_KI*c.ki_period_scale*c.feedback.motor[0].error_mps,.001f);
  puts("1KHZ PASS 13 signed launch, once only, stop, blank, moving restart and fade");
  return 0;
}
