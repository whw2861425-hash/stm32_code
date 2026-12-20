#include "motor_driver.h"
#include "motor_output.h"
#include "mock_hal.h"
#include "motor_tuning_example.h"
#include "factory_pi_reference.h"
#include <assert.h>
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>

static unsigned groups;
static MotorControl c;
static uint16_t counts[4];
static void init_at_counts(void)
{
  MotorControl_Init(&c, counts);
  /* Generic math tests explicitly use +1. The installed board's defaults
     is tested separately against the user's actual measured counts below. */
  for (unsigned i=0;i<4;++i) {
    MotorConfig p=c.config[i]; p.encoder_sign=1;
    assert(MotorControl_Configure(&c,(uint8_t)i,&p)==MOTOR_OK);
  }
}
static void init(void) { memset(counts,0,sizeof counts); init_at_counts(); }
static void tick(int a, int b, int cc, int d)
{
  const int delta[4] = {a,b,cc,d};
  for (unsigned i=0; i<4; ++i) counts[i] = (uint16_t)(counts[i]+delta[i]);
  MotorControl_Tick(&c, counts);
}
static void near(float x, float y, float tolerance) { assert(fabsf(x-y) <= tolerance); }
static void pass(const char *name) { ++groups; printf("PASS %02u %s\n", groups, name); }
static void stopped(void)
{
  assert(c.feedback.mode == MOTOR_IDLE);
  for (unsigned i=0; i<4; ++i) {
    assert(c.feedback.motor[i].pwm_permille == 0);
    assert(c.feedback.motor[i].target_rpm == 0);
    assert(c.feedback.motor[i].integral == 0);
    assert(c.pi[i].output == 0 && c.pi[i].previous_error == 0 && c.pi[i].integral == 0);
    assert(c.feedback.motor[i].pi_output == 0 && c.feedback.motor[i].previous_error == 0);
    assert(c.feedback.motor[i].target_mps == 0 && c.feedback.motor[i].ramp_mps == 0);
    assert(c.feedback.motor[i].integral_counts == 0 && c.feedback.motor[i].pi_output_counts == 0);
    assert(c.feedback.motor[i].previous_error_mps == 0 && c.feedback.motor[i].pwm_reference_counts == 0);
  }
}
static void core_tests(void)
{
  memset(counts,0,sizeof counts); MotorControl_Init(&c,counts); stopped();
  const int expected_encoder_sign[4]={-1,-1,1,1};
  for (unsigned i=0;i<4;++i) assert(c.config[i].encoder_sign==expected_encoder_sign[i]);
  /* Archived pre-reversal samples permuted from old B/C/D/A into new A/B/C/D. */
  const int forward_raw[4]={23877,26037,-25408,-22172};
  const int reverse_raw[4]={-23696,-25739,25136,23206};
  int previous_raw[4]={0};
  for (int k=1;k<=100;++k) {
    int step[4];
    for (unsigned i=0;i<4;++i) {
      int now=forward_raw[i]*k/100;
      step[i]=now-previous_raw[i]; previous_raw[i]=now;
    }
    tick(step[0],step[1],step[2],step[3]);
  }
  for (unsigned i=0;i<4;++i)
    assert(c.feedback.motor[i].total_count==forward_raw[i]*expected_encoder_sign[i] &&
           c.feedback.motor[i].total_count<0);
  memset(counts,0,sizeof counts); MotorControl_Init(&c,counts);
  memset(previous_raw,0,sizeof previous_raw);
  for (int k=1;k<=100;++k) {
    int step[4];
    for (unsigned i=0;i<4;++i) {
      int now=reverse_raw[i]*k/100;
      step[i]=now-previous_raw[i]; previous_raw[i]=now;
    }
    tick(step[0],step[1],step[2],step[3]);
  }
  for (unsigned i=0;i<4;++i)
    assert(c.feedback.motor[i].total_count==reverse_raw[i]*expected_encoder_sign[i] &&
           c.feedback.motor[i].total_count>0);
  pass("reoriented encoder defaults: archived old forward/reverse reverse sign in the new frame");
  init(); stopped();
  for (unsigned i=0;i<4;++i) assert(c.config[i].output_limit==1000);
  assert(g_motor_config_request.output_limit==1000);
  for (unsigned i=0;i<4;++i) near(c.config[i].slew_rpm_s,780,.000001f);
  near(g_motor_config_request.slew_rpm_s,780,.000001f);
  pass("boot stopped / full PWM defaults and configuration mailbox");
  const float full_targets[4]={390,-390,390,-390};
  assert(MotorControl_SetTargets(&c,full_targets)==MOTOR_OK);
  for (unsigned k=0;k<150;++k) { MotorControl_KeepAlive(&c); tick(1,-1,1,-1); }
  for (unsigned i=0;i<4;++i) {
    int duty=c.feedback.motor[i].pwm_permille;
    assert((i&1U) ? duty < -300 : duty > 300);
    assert(duty>=-1000 && duty<=1000);
    assert(fabsf(c.feedback.motor[i].pi_output_counts)<=16800.0f);
  }
  assert(!c.feedback.faults);
  MotorControl_Stop(&c); stopped();
  pass("four-axis speed PI exceeds old cap in both directions and stays within full range");
  /* Native units agree with one original reference update, not Ki*dt. */
  const float reference_bias=70.0f*(3.14159265358979f*.065f/60.0f);
  const float reference_pwm_counts=1070.0f*reference_bias;
  assert(MOTOR_PERIOD_MS==10);
  near(MOTOR_MPS_PER_RPM*70.0f,.2382373f,.000001f);
  for (unsigned i=0;i<4;++i) {
    near(c.config[i].kp,700,.000001f);
    near(c.config[i].ki,370,.000001f);
    MotorPIState native={0};
    near(MotorPI_UpdateDiscrete(&native,reference_bias,c.config[i].kp,
                               c.config[i].ki,5040),reference_pwm_counts,.0001f);
  }
  near(g_motor_config_request.kp,c.config[0].kp,.000001f);
  near(g_motor_config_request.ki,c.config[0].ki,.000001f);
  pass("native 65 mm wheel, 10 ms period, m/s error, 700/370 discrete counts gains");
  counts[0]=65530; counts[1]=5; init_at_counts();
  tick(16,-16,0,0); assert(c.feedback.motor[0].delta==16 && c.feedback.motor[1].delta==-16);
  assert(c.feedback.motor[0].total_count==16 && c.feedback.motor[1].total_count==-16);
  tick(-16,16,0,0); assert(c.feedback.motor[0].delta==-16 && c.feedback.motor[1].delta==16);
  pass("16-bit wrap in both directions");
  init(); c.feedback.motor[0].total_count=2147483640LL;
  tick(733,0,0,0); assert(c.feedback.motor[0].total_count==2147484373LL); pass("64-bit accumulation");
  init();
  for (unsigned k=1; k<=200; ++k) {
    int total=(int)llround(1466.985*(double)k);
    tick(total-(int)c.feedback.motor[0].total_count,0,0,0);
  }
  assert(c.feedback.motor[0].total_count==293397);
  near((float)c.feedback.motor[0].total_count*60.0f/(22569.0f*2.0f),390,0.0001f);
  pass("390 RPM accumulated quantization (1466.985 counts / 10 ms)");
  init(); tick(733,0,0,0);
  near(c.feedback.motor[0].raw_rpm,733.0f*6000.0f/22569.0f,0.001f);
  near(c.feedback.motor[0].filtered_rpm,c.feedback.motor[0].raw_rpm*.25f,0.001f);
  pass("RPM conversion and alpha 0.25");
  init(); MotorConfig p=c.config[1]; p.encoder_sign=-1;
  assert(MotorControl_Configure(&c,1,&p)==MOTOR_OK); tick(10,10,-10,-10);
  assert(c.feedback.motor[0].delta==10 && c.feedback.motor[1].delta==-10);
  assert(c.feedback.motor[2].delta==-10 && c.feedback.motor[3].delta==-10); pass("independent encoder signs");
  init(); float rpm[4]={30,-60,120,-390}; assert(MotorControl_SetTargets(&c,rpm)==MOTOR_OK);
  tick(0,0,0,0);
  near(c.feedback.motor[0].ramp_rpm,7.80f,.0001f);
  near(c.feedback.motor[1].ramp_rpm,-7.80f,.0001f);
  assert(c.feedback.motor[0].pi_output>0 && c.feedback.motor[1].pi_output<0);
  /* Retain sub-permille float history while mapping to integer duty. */
  for (unsigned k=0;k<3;++k) tick(0,0,0,0);
  assert(c.feedback.motor[0].pwm_permille>0 && c.feedback.motor[1].pwm_permille<0);
  for (unsigned k=0;k<50;++k) { MotorControl_KeepAlive(&c); tick(20,-40,80,-260); }
  assert(c.feedback.motor[0].target_rpm==30 && c.feedback.motor[3].target_rpm==-390);
  assert(c.feedback.motor[0].total_count==1000 && c.feedback.motor[1].total_count==-2000);
  pass("atomic four-axis commands and independent PI / slew");
  init(); p=c.config[0]; p.kp=1000; p.ki=370; p.output_limit=1;
  assert(MotorControl_Configure(&c,0,&p)==MOTOR_OK); MotorControl_SetTarget(&c,0,390);
  for (unsigned k=0;k<90;++k) { MotorControl_KeepAlive(&c); tick(1,0,0,0); }
  assert(c.feedback.motor[0].pwm_permille==1);
  assert(c.feedback.motor[0].integral_counts==0);
  pass("PI saturation blocks outward integration");
  init(); p=c.config[0]; p.kp=0; p.ki=2;
  MotorControl_Configure(&c,0,&p); MotorControl_SetTarget(&c,0,30); tick(0,0,0,0);
  near(c.feedback.motor[0].integral,2*7.80f*MOTOR_MPS_PER_RPM*1000/16800,.00001f);
  c.pi[0].integral=5040; c.pi[0].output=5040; tick(733,0,0,0);
  assert(c.feedback.motor[0].integral<300); pass("discrete integral per 10 ms update and saturation recovery");
  MotorControl_SetTarget(&c,0,0); stopped(); pass("zero target immediately resets integral and output");
  init(); MotorControl_SetOpen(&c,0,300); tick(1,0,0,0);
  assert(c.feedback.motor[0].pwm_permille==300);
  MotorControl_SetOpen(&c,0,-300); tick(-1,0,0,0);
  assert(c.feedback.motor[0].pwm_permille==0 && c.feedback.motor[0].reversing);
  assert(c.feedback.motor[0].direction==1);
  tick(-1,0,0,0); assert(c.feedback.motor[0].pwm_permille==-300 && c.feedback.motor[0].direction==-1);
  pass("reversal blank lasts a full control cycle");
  init(); MotorControl_SetTarget(&c,0,60); tick(0,0,0,0);
  c.pi[0].integral=100;
  MotorControl_SetTarget(&c,0,-60); assert(c.feedback.motor[0].integral==0);
  assert(c.pi[0].output==0 && c.pi[0].previous_error==0 && c.pi[0].integral==0);
  pass("target reversal clears integral");
  init(); rpm[0]=60; rpm[1]=NAN; rpm[2]=0; rpm[3]=0;
  assert(MotorControl_SetTargets(&c,rpm)==MOTOR_INVALID); stopped();
  assert(MotorControl_SetTarget(&c,4,30)==MOTOR_INVALID);
  assert(MotorControl_SetTarget(&c,0,391)==MOTOR_OK && c.feedback.motor[0].target_rpm==391);
  assert(MotorControl_SetTarget(&c,0,-100000)==MOTOR_OK && c.feedback.motor[0].target_rpm==-100000);
  MotorControl_Stop(&c);
  assert(MotorControl_SetTarget(&c,0,INFINITY)==MOTOR_INVALID);
  assert(MotorControl_SetTargets(&c,NULL)==MOTOR_INVALID);
  pass("finite RPM above the former cap accepted; NaN / infinity / invalid channel / null rejected");
  p=c.config[0]; p.ki=NAN; assert(MotorControl_Configure(&c,0,&p)==MOTOR_INVALID);
  p=c.config[0]; p.output_limit=1001; assert(MotorControl_Configure(&c,0,&p)==MOTOR_INVALID);
  p=c.config[0]; p.encoder_sign=0; assert(MotorControl_Configure(&c,0,&p)==MOTOR_INVALID);
  p=c.config[0]; p.slew_rpm_s=0; assert(MotorControl_Configure(&c,0,&p)==MOTOR_INVALID);
  MotorControl_SetTarget(&c,0,30); p=c.config[0];
  assert(MotorControl_Configure(&c,0,&p)==MOTOR_BUSY);
  assert(MotorControl_Configure(&c,1,&p)==MOTOR_OK); pass("config validation and per-axis stopped-only edits");
  assert(MotorControl_SetOpen(&c,1,100)==MOTOR_BUSY);
  MotorControl_Stop(&c); p=c.config[1]; p.output_limit=300;
  assert(MotorControl_Configure(&c,1,&p)==MOTOR_OK);
  assert(MotorControl_SetOpen(&c,1,900)==MOTOR_OK); tick(0,1,0,0);
  assert(c.feedback.motor[1].pwm_permille==300);
  assert(MotorControl_SetTarget(&c,0,30)==MOTOR_BUSY);
  assert(MotorControl_SetOpen(&c,0,1001)==MOTOR_INVALID);
  pass("diagnostic / PI exclusion and shared output limit");
  init(); MotorControl_SetTarget(&c,0,30);
  for (unsigned k=0;k<49;++k) tick(1,0,0,0);
  assert(c.feedback.faults==0);
  assert(MotorControl_SetTarget(&c,0,NAN)==MOTOR_INVALID);
  tick(1,0,0,0); assert(c.feedback.faults==MOTOR_FAULT_TIMEOUT); stopped();
  pass("500 ms timeout boundary; invalid update does not renew");
  assert(MotorControl_SetTarget(&c,0,30)==MOTOR_FAULT);
  assert(MotorControl_KeepAlive(&c)==MOTOR_FAULT);
  MotorControl_ClearFaults(&c); tick(1,0,0,0); stopped(); assert(!c.feedback.faults);
  pass("fault latching and clear does not restart");
  init(); MotorControl_SetTarget(&c,0,30); MotorControl_SetTarget(&c,1,30);
  for (unsigned k=0;k<50;++k) { MotorControl_SetTarget(&c,1,30); tick(1,1,0,0); }
  assert(c.feedback.faults==MOTOR_FAULT_TIMEOUT && c.feedback.fault_channels==1); stopped();
  pass("single-channel update cannot hide another channel timeout");
  init(); c.feedback.time_ms=UINT32_MAX-249; MotorControl_SetOpen(&c,0,50);
  for (unsigned k=0;k<49;++k) tick(1,0,0,0);
  assert(!c.feedback.faults); tick(1,0,0,0); assert(c.feedback.faults==MOTOR_FAULT_TIMEOUT);
  pass("watchdog survives uint32 clock wrap");
  init(); MotorControl_SetOpen(&c,0,200);
  for (unsigned k=0;k<79;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(!c.feedback.faults && c.no_feedback_ms[0]==490);
  MotorControl_KeepAlive(&c); tick(0,0,0,0);
  assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK && c.feedback.fault_channels==1); stopped();
  pass("300 ms grace + 500 ms no-feedback, diagnostic path");
  init(); p=c.config[3]; p.kp=1000; p.ki=10000;
  MotorControl_Configure(&c,3,&p); MotorControl_SetTarget(&c,3,60);
  for (unsigned k=0;k<78;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(!c.feedback.faults); tick(0,0,0,1); assert(c.no_feedback_ms[3]==0);
  for (unsigned k=0;k<49;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(!c.feedback.faults); MotorControl_KeepAlive(&c); tick(0,0,0,0);
  assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK && c.feedback.fault_channels==8); stopped();
  pass("speed-loop no-feedback detector and movement resets its timer");
  init(); p=c.config[0]; p.kp=1000; p.ki=10000; MotorControl_Configure(&c,0,&p); MotorControl_SetTarget(&c,0,29);
  for (unsigned k=0;k<125;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(c.feedback.faults==MOTOR_FAULT_NO_FEEDBACK && c.feedback.fault_channels==1); stopped();
  pass("29 RPM with high output and missing feedback faults and stops all axes");
  MotorControl_ClearFaults(&c); MotorControl_SetOpen(&c,0,199);
  for (unsigned k=0;k<125;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(!c.feedback.faults); pass("output below 20 percent does not trigger no-feedback");
  init(); MotorControl_SetOpen(&c,0,200);
  for (unsigned k=0;k<70;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(c.no_feedback_ms[0]>0); MotorControl_SetOpen(&c,0,-200);
  tick(0,0,0,0); tick(0,0,0,0); assert(c.no_feedback_ms[0]==0);
  for (unsigned k=0;k<29;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(!c.feedback.faults && c.no_feedback_ms[0]==0);
  pass("reversal restarts no-feedback grace");
}

static void port_tests(void)
{
  /* Compare against the EXTRACTED manufacturer functions, not a rewrite of
     MotorPI_Update. Keep this trace below saturation and without reversals,
     where the factory recurrence must agree with the protected port. */
  init();
  const float targets[4]={30,60,90,120};
  MotorConfig p=c.config[0]; p.kp=370; p.ki=370; p.slew_rpm_s=3900;
  for (unsigned i=0;i<4;++i) assert(MotorControl_Configure(&c,(uint8_t)i,&p)==MOTOR_OK);
  assert(MotorControl_SetTargets(&c,targets)==MOTOR_OK);
  for (unsigned k=0;k<20;++k) {
    MotorControl_KeepAlive(&c);
    tick(3+(int)(k%7),5+(int)(k%11),7+(int)(k%5),11+(int)(k%13));
    for (unsigned i=0;i<4;++i) {
      const MotorFeedback *f=&c.feedback.motor[i];
      FactoryPI_Update(i,f->raw_mps,f->ramp_mps,p.kp,p.ki);
      near(f->pi_output_counts,factory_observed_output[i],.001f);
      near(f->error_rpm*MOTOR_MPS_PER_RPM,f->error_mps,.000001f);
      assert(f->pi_output_counts>0 && f->pi_output_counts<5040 && !f->reversing);
    }
  }
  pass("four-axis unsaturated trace agrees with extracted WHEELTEC PI bodies");

  MotorPIState a={0}, b={0};
  for (unsigned k=0;k<100;++k) MotorPI_Update(&a,10,1,2,.01f,300);
  for (unsigned k=0;k<200;++k) MotorPI_Update(&b,10,1,2,.005f,300);
  near(a.output,30,.001f); near(b.output,30,.001f); near(a.output,b.output,.001f);
  pass("100 Hz / 200 Hz match for one second using explicit Ki period scaling");

  MotorPI_Reset(&a);
  near(MotorPI_Update(&a,400,1,0,.005f,300),300,.0001f);
  near(MotorPI_Update(&a,350,1,0,.005f,300),250,.0001f);
  assert(a.previous_error==350);
  pass("saturated PWM history follows incremental recurrence, not position PI");

  MotorPI_Reset(&a); MotorPI_Reset(&b);
  for (unsigned k=0;k<100;++k) {
    near(MotorPI_Update(&a,450,1,2,.005f,300),300,.0001f);
    near(MotorPI_Update(&b,-450,1,2,.005f,300),-300,.0001f);
    assert(a.integral==0 && b.integral==0);
  }
  near(MotorPI_Update(&a,400,1,2,.005f,300),254,.0001f);
  near(MotorPI_Update(&b,-400,1,2,.005f,300),-254,.0001f);
  assert(a.integral==4 && b.integral==-4);
  pass("positive / negative anti-windup and recovery from saturation");

  MotorPI_Reset(&a);
  for (unsigned k=0;k<200;++k) MotorPI_Update(&a,1,0,1,.005f,300);
  near(a.output,1,.0001f); near(a.integral,1,.0001f);
  pass("sub-permille integral increments survive hardware output quantization");

  MotorPI_Reset(&a);
  for (unsigned k=0;k<500;++k) MotorPI_Update(&a,1,0,100,.005f,10);
  near(a.output,10,.0001f); near(a.integral,10,.0001f);
  MotorPI_Reset(&a); assert(a.output==0 && a.integral==0 && a.previous_error==0);
  pass("integral contribution limit and complete PI history reset");

  init(); p=c.config[0]; p.kp=0; p.ki=0;
  assert(MotorControl_Configure(&c,0,&p)==MOTOR_OK);
  assert(MotorControl_SetTarget(&c,0,60)==MOTOR_OK);
  for (unsigned k=0;k<90;++k) { MotorControl_KeepAlive(&c); tick(0,0,0,0); }
  assert(c.feedback.motor[0].pwm_permille==0 && c.feedback.motor[0].pi_output==0);
  assert(c.feedback.motor[0].integral==0 && !c.feedback.faults);
  pass("zero gains produce no accumulated PWM");
}

static TIM_TypeDef regs[6];
TIM_HandleTypeDef htim1={&regs[0]}, htim3={&regs[1]}, htim4={&regs[2]};
TIM_HandleTypeDef htim5={&regs[3]}, htim6={&regs[4]}, htim8={&regs[5]};
GPIO_TypeDef mock_gpio_c, mock_gpio_d;
uint32_t mock_primask, mock_time_ms;
static uint32_t low_since[4];
static int8_t last_dir[4];
static unsigned starts_pwm, starts_encoder, starts_base;
static uint32_t channel_mode(unsigned i)
{
  uint32_t reg=i<2 ? htim5.Instance->CCMR1 : htim5.Instance->CCMR2;
  return (reg >> ((i&1)*8)) & TIM_CCMR1_OC1M;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value)
{
  const uint16_t one[4]={1,4,256,1024}, two[4]={2,8,512,2048};
  for (unsigned i=0;i<4;++i) {
    if (port != (i<2 ? GPIOC : GPIOD) || !(pin & (one[i]|two[i]))) continue;
    assert(channel_mode(i)==TIM_OCMODE_FORCED_INACTIVE);
    if (value==GPIO_PIN_RESET && (port->ODR & (one[i]|two[i]))) low_since[i]=mock_time_ms;
    if (value==GPIO_PIN_SET) {
      int8_t dir=pin & one[i] ? 1 : -1;
      if (last_dir[i] && dir!=last_dir[i]) assert((uint32_t)(mock_time_ms-low_since[i])>=MOTOR_PERIOD_MS);
      last_dir[i]=dir;
    }
  }
  if (value) port->ODR |= pin; else port->ODR &= ~pin;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t ch)
{ assert(t==&htim5 && ch<=12 && ch%4==0); ++starts_pwm; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t,uint32_t ch)
{ assert(t!=&htim5 && ch==TIM_CHANNEL_ALL); ++starts_encoder; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t)
{ assert(t==&htim6); ++starts_base; return HAL_OK; }
void Error_Handler(void) { assert(0); }
static MotorSnapshot snapshot(void)
{ MotorSnapshot s; assert(Motor_GetFeedback(&s)==MOTOR_OK); return s; }
static void hardware_tick(int a,int b,int cc,int d)
{
  /* Physical-forward raw counts after paired output/feedback correction. */
  htim3.Instance->CNT=(uint16_t)(htim3.Instance->CNT-a);
  htim1.Instance->CNT=(uint16_t)(htim1.Instance->CNT-b);
  htim8.Instance->CNT=(uint16_t)(htim8.Instance->CNT+cc);
  htim4.Instance->CNT=(uint16_t)(htim4.Instance->CNT+d);
  mock_time_ms+=MOTOR_PERIOD_MS;
  HAL_TIM_PeriodElapsedCallback(&htim6);
}
static void all_forced(void)
{
  for (unsigned i=0;i<4;++i) assert(channel_mode(i)==TIM_OCMODE_FORCED_INACTIVE);
  assert(mock_gpio_c.ODR==0 && mock_gpio_d.ODR==0);
}
static void driver_tests(void)
{
  memset(regs,0,sizeof regs); htim5.Instance->ARR=11999;
  htim5.Instance->CCMR1=htim5.Instance->CCMR2=0x6868;
  Motor_Init(); all_forced();
  assert(starts_pwm==4 && starts_encoder==4 && starts_base==1);
  assert(snapshot().mode==MOTOR_IDLE); pass("actual driver boot: four PWM + four encoders + TIM6 start");
  assert(Motor_SetOpenLoop(0,1000)==MOTOR_OK); hardware_tick(1,0,0,0);
  assert(snapshot().motor[0].pwm_permille==1000 && htim5.Instance->CCR1==12000);
  assert(channel_mode(0)==TIM_OCMODE_PWM1);
  Motor_StopAll(); all_forced();
  assert(Motor_SetOpenLoop(1,-1000)==MOTOR_OK); hardware_tick(0,-1,0,0);
  assert(snapshot().motor[1].pwm_permille==-1000 && htim5.Instance->CCR2==12000);
  Motor_StopAll(); all_forced();
  pass("hardware maps full positive/negative duty to ARR+1 and stop forces low");
  /* Connector pins stay fixed while the physical motors change channels. */
  const uint16_t forward_pin[4]={1,8,512,1024}, reverse_pin[4]={2,4,256,2048};
  for(unsigned i=0;i<4;++i) {
    GPIO_TypeDef *port=i<2 ? GPIOC : GPIOD;
    for(int direction=1;direction>=-1;direction-=2) {
      assert(Motor_SetOpenLoop((uint8_t)i,(int16_t)(direction*200))==MOTOR_OK);
      hardware_tick(0,0,0,0); hardware_tick(0,0,0,0);
      assert(port->ODR==(direction>0 ? forward_pin[i] : reverse_pin[i]));
      assert(snapshot().motor[i].pwm_permille==direction*200);
      Motor_StopAll(); all_forced();
    }
  }
  pass("reoriented polarity: A/D forward use IN1, B/C use IN2; reverse and stop verified");
  /* Isolate this new direction sweep from subsequent boot-state scenarios. */
  Motor_Init(); all_forced();
  g_motor_target_rpm[0]=30; Motor_Process(); hardware_tick(0,0,0,0);
  assert(snapshot().mode==MOTOR_IDLE);
  ++g_motor_submit_seq; Motor_Process(); hardware_tick(1,0,0,0);
  assert(snapshot().mode==MOTOR_SPEED && g_motor_ack_seq==g_motor_submit_seq);
  pass("debugger array alone cannot start; sequence commits");
  Motor_StopAll(); all_forced();
  const float native_targets[4]={.1f,-.2f,.3f,-390.0f*MOTOR_MPS_PER_RPM};
  assert(Motor_SetTargetsMPS(native_targets)==MOTOR_OK);
  MotorSnapshot native_snapshot=snapshot();
  for (unsigned i=0;i<4;++i) near(native_snapshot.motor[i].target_mps,native_targets[i],.000001f);
  float invalid_mps[4]={.2f,NAN,0,0};
  assert(Motor_SetTargetsMPS(invalid_mps)==MOTOR_INVALID);
  assert(Motor_SetTargetsMPS(NULL)==MOTOR_INVALID);
  assert(Motor_SetTargetMPS(4,0)==MOTOR_INVALID);
  assert(Motor_SetTargetMPS(0,INFINITY)==MOTOR_INVALID);
  assert(Motor_SetTargetMPS(0,FLT_MAX)==MOTOR_INVALID);
  assert(snapshot().motor[0].target_rpm==native_snapshot.motor[0].target_rpm);
  Motor_StopAll();
  assert(Motor_SetTargetMPS(0,390.0f*MOTOR_MPS_PER_RPM)==MOTOR_OK);
  near(snapshot().motor[0].target_rpm,390,.0001f);
  Motor_StopAll();
  pass("native m/s public API: atomic conversion, old nominal speed and numerical overflow rejection");
  float rpm[4]={60,-60,90,-90}; assert(Motor_SetTargetsRPM(rpm)==MOTOR_OK);
  mock_primask=1; MotorSnapshot s=snapshot(); assert(mock_primask==1); mock_primask=0;
  for (unsigned i=0;i<4;++i) assert(s.motor[i].target_rpm==rpm[i]);
  assert(!(g_motor_feedback_seq&1)); pass("coherent snapshot and PRIMASK restoration");
  Motor_StopAll(); assert(Motor_SetOpenLoop(0,300)==MOTOR_OK); hardware_tick(1,0,0,0);
  assert(htim5.Instance->CCR1==3600 && channel_mode(0)==TIM_OCMODE_PWM1);
  uint32_t other=htim5.Instance->CCMR1 & (TIM_CCMR1_OC1M << 8);
  assert(Motor_SetOpenLoop(0,-300)==MOTOR_OK); hardware_tick(-1,0,0,0);
  assert(channel_mode(0)==TIM_OCMODE_FORCED_INACTIVE && snapshot().motor[0].pwm_permille==0);
  assert((htim5.Instance->CCMR1 & (TIM_CCMR1_OC1M << 8))==other);
  hardware_tick(-1,0,0,0); assert(channel_mode(0)==TIM_OCMODE_PWM1 && htim5.Instance->CCR1==3600);
  assert(snapshot().motor[0].pwm_permille==-300);
  pass("real output module: forced-low before GPIO reversal, preload restored, other channel preserved");
  Motor_StopAll(); assert(g_motor_target_rpm[0]==0); hardware_tick(0,0,0,0); all_forced();
  pass("stop immediately forces low and discards debugger targets");
  assert(Motor_SetTargetRPM(0,60)==MOTOR_OK);
  for (unsigned k=0;k<49;++k) hardware_tick(1,0,0,0);
  assert(!snapshot().faults); hardware_tick(1,0,0,0);
  assert(snapshot().faults==MOTOR_FAULT_TIMEOUT); all_forced();
  /* Pending stale debugger submit is consumed by clear, never restarted. */
  g_motor_target_rpm[0]=60; ++g_motor_submit_seq; Motor_ClearFaults(); Motor_Process();
  hardware_tick(0,0,0,0); assert(!snapshot().faults && snapshot().mode==MOTOR_IDLE); all_forced();
  pass("hardware timeout stops all; clear discards pending commands");
  MotorConfig p={1000,10000,390,300,-1}; assert(Motor_Configure(3,&p)==MOTOR_OK);
  assert(Motor_SetTargetRPM(3,60)==MOTOR_OK);
  assert(Motor_SetTargetRPM(0,60)==MOTOR_OK);
  for (unsigned k=0;k<80;++k) { Motor_KeepAlive(); hardware_tick(1,0,0,0); }
  assert(snapshot().faults==MOTOR_FAULT_NO_FEEDBACK && snapshot().fault_channels==8); all_forced();
  pass("late-axis no-feedback fault also zeroes earlier-axis hardware outputs");
  Motor_ClearFaults();
  g_motor_config_request=(MotorConfig){3,4,390,250,1}; g_motor_config_channel=2;
  ++g_motor_config_seq; Motor_Process(); assert(g_motor_last_result==MOTOR_OK);
  assert(Motor_GetConfig(2,&p)==MOTOR_OK && p.encoder_sign==1 && p.output_limit==250);
  assert(g_motor_config_ack==g_motor_config_seq); pass("debugger configuration mailbox");
  /* Restore physical calibration after the arbitrary mailbox/config probes. */
  p.encoder_sign=MOTOR_ENCODER_SIGN_C; assert(Motor_Configure(2,&p)==MOTOR_OK);
  assert(Motor_GetConfig(3,&p)==MOTOR_OK);
  p.encoder_sign=MOTOR_ENCODER_SIGN_D; assert(Motor_Configure(3,&p)==MOTOR_OK);
  g_test_request=1; Motor_Process(); hardware_tick(1,0,0,0); Motor_Process();
  assert(g_test_state==1); Motor_StopAll(); Motor_Process(); hardware_tick(0,0,0,0);
  assert(g_test_state==5 && snapshot().mode==MOTOR_IDLE); all_forced();
  pass("manual diagnostic remains stopped after explicit stop");
  /* Delivered bounded tuning client: manually requested, never auto-started. */
  Motor_ClearFaults();
  MotorTuningExample_Process(); hardware_tick(0,0,0,0);
  assert(snapshot().mode==MOTOR_IDLE);
  g_tuning_channel=0; g_tuning_rpm=30; ++g_tuning_request_seq;
  MotorTuningExample_Process();
  for (unsigned k=0;k<500;++k) { hardware_tick(113,0,0,0); MotorTuningExample_Process(); }
  assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
  pass("optional tuning client: manual start, 100 ms renewal, automatic five-second stop");
  ++g_tuning_request_seq; MotorTuningExample_Process(); hardware_tick(1,0,0,0);
  Motor_StopAll(); MotorTuningExample_Process();
  for (unsigned k=0;k<75;++k) { hardware_tick(0,0,0,0); MotorTuningExample_Process(); }
  assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
  pass("optional tuning client never restarts after stop");
  ++g_tuning_request_seq; MotorTuningExample_Process();
  for (unsigned k=0;k<50;++k) hardware_tick(1,0,0,0);
  assert(snapshot().faults==MOTOR_FAULT_TIMEOUT); MotorTuningExample_Process();
  Motor_ClearFaults(); MotorTuningExample_Process(); hardware_tick(0,0,0,0);
  assert(snapshot().mode==MOTOR_IDLE); all_forced();
  pass("tuning-client absence still triggers watchdog; clear cannot resume it");
  g_tuning_channel=0; g_tuning_rpm=30;
  unsigned diagnostic_phases=0;
  g_test_request=1; Motor_Process(); MotorTuningExample_Process();
  for (unsigned k=0;k<1150 && g_test_state!=4;++k) {
    s=snapshot();
    int delta[4];
    for (unsigned i=0;i<4;++i) delta[i]=s.motor[i].pwm_permille>0 ? 1 : (s.motor[i].pwm_permille<0 ? -1 : 0);
    hardware_tick(delta[0],delta[1],delta[2],delta[3]); Motor_Process();
    if (g_test_state>=1 && g_test_state<=3 &&
        !(diagnostic_phases & (1U<<g_test_state))) {
      diagnostic_phases |= 1U<<g_test_state;
      ++g_tuning_request_seq; MotorTuningExample_Process();
      assert(g_tuning_result==MOTOR_BUSY && g_tuning_state==MOTOR_TUNING_REJECTED);
      assert(g_tuning_ack_seq==g_tuning_request_seq);
    } else MotorTuningExample_Process();
    s=snapshot();
    for (unsigned i=0;i<4;++i) assert(s.motor[i].target_rpm==0);
  }
  assert(g_test_state==4 && g_test_result_mask==0 && !snapshot().faults);
  for (unsigned i=0;i<4;++i) {
    assert(g_test_forward_ticks[i]>0 && g_test_reverse_ticks[i]<0);
  }
  all_forced(); pass("full manual A-D forward / pause / reverse diagnostic completes and stops");
  assert(diagnostic_phases==14U);
  pass("integrated tuning client rejects manual forward, idle pause and reverse phases");
  for (unsigned i=0;i<4;++i) assert(Motor_SetOpenLoop((uint8_t)i,200)==MOTOR_OK);
  hardware_tick(1,1,1,1); hardware_tick(1,1,1,1);
  s=snapshot();
  for (unsigned i=0;i<4;++i) assert(s.motor[i].pwm_permille==200 && s.motor[i].delta==1);
  assert(mock_gpio_c.ODR==(1U|8U) && mock_gpio_d.ODR==(512U|1024U));
  for (unsigned i=0;i<4;++i) assert(Motor_SetOpenLoop((uint8_t)i,-200)==MOTOR_OK);
  hardware_tick(-1,-1,-1,-1); all_forced();
  hardware_tick(-1,-1,-1,-1); s=snapshot();
  for (unsigned i=0;i<4;++i) assert(s.motor[i].pwm_permille==-200 && s.motor[i].delta==-1);
  assert(mock_gpio_c.ODR==(2U|4U) && mock_gpio_d.ODR==(256U|2048U));
  Motor_StopAll(); all_forced();
  pass("migrated motor pairs: forward/reverse GPIO, feedback and 10 ms reversal blank");

  /* A stop or clear must cancel even a request not yet processed by the
     tuning client; mode==IDLE alone cannot distinguish that stale request. */
  g_tuning_channel=0; g_tuning_rpm=30; ++g_tuning_request_seq;
  Motor_StopAll(); MotorTuningExample_Process();
  assert(g_tuning_ack_seq==g_tuning_request_seq && g_tuning_state==MOTOR_TUNING_CANCELLED);
  for (unsigned k=0;k<60;++k) { hardware_tick(0,0,0,0); MotorTuningExample_Process(); }
  assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
  pass("pending tuning request is discarded by explicit stop");
  ++g_tuning_request_seq; Motor_ClearFaults(); MotorTuningExample_Process();
  assert(g_tuning_ack_seq==g_tuning_request_seq && g_tuning_state==MOTOR_TUNING_CANCELLED);
  assert(snapshot().mode==MOTOR_IDLE); all_forced();
  pass("fault clear discards a pending tuning request, requiring a new sequence");

  g_tuning_channel=MOTOR_TUNING_ALL+1U; ++g_tuning_request_seq; MotorTuningExample_Process();
  assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
  g_tuning_channel=0;
  const float invalid_tuning_rpm[]={0.0f,-0.0f,NAN,INFINITY,-INFINITY};
  for (unsigned i=0;i<sizeof(invalid_tuning_rpm)/sizeof(invalid_tuning_rpm[0]);++i) {
    g_tuning_rpm=invalid_tuning_rpm[i]; ++g_tuning_request_seq; MotorTuningExample_Process();
    assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
    assert(g_tuning_ack_seq==g_tuning_request_seq);
    assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
  }
  pass("tuning client rejects invalid channel, zero, NaN and infinity without starting");

  g_tuning_channel=0; g_tuning_rpm=30; ++g_tuning_request_seq; MotorTuningExample_Process();
  assert(g_tuning_state==MOTOR_TUNING_RUNNING && g_tuning_result==MOTOR_OK);
  for (unsigned k=1;k<=500;++k) {
    hardware_tick(113,0,0,0);
    if (k>=100) {
      g_tuning_channel=2; g_tuning_rpm=60; ++g_tuning_request_seq;
    }
    MotorTuningExample_Process();
    if (k>=100 && k<500) {
      assert(g_tuning_result==MOTOR_BUSY && g_tuning_state==MOTOR_TUNING_RUNNING);
      assert(snapshot().motor[0].target_rpm==30 && snapshot().motor[2].target_rpm==0);
    }
    if (k==499) assert(g_tuning_state==MOTOR_TUNING_RUNNING);
  }
  assert(g_tuning_state==MOTOR_TUNING_DONE && snapshot().mode==MOTOR_IDLE);
  for (unsigned k=0;k<60;++k) { hardware_tick(0,0,0,0); MotorTuningExample_Process(); }
  assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
  pass("busy request traffic cannot starve renewal, extend five seconds or restart");

  const float test_rpm[]={30,-30,60,-60,70,-70,70.5f,-70.5f,390,-390};
  for (unsigned channel=0;channel<4;++channel) {
    for (unsigned phase=0;phase<sizeof(test_rpm)/sizeof(test_rpm[0]);++phase) {
      g_tuning_channel=channel; g_tuning_rpm=test_rpm[phase]; ++g_tuning_request_seq;
      MotorTuningExample_Process(); s=snapshot();
      assert(g_tuning_state==MOTOR_TUNING_RUNNING && g_tuning_result==MOTOR_OK);
      for (unsigned i=0;i<4;++i) assert(s.motor[i].target_rpm==(i==channel ? test_rpm[phase] : 0));
      for (unsigned k=0;k<500;++k) {
        int delta[4]={0};
        delta[channel]=(int)lroundf(test_rpm[phase]*22569.0f/6000.0f);
        hardware_tick(delta[0],delta[1],delta[2],delta[3]); MotorTuningExample_Process();
      }
      assert(g_tuning_state==MOTOR_TUNING_DONE && g_tuning_result==MOTOR_OK);
      assert(snapshot().mode==MOTOR_IDLE && !snapshot().faults); all_forced();
    }
  }
  pass("all four tuning channels: +/-30, +/-60, +/-70, fractional and +/-390 RPM, exclusive axis, renewal and exact five-second stop");
  g_tuning_channel=0; g_tuning_rpm=30; ++g_tuning_request_seq;
  MotorTuningExample_Process();
  assert(g_tuning_state==MOTOR_TUNING_RUNNING);
  uint32_t diagnostic_state=g_test_state;
  g_test_request=1; Motor_Process(); MotorTuningExample_Process();
  assert(g_motor_last_result==MOTOR_BUSY && g_test_request==0);
  assert(g_test_state==diagnostic_state && snapshot().motor[0].target_rpm==30);
  for (unsigned k=0;k<500;++k) {
    hardware_tick(113,0,0,0); Motor_Process(); MotorTuningExample_Process();
  }
  assert(g_tuning_state==MOTOR_TUNING_DONE && snapshot().mode==MOTOR_IDLE);
  assert(g_test_state==diagnostic_state && !snapshot().faults); all_forced();
  pass("manual diagnostic cannot interrupt or queue behind the five-second speed test");
  g_test_request=1; Motor_Process(); MotorTuningExample_Process();
  for(unsigned k=0;k<1150 && g_test_state!=4;++k) {
    s=snapshot(); int delta[4];
    for(unsigned i=0;i<4;++i)
      delta[i]=s.motor[i].pwm_permille>0 ? -1 : (s.motor[i].pwm_permille<0 ? 1 : 0);
    hardware_tick(delta[0],delta[1],delta[2],delta[3]); Motor_Process(); MotorTuningExample_Process();
  }
  assert(g_test_state==4 && g_test_result_mask==15U && !snapshot().faults);
  for(unsigned i=0;i<4;++i) assert(g_test_result_flags[i]==4U);
  all_forced(); pass("manual diagnostic rejects all four inverted feedback signs even when directions are opposite");
}
int main(void)
{
  MotorStatus status={1,2,3,MOTOR_OPEN_LOOP}, untouched=status;
  assert(Motor_GetStatus(NULL)==MOTOR_INVALID);
  mock_primask=1;
  assert(Motor_GetStatus(&status)==MOTOR_BUSY && mock_primask==1);
  assert(memcmp(&status,&untouched,sizeof status)==0);
  mock_primask=0;
  core_tests(); port_tests(); driver_tests();
  Motor_StopAll();
  const float targets[4]={30,0,0,0};
  assert(Motor_SetTargetsRPM(targets)==MOTOR_OK);
  MotorSnapshot before=snapshot();
  mock_primask=1;
  assert(Motor_GetStatus(&status)==MOTOR_OK && mock_primask==1);
  mock_primask=0;
  assert(status.time_ms==before.time_ms && status.faults==before.faults &&
         status.fault_channels==before.fault_channels && status.mode==MOTOR_SPEED);
  MotorSnapshot after=snapshot(); assert(memcmp(&before,&after,sizeof before)==0);
  for(unsigned k=0;k<500U/MOTOR_PERIOD_MS;++k) {
    hardware_tick(1,0,0,0); assert(Motor_GetStatus(&status)==MOTOR_OK);
  }
  assert(status.faults==MOTOR_FAULT_TIMEOUT && status.fault_channels==1 && status.mode==MOTOR_IDLE);
  all_forced();
  printf("STATUS SIZE: %u bytes; feedback %u bytes\n",(unsigned)sizeof status,(unsigned)sizeof before);
  pass("status-only snapshot: null/uninitialized/IRQ mask/coherence; repeated status reads cannot renew watchdog");
  Motor_ClearFaults();
  const float extended[4]={30,-30,36,-36};
  assert(Motor_SetTargetsMPS(extended)==MOTOR_OK);
  MotorSnapshot extended_snapshot=snapshot();
  for(unsigned i=0;i<4;++i)near(extended_snapshot.motor[i].target_mps,extended[i],.00001f);
  float overflowing[4]={1,2,3,FLT_MAX};
  assert(Motor_SetTargetsMPS(overflowing)==MOTOR_INVALID);
  for(unsigned i=0;i<4;++i)assert(snapshot().motor[i].target_rpm==extended_snapshot.motor[i].target_rpm);
  assert(Motor_SetTargetMPS(0,-30)==MOTOR_OK && snapshot().motor[0].target_rpm<-8000);
  Motor_StopAll();all_forced();
  pass("large native m/s targets pass without clipping; late-axis numerical overflow rejects atomically");
  printf("ALL %u TEST GROUPS PASSED\n",groups);
  return 0;
}
