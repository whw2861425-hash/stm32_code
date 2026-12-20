#include "app_rtos.h"
#include "task.h"
#include "rtos_mock_hal.h"
#include "motor_driver.h"
#include "motor_tuning_example.h"
#include "chassis_command.h"
#include "chassis_serial.h"
#include "fused_odometry.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
void AppRTOS_TestStep(void);
void AppRTOS_TestServiceStep(void);
static TIM_TypeDef regs[6];
TIM_HandleTypeDef htim1={&regs[0]},htim3={&regs[1]},htim4={&regs[2]},
                  htim5={&regs[3]},htim6={&regs[4]},htim8={&regs[5]};
GPIO_TypeDef mock_gpio_c,mock_gpio_d;
uint32_t mock_primask,mock_time_ms,SystemCoreClock=400000000;
MockDWT mock_dwt;
MockCoreDebug mock_core_debug;
unsigned mock_yields;
static unsigned creations,notifications,base_starts,notify_pending,watermark_calls;
static unsigned servo_calls, adc_calls, command_calls;
static TickType_t expected_delay;
static TaskFunction_t functions[3];
#if defined(__MINGW32__) && defined(_WIN64)
/* This C-only mock abandons the scheduler stack without SEH cleanup.
   The Windows CRT longjmp frame walk can crash in RtlVirtualUnwind2 on this
   host (also reproduced with the archived, unmodified test). Keep this GCC
   built-in pair and its documented five-word buffer confined to the mock. */
static intptr_t scheduler_return[5];
#define SCHEDULER_SAVE() __builtin_setjmp(scheduler_return)
#define SCHEDULER_RETURN() __builtin_longjmp(scheduler_return,1)
#else
static jmp_buf scheduler_return;
#define SCHEDULER_SAVE() setjmp(scheduler_return)
#define SCHEDULER_RETURN() longjmp(scheduler_return,1)
#endif
TaskHandle_t xTaskCreateStatic(TaskFunction_t fn,const char *name,uint32_t size,
                              void *arg,UBaseType_t priority,StackType_t *stack,StaticTask_t *tcb)
{
  static const unsigned priorities[3]={5,1,2}, sizes[3]={768,768,512};
  assert(creations<3 && name && !arg && stack && tcb);
  assert(priority==priorities[creations] && size==sizes[creations]);
  functions[creations]=fn; tcb->id=++creations; return tcb;
}
void vTaskStartScheduler(void) { functions[0](NULL); assert(0); }
uint32_t ulTaskNotifyTake(BaseType_t clear,TickType_t timeout)
{ assert(clear==pdTRUE && timeout==portMAX_DELAY); SCHEDULER_RETURN(); }
void vTaskNotifyGiveFromISR(TaskHandle_t t,BaseType_t *wake)
{ assert(t->id==1); ++notifications; ++notify_pending; *wake=pdTRUE; }
TickType_t xTaskGetTickCount(void) { return mock_time_ms; }
void vTaskDelayUntil(TickType_t *last,TickType_t dt)
{ *last+=dt; if(expected_delay) {assert(dt==expected_delay);SCHEDULER_RETURN();} }
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t) { ++watermark_calls; return t->id; }
void Servo_Process(void) { ++servo_calls; }
void VoltageMonitor_RequestSample(void) { ++adc_calls; }
void MotorTelemetry_Process(void) {}
volatile MS901MSample g_imu_sample;
void IMU_Init(void) {}
void IMU_Process(void) {}
void MileageLog_Init(void) {}
void MileageLog_Process(void) {}
void RPiLink_Init(void) {}
void RPiLink_Service(void) { ++command_calls; }
void RPiLink_WatchdogTick(uint32_t now) { (void)now; }
void RPiLink_Transmit(void) {}
int RPiLink_DebugMotionAllowed(void) { return 1; }
static uint8_t rx_pending[256];
static uint16_t rx_length;
static uint32_t rx_epoch;
uint32_t UART2_DiscardReceive(void) { rx_length=0; return ++rx_epoch; }
uint16_t UART2_ReadStream(uint8_t *p,uint16_t cap,uint32_t *epoch)
{
  uint16_t count=rx_length<cap ? rx_length:cap;
  memcpy(p,rx_pending,count); rx_length-=count;
  memmove(rx_pending,rx_pending+count,rx_length); *epoch=rx_epoch;
  return count;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pins,GPIO_PinState state)
{ if(state) p->ODR|=pins; else p->ODR&=~pins; mock_dwt.CYCCNT+=100; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,uint32_t channel)
{ (void)h; (void)channel; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h,uint32_t channel)
{ (void)h; (void)channel; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h)
{ assert(h==&htim6); ++base_starts; return HAL_OK; }
void Error_Handler(void) { assert(0); }
static MotorSnapshot feedback(void)
{ MotorSnapshot s; assert(Motor_GetFeedback(&s)==MOTOR_OK); return s; }
static void forced(void)
{
  for(unsigned i=0;i<4;++i) {
    uint32_t reg=i<2?htim5.Instance->CCMR1:htim5.Instance->CCMR2;
    assert(((reg>>((i&1)*8))&TIM_CCMR1_OC1M)==TIM_OCMODE_FORCED_INACTIVE);
  }
}
static void tuning_tick(uint16_t counts[4], const int delta[4])
{
  static const int encoder_sign[4]={-1,-1,1,1};
  for(unsigned i=0;i<4;++i)
    counts[i]=(uint16_t)(counts[i]+delta[i]*encoder_sign[i]);
  mock_dwt.CYCCNT+=400000U;
  AppRTOS_TimerISR(counts);
  AppRTOS_TestStep();
}
static void service(void)
{ mock_time_ms=feedback().time_ms; AppRTOS_TestServiceStep(); }
static void targets_are(float rpm)
{
  MotorSnapshot s=feedback();
  for(unsigned i=0;i<4;++i) assert(s.motor[i].target_rpm==rpm);
}
static void begin_all(float rpm)
{
  g_tuning_channel=MOTOR_TUNING_ALL;
  g_tuning_rpm=rpm;
  ++g_tuning_request_seq;
  service();
  assert(g_tuning_state==MOTOR_TUNING_RUNNING && g_tuning_result==MOTOR_OK);
  assert(g_tuning_ack_seq==g_tuning_request_seq);
  targets_are(rpm);
}
static void all_tuning_tests(uint16_t counts[4])
{
  const int zero[4]={0};
  const float speeds[]={30,-30,60,-60,150,-150,300,-300,390,-390};
  Motor_ClearFaults(); service();
  for(unsigned run=0;run<sizeof(speeds)/sizeof(speeds[0]);++run) {
    float rpm=speeds[run];
    int step=(int)lroundf(rpm*22569.0f/60000.0f);
    const int delta[4]={step,step,step,step};
    begin_all(rpm);
    uint32_t start=feedback().time_ms;
    tuning_tick(counts,zero);
    MotorSnapshot first=feedback();
    for(unsigned i=0;i<4;++i) {
      assert(fabsf(first.motor[i].ramp_rpm-(rpm>0?.78f:-.78f))<.0001f);
      assert(first.motor[i].target_rpm==rpm);
    }
    for(unsigned k=2;k<=5000;++k) {
      tuning_tick(counts,delta);
      if(k%10U==0) service();
      assert(!feedback().faults);
      if(k==4999U) assert(g_tuning_state==MOTOR_TUNING_RUNNING);
    }
    assert(feedback().time_ms-start==5000U);
    assert(g_tuning_state==MOTOR_TUNING_DONE && feedback().mode==MOTOR_IDLE);
    targets_are(0); forced();
    for(unsigned k=0;k<20;++k) { tuning_tick(counts,zero); service(); }
    assert(feedback().mode==MOTOR_IDLE);
  }
  puts("RTOS PASS 07 all-wheel +/-30/60/150/300/390 RPM, same first 1ms ramp, renewal and exact 5s stop");

  const uint32_t bad_channels[]={MOTOR_TUNING_ALL+1U,UINT32_MAX};
  for(unsigned i=0;i<sizeof(bad_channels)/sizeof(bad_channels[0]);++i) {
    g_tuning_channel=bad_channels[i]; g_tuning_rpm=30;
    ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
    targets_are(0); forced();
  }
  g_tuning_channel=MOTOR_TUNING_ALL;
  const float bad_rpm[]={0,-0.0f,NAN,INFINITY,-INFINITY};
  for(unsigned i=0;i<sizeof(bad_rpm)/sizeof(bad_rpm[0]);++i) {
    g_tuning_rpm=bad_rpm[i]; ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
    assert(g_tuning_ack_seq==g_tuning_request_seq && feedback().mode==MOTOR_IDLE);
    targets_are(0); forced();
  }
  puts("RTOS PASS 08 all-wheel selector/RPM validation rejects without partial start");

  begin_all(150);
  const int moving[4]={56,56,56,56};
  for(unsigned k=1;k<=5000;++k) {
    tuning_tick(counts,moving);
    if(k%10U==0) {
      g_tuning_channel=3; g_tuning_rpm=-30; ++g_tuning_request_seq;
      service();
      if(k<5000U) {
        assert(g_tuning_result==MOTOR_BUSY && g_tuning_state==MOTOR_TUNING_RUNNING);
        targets_are(150);
      }
    }
    assert(!feedback().faults);
  }
  assert(g_tuning_state==MOTOR_TUNING_DONE && feedback().mode==MOTOR_IDLE);
  for(unsigned k=0;k<600;++k) { tuning_tick(counts,zero); service(); }
  targets_are(0); forced();
  puts("RTOS PASS 09 busy single-wheel requests cannot replace all-wheel targets, starve renewal or extend deadline");

  begin_all(150);
  for(unsigned k=1;k<=300;++k) { tuning_tick(counts,moving); if(k%10U==0) service(); }
  ++g_tuning_request_seq; g_motor_stop_request=1; service();
  assert(g_tuning_state==MOTOR_TUNING_CANCELLED && g_tuning_ack_seq==g_tuning_request_seq);
  targets_are(0); forced();
  ++g_tuning_request_seq; Motor_ClearFaults(); service();
  assert(g_tuning_ack_seq==g_tuning_request_seq && g_tuning_state==MOTOR_TUNING_CANCELLED);
  for(unsigned k=0;k<600;++k) { tuning_tick(counts,zero); service(); }
  assert(feedback().mode==MOTOR_IDLE && !feedback().faults); forced();
  puts("RTOS PASS 10 explicit stop/clear cancels all wheels and consumes stale requests without restart");

  begin_all(150);
  for(unsigned k=0;k<500;++k) tuning_tick(counts,moving); /* No service renewal. */
  assert(feedback().faults==MOTOR_FAULT_TIMEOUT && feedback().fault_channels==15U);
  service(); assert(g_tuning_state==MOTOR_TUNING_FAULT); forced();
  Motor_ClearFaults(); service();
  targets_are(0); assert(feedback().mode==MOTOR_IDLE);
  puts("RTOS PASS 11 absent all-wheel renewal still trips 500ms watchdog for all four axes");

  begin_all(300);
  const int missing_c[4]={113,113,0,113};
  for(unsigned k=1;k<=1500 && !feedback().faults;++k) {
    tuning_tick(counts,missing_c); if(k%10U==0) service();
  }
  service();
  assert(feedback().faults==MOTOR_FAULT_NO_FEEDBACK && feedback().fault_channels==4U);
  assert(g_tuning_state==MOTOR_TUNING_FAULT);
  targets_are(0); forced();
  Motor_ClearFaults(); service();
  puts("RTOS PASS 12 missing C-wheel feedback stops all four hardware outputs and cannot resume on clear");
}
static void rpm_update_tests(uint16_t counts[4])
{
  const int zero[4]={0}, moving[4]={11,11,11,11};
  Motor_ClearFaults(); service();
  g_tuning_mode=MOTOR_TUNING_RPM;
  g_tuning_channel=0; g_tuning_rpm=30; ++g_tuning_request_seq; service();
  assert(g_tuning_applied_channel==0 && g_tuning_applied_mode==MOTOR_TUNING_RPM);
  assert(g_tuning_applied_rpm==30 && g_tuning_remaining_ms==5000);
  g_tuning_rpm=12; /* A staged value alone is not a command. */
  for(unsigned k=1;k<=100;++k) { tuning_tick(counts,moving); if(k%10U==0) service(); }
  assert(feedback().motor[0].target_rpm==30 && g_tuning_applied_rpm==30);
  assert(g_tuning_remaining_ms==4900);
  ++g_tuning_request_seq; service();
  assert(g_tuning_result==MOTOR_OK && g_tuning_ack_seq==g_tuning_request_seq);
  assert(feedback().motor[0].target_rpm==12 && g_tuning_applied_rpm==12);
  assert(g_tuning_remaining_ms==4900);
  float old_ramp=feedback().motor[0].ramp_rpm;
  tuning_tick(counts,moving);
  assert(fabsf(feedback().motor[0].ramp_rpm-(old_ramp-.78f))<.0001f);
  g_tuning_rpm=-12; ++g_tuning_request_seq; service();
  assert(g_tuning_applied_rpm==-12 && feedback().motor[0].target_rpm==-12);
  for(unsigned i=1;i<4;++i) assert(feedback().motor[i].target_rpm==0);
  Motor_StopAll(); service();
  assert(g_tuning_applied_rpm==0 && g_tuning_applied_channel==UINT32_MAX && !g_tuning_remaining_ms);
  puts("RTOS PASS 24 live single-wheel RPM commit, staged-value isolation, ramp and applied readbacks");

  for(unsigned channel=0;channel<=MOTOR_TUNING_ALL;++channel) {
    g_tuning_channel=channel; g_tuning_rpm=30; ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_OK && g_tuning_applied_channel==channel);
    g_tuning_rpm=-15; ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_OK && g_tuning_applied_rpm==-15);
    MotorSnapshot s=feedback();
    for(unsigned i=0;i<4;++i)
      assert(s.motor[i].target_rpm==((channel==MOTOR_TUNING_ALL || channel==i)?-15:0));
    g_tuning_rpm=(channel&1U)?-0.0f:0.0f; ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_OK && g_tuning_state==MOTOR_TUNING_CANCELLED);
    assert(g_tuning_ack_seq==g_tuning_request_seq && !g_tuning_remaining_ms);
    assert(g_tuning_applied_rpm==0 && g_tuning_applied_channel==UINT32_MAX);
    targets_are(0); forced();
    for(unsigned k=1;k<=600;++k) { tuning_tick(counts,zero); if(k%10U==0) service(); }
    assert(feedback().mode==MOTOR_IDLE && !feedback().faults);
  }
  puts("RTOS PASS 25 all selectors accept live signed RPM; +/-zero stops every output without restart");

  const float invalid[]={NAN,INFINITY,-INFINITY};
  for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
    begin_all(30);
    g_tuning_rpm=invalid[i]; ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
    assert(g_tuning_ack_seq==g_tuning_request_seq && !g_tuning_remaining_ms);
    assert(!g_tuning_applied_rpm && g_tuning_applied_channel==UINT32_MAX);
    targets_are(0); forced();
    g_tuning_rpm=30;
    for(unsigned k=1;k<=100;++k) { tuning_tick(counts,zero); if(k%10U==0) service(); }
    assert(g_tuning_result==MOTOR_INVALID && feedback().mode==MOTOR_IDLE);
  }
  puts("RTOS PASS 26 invalid live RPM stops all axes, preserves rejection and needs a fresh sequence");

  begin_all(30);
  uint32_t start=feedback().time_ms;
  for(unsigned k=1;k<=5000;++k) {
    tuning_tick(counts,moving);
    if(k%10U==0) {
      g_tuning_rpm=(k%20U)?12:30; ++g_tuning_request_seq; service();
      if(k<5000U) {
        assert(g_tuning_result==MOTOR_OK && g_tuning_state==MOTOR_TUNING_RUNNING);
        targets_are(g_tuning_rpm);
        assert(g_tuning_applied_rpm==g_tuning_rpm && g_tuning_remaining_ms==5000U-k);
      }
    }
    assert(!feedback().faults);
  }
  assert(feedback().time_ms-start==5000U && g_tuning_state==MOTOR_TUNING_DONE);
  assert(g_tuning_ack_seq==g_tuning_request_seq && !g_tuning_remaining_ms && !g_tuning_applied_rpm);
  targets_are(0); forced();
  for(unsigned k=1;k<=600;++k) { tuning_tick(counts,zero); if(k%10U==0) service(); }
  assert(feedback().mode==MOTOR_IDLE);
  puts("RTOS PASS 27 continuous valid updates keep the original five-second deadline and consume the boundary request");

  begin_all(30);
  g_tuning_channel=3; g_tuning_rpm=-30; ++g_tuning_request_seq; service();
  assert(g_tuning_result==MOTOR_BUSY && g_tuning_applied_channel==MOTOR_TUNING_ALL);
  for(unsigned k=1;k<=200;++k) { tuning_tick(counts,moving); if(k%10U==0) service(); }
  assert(g_tuning_result==MOTOR_BUSY && g_tuning_state==MOTOR_TUNING_RUNNING);
  targets_are(30); assert(g_tuning_applied_rpm==30);
  g_tuning_channel=MOTOR_TUNING_ALL; g_tuning_mode=MOTOR_TUNING_BODY;
  ++g_tuning_request_seq; service();
  assert(g_tuning_result==MOTOR_BUSY && g_tuning_applied_mode==MOTOR_TUNING_RPM);
  g_tuning_mode=MOTOR_TUNING_RPM; service();
  targets_are(30); assert(g_tuning_result==MOTOR_BUSY);
  Motor_StopAll(); service();
  puts("RTOS PASS 28 channel/mode changes stay BUSY, are consumed, and successful keepalive preserves the result");

  begin_all(29);
  for(unsigned k=1;k<=5000 && !feedback().faults;++k) {
    tuning_tick(counts,zero); if(k%10U==0) service();
  }
  service();
  assert(feedback().faults==MOTOR_FAULT_NO_FEEDBACK && feedback().fault_channels==15U);
  assert(g_tuning_state==MOTOR_TUNING_FAULT && !g_tuning_applied_rpm && !g_tuning_remaining_ms);
  targets_are(0); forced();
  Motor_ClearFaults(); service();
  assert(feedback().mode==MOTOR_IDLE && !feedback().faults);
  puts("RTOS PASS 29 low-RPM missing feedback through the service/control tasks stops all hardware outputs");
}
static void begin_body(ChassisVelocity v)
{
  g_tuning_mode=MOTOR_TUNING_BODY;
  g_tuning_vx_mps=v.vx_mps; g_tuning_vy_mps=v.vy_mps; g_tuning_yaw_rad_s=v.yaw_rad_s;
  ++g_tuning_request_seq; service();
  assert(g_tuning_state==MOTOR_TUNING_RUNNING && g_tuning_result==MOTOR_OK);
  float expected[4]; assert(Chassis_MapWheels(&v,expected)==CHASSIS_OK);
  MotorSnapshot s=feedback();
  for(unsigned i=0;i<4;++i) assert(fabsf(s.motor[i].target_rpm-expected[i]/MOTOR_MPS_PER_RPM)<.0001f);
}
static void body_tests(uint16_t counts[4])
{
  const int zero[4]={0};
  const ChassisVelocity directions[6]={{.1f,0,0},{-.1f,0,0},{0,.1f,0},{0,-.1f,0},{0,0,.3f},{0,0,-.3f}};
  for(unsigned r=0;r<6;++r) {
    begin_body(directions[r]);
    MotorSnapshot s=feedback(); int delta[4];
    for(unsigned i=0;i<4;++i) delta[i]=(int)lroundf(s.motor[i].target_rpm*22569.0f/60000.0f);
    uint32_t start=s.time_ms;
    for(unsigned k=1;k<=5000;++k) {
      tuning_tick(counts,delta);
      if(k%10U==0) service();
      assert(!feedback().faults && g_chassis_pose.valid);
      if(k==4999) assert(g_tuning_state==MOTOR_TUNING_RUNNING);
    }
    assert(feedback().time_ms-start==5000 && g_tuning_state==MOTOR_TUNING_DONE);
    targets_are(0); forced();
    for(unsigned k=0;k<20;++k) { tuning_tick(counts,zero); service(); }
  }
  puts("RTOS PASS 13 body +/-forward, +/-sideways, +/-yaw through real driver, renewal and exact five-second stop");

  const ChassisVelocity invalid[]={{0,0,0},{NAN,0,0},{0,INFINITY,0},{0,0,-INFINITY}};
  for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
    g_tuning_vx_mps=invalid[i].vx_mps; g_tuning_vy_mps=invalid[i].vy_mps; g_tuning_yaw_rad_s=invalid[i].yaw_rad_s;
    ++g_tuning_request_seq; service();
    assert(g_tuning_result==MOTOR_INVALID && g_tuning_state==MOTOR_TUNING_REJECTED);
    targets_are(0); forced();
  }
  g_tuning_mode=2; ++g_tuning_request_seq; service(); assert(g_tuning_result==MOTOR_INVALID);
  g_tuning_mode=MOTOR_TUNING_BODY;
  puts("RTOS PASS 14 zero/NaN/Inf/unknown body mode reject atomically");

  begin_body((ChassisVelocity){.1f,0,0});
  const int moving[4]={11,11,11,11};
  for(unsigned k=1;k<=5000;++k) {
    tuning_tick(counts,moving);
    if(k%10U==0) {
      g_tuning_vx_mps=-.1f; g_tuning_yaw_rad_s=.3f; ++g_tuning_request_seq;
      service();
      if(k<5000) {
        assert(g_tuning_result==MOTOR_BUSY && g_tuning_state==MOTOR_TUNING_RUNNING);
        assert(feedback().motor[0].target_rpm>0 && feedback().motor[3].target_rpm>0);
      }
    }
    assert(!feedback().faults);
  }
  assert(g_tuning_state==MOTOR_TUNING_DONE); targets_are(0); forced();
  begin_body((ChassisVelocity){.1f,0,0});
  uint32_t pose_epoch = g_chassis_pose_epoch;
  g_chassis_pose_reset_request=1; service();
  assert(g_chassis_pose_reset_result==CHASSIS_BUSY && !g_chassis_pose_reset_request);
  assert(g_chassis_pose_epoch==pose_epoch);
  ++g_tuning_request_seq; g_motor_stop_request=1; service();
  assert(g_tuning_state==MOTOR_TUNING_CANCELLED && g_tuning_ack_seq==g_tuning_request_seq); forced();
  begin_body((ChassisVelocity){.1f,0,0});
  for(unsigned k=0;k<500;++k) tuning_tick(counts,moving);
  assert(feedback().faults==MOTOR_FAULT_TIMEOUT && feedback().fault_channels==15);
  service(); assert(g_tuning_state==MOTOR_TUNING_FAULT); forced();
  Motor_ClearFaults(); service();
  begin_body((ChassisVelocity){.15f,0,0});
  const int missing_c[4]={17,17,0,17};
  for(unsigned k=1;k<=2000 && !feedback().faults;++k) {
    tuning_tick(counts,missing_c); if(k%10U==0) service();
  }
  service();
  assert(feedback().faults==MOTOR_FAULT_NO_FEEDBACK && feedback().fault_channels==4);
  assert(g_tuning_state==MOTOR_TUNING_FAULT); forced();
  Motor_ClearFaults(); service();
  puts("RTOS PASS 15 body busy requests do not extend/restart; stop, 500ms timeout and missing C feedback stop all");

  for(unsigned k=0;k<1000;++k) { tuning_tick(counts,zero); if(k%10U==0) service(); }
  MotorSnapshot before=feedback();
  g_chassis_pose_reset_request=1; service();
  assert(g_chassis_pose_reset_result==CHASSIS_OK && g_chassis_pose.valid);
  assert(g_chassis_pose_epoch==pose_epoch+1);
  assert(g_chassis_pose.x_m==0 && g_chassis_pose.y_m==0 && g_chassis_pose.yaw_rad==0);
  for(unsigned i=0;i<4;++i) assert(feedback().motor[i].total_count==before.motor[i].total_count);
  const int coast[4]={3,3,3,3}; tuning_tick(counts,coast); service();
  /* Commands are serviced at 2ms; odometry still integrates at 10ms. */
  for(unsigned k=1;k<APP_RTOS_BACKGROUND_PERIOD_MS;++k) {tuning_tick(counts,zero);service();}
  assert(g_chassis_pose.x_m>0 && feedback().mode==MOTOR_IDLE);
  assert(g_chassis_pose_epoch==pose_epoch+1);
  assert(fabs(g_chassis_pose.x_m-3.0*(double)MOTOR_WHEEL_PERIMETER_M/22569.0)<1e-12);
  assert(g_chassis_pose.time_ms==feedback().time_ms && mock_primask==0);
  targets_are(0); forced();
  g_tuning_mode=MOTOR_TUNING_RPM;
  puts("RTOS PASS 16 service pose publication, reset only stopped, preserves encoder counts, idle coasting still integrates");
}
static void wire_command(const char *payload)
{
  assert(!rx_length);
  rx_length=(uint16_t)sprintf((char *)rx_pending,"$%s*%04X\r\n",payload,
                     Chassis_CRC16((const uint8_t *)payload,strlen(payload)));
  service(); assert(!rx_length);
}
static void serial_motion_tests(uint16_t counts[4])
{
  const int zero[4]={0}, moving[4]={11,11,11,11};
  Motor_ClearFaults(); service();
  const char *payloads[]={"V,100,0,0","V,-100,0,0","V,0,100,0","V,0,-100,0","V,0,0,300","V,0,0,-300"};
  const ChassisVelocity v[]={{.1f,0,0},{-.1f,0,0},{0,.1f,0},{0,-.1f,0},{0,0,.3f},{0,0,-.3f}};
  for(unsigned run=0;run<6;++run) {
    wire_command(payloads[run]);
    assert(g_chassis_serial_active && g_chassis_last_result==CHASSIS_OK);
    float expected[4]; assert(Chassis_MapWheels(&v[run],expected)==CHASSIS_OK);
    MotorSnapshot s=feedback();
    for(unsigned i=0;i<4;++i)
      assert(fabsf(s.motor[i].target_mps-expected[i])<1e-7f);
    tuning_tick(counts,zero);
    s=feedback();
    for(unsigned i=0;i<4;++i)
      assert(fabsf(s.motor[i].ramp_rpm-(expected[i]>0?.78f:-.78f))<.0001f);
    wire_command("STOP"); assert(!g_chassis_serial_active);
    targets_are(0); forced();
  }
  puts("RTOS PASS 17 real UART-read/service/parser/X-mapping/driver path for all six directions and immediate STOP");

  wire_command("V,100,0,0");
  for(unsigned k=1;k<=6000;++k) {
    tuning_tick(counts,moving);
    if(k%50==0) wire_command("V,100,0,0");
    else if(k%10==0) service();
    assert(!feedback().faults && g_chassis_serial_active);
  }
  assert(feedback().mode==MOTOR_SPEED);
  ++g_tuning_request_seq; service();
  assert(g_tuning_result==MOTOR_BUSY && g_tuning_ack_seq==g_tuning_request_seq);
  g_test_request=1; service(); assert(!g_test_request && g_motor_last_result==MOTOR_BUSY);
  float old=feedback().motor[0].target_rpm;
  for(unsigned i=0;i<4;++i) g_motor_target_rpm[i]=-30;
  ++g_motor_submit_seq; service();
  assert(g_motor_last_result==MOTOR_BUSY && feedback().motor[0].target_rpm==old);
  for(unsigned k=1;k<=500;++k) {
    tuning_tick(counts,moving);
    if(k%10==0) {
      ++g_motor_keepalive_seq;
      wire_command("V,nan,0,0"); /* Valid CRC, invalid number cannot renew. */
      assert(g_motor_keepalive_ack==g_motor_keepalive_seq);
    }
    if(k<500) assert(!feedback().faults);
  }
  assert(feedback().faults==MOTOR_FAULT_TIMEOUT && !g_chassis_serial_active);
  targets_are(0); forced();
  wire_command("V,100,0,0"); assert(g_chassis_last_result==CHASSIS_MOTOR_REJECTED);
  wire_command("STOP"); assert(feedback().faults==MOTOR_FAULT_TIMEOUT);
  Motor_ClearFaults(); service(); targets_are(0); forced();
  puts("RTOS PASS 18 6s live serial control; debug/test/target exclusion; invalid frames and debug keepalive cannot defeat exact 500ms watchdog");

  begin_all(30);
  wire_command("V,100,0,0"); assert(g_chassis_last_result==CHASSIS_BUSY);
  targets_are(30);
  ++g_tuning_request_seq; wire_command("STOP");
  assert(g_tuning_state==MOTOR_TUNING_CANCELLED && g_tuning_ack_seq==g_tuning_request_seq);
  targets_are(0); forced();
  /* Manual diagnostic owns its idle pause too; a serial STOP cancels it. */
  g_test_state=2; wire_command("V,100,0,0"); assert(g_chassis_last_result==CHASSIS_BUSY);
  wire_command("V,0,0,0"); assert(g_test_state==5); forced();
  wire_command("V,100,0,0");
  ++g_tuning_request_seq; g_motor_stop_request=1; service();
  assert(!g_chassis_serial_active && g_tuning_ack_seq==g_tuning_request_seq);
  targets_are(0); forced();
  puts("RTOS PASS 19 serial cannot seize debug/manual clients; STOP/zero cancel pending work; external stop releases serial ownership");

  const char packet[]="$V,100,0,0*0000\r\n";
  /* Correct CRC, then simulate a transport gap between the two chunks. */
  char correct[64]; size_t n=(size_t)sprintf(correct,"$V,100,0,0*%04X\r\n",
    Chassis_CRC16((const uint8_t *)"V,100,0,0",9));
  memcpy(rx_pending,correct,6); rx_length=6; service();
  ++rx_epoch; memcpy(rx_pending,correct+6,n-6); rx_length=(uint16_t)(n-6); service();
  assert(!g_chassis_serial_active && feedback().mode==MOTOR_IDLE);
  memcpy(rx_pending,packet,sizeof packet-1); rx_length=sizeof packet-1; service();
  assert(g_chassis_last_result==CHASSIS_INVALID && !g_chassis_serial_active);
  wire_command("V,100,0,0"); assert(g_chassis_serial_active);
  wire_command("STOP");
  puts("RTOS PASS 20 transport discontinuity cannot join frame halves; CRC failures cannot start, next complete valid frame recovers");

  char batch[256]; size_t batch_length=0;
  batch_length+=(size_t)sprintf(batch,"$STOP*AF2E\r\n");
  for(unsigned i=0;i<9;++i) {
    memcpy(batch+batch_length,correct,n); batch_length+=n;
  }
  assert(batch_length>128 && batch_length<=sizeof rx_pending);
  memcpy(rx_pending,batch,batch_length); rx_length=(uint16_t)batch_length; service();
  assert(!rx_length && !g_chassis_serial_active && feedback().mode==MOTOR_IDLE);
  service(); targets_are(0); forced();
  /* An explicit external stop also removes full commands queued before it. */
  memcpy(rx_pending,correct,n); rx_length=(uint16_t)n; Motor_StopAll(); service();
  assert(!rx_length && !g_chassis_serial_active && feedback().mode==MOTOR_IDLE);
  puts("RTOS PASS 21 STOP priority discards trailing copied/queued frames; external stop discards stale full commands");

  wire_command("V,150,0,0"); const int missing_c[4]={17,17,0,17};
  for(unsigned k=1;k<=2000 && !feedback().faults;++k) {
    tuning_tick(counts,missing_c);
    if(k%50==0) wire_command("V,150,0,0");
    else if(k%10==0) service();
  }
  service();
  assert(feedback().faults==MOTOR_FAULT_NO_FEEDBACK && feedback().fault_channels==4);
  assert(!g_chassis_serial_active); targets_are(0); forced();
  Motor_ClearFaults(); service(); assert(feedback().mode==MOTOR_IDLE);
  puts("RTOS PASS 22 live serial renewals preserve missing-wheel-feedback all-output stop and explicit fault-clear semantics");
}
static void serial_rpm_tests(uint16_t counts[4])
{
  const int zero[4]={0};
  Motor_ClearFaults(); service();
  for(unsigned channel=0;channel<=4;++channel) {
    char payload[32]; sprintf(payload,"R,%u,30",channel); wire_command(payload);
    assert(g_chassis_serial_active && g_chassis_last_result==CHASSIS_OK);
    for(unsigned i=0;i<4;++i)
      assert(feedback().motor[i].target_rpm==((channel==4 || channel==i)?30:0));
    uint32_t updates=g_chassis_target_updates, renewals=g_chassis_renewals;
    int delta[4]={0};
    for(unsigned i=0;i<4;++i) if(channel==4 || channel==i) delta[i]=11;
    for(unsigned k=1;k<=600;++k) {
      tuning_tick(counts,delta);
      if(k%50==0) wire_command(payload); else if(k%10==0) service();
    }
    assert(!feedback().faults && g_chassis_target_updates==updates && g_chassis_renewals==renewals+12);
    sprintf(payload,"R,%u,-12",channel); wire_command(payload);
    for(unsigned i=0;i<4;++i)
      assert(feedback().motor[i].target_rpm==((channel==4 || channel==i)?-12:0));
    wire_command("R,0,0"); targets_are(0); forced();
  }
  puts("RTOS PASS 30 serial single/all RPM selection, live signed updates, duplicate-only renewal and zero stop");

  wire_command("R,4,30");
  wire_command("CLEAR"); assert(g_chassis_last_result==CHASSIS_BUSY); targets_are(30);
  const int moving[4]={11,11,11,11};
  for(unsigned k=1;k<=500;++k) {
    tuning_tick(counts,moving);
    if(k%50==0) wire_command("R,4,nan"); else if(k%10==0) service();
    if(k<500) assert(!feedback().faults);
  }
  assert(feedback().faults==MOTOR_FAULT_TIMEOUT); targets_are(0); forced();
  wire_command("R,4,30"); assert(g_chassis_last_result==CHASSIS_MOTOR_REJECTED);
  wire_command("CLEAR"); assert(g_chassis_last_result==CHASSIS_BUSY);
  for(unsigned k=1;k<=500;++k) { tuning_tick(counts,zero); if(k%10==0) service(); }
  wire_command("CLEAR"); assert(g_chassis_last_result==CHASSIS_OK && !feedback().faults);
  assert(!g_chassis_serial_active && feedback().mode==MOTOR_IDLE); targets_are(0); forced();
  puts("RTOS PASS 31 serial RPM watchdog cannot be renewed by invalid frames; CLEAR requires coasted idle and leaves zero targets");

  char batch[96]; size_t n=(size_t)sprintf(batch,"$CLEAR*%04X\r\n",Chassis_CRC16((const uint8_t *)"CLEAR",5));
  n+=(size_t)sprintf(batch+n,"$R,4,30*%04X\r\n",Chassis_CRC16((const uint8_t *)"R,4,30",6));
  memcpy(rx_pending,batch,n); rx_length=(uint16_t)n; service();
  assert(!rx_length && !g_chassis_serial_active && feedback().mode==MOTOR_IDLE); forced();
  wire_command("R,0,30"); assert(g_chassis_serial_active);
  ++g_tuning_request_seq; service(); assert(g_tuning_result==MOTOR_BUSY);
  wire_command("STOP"); targets_are(0); forced();
  puts("RTOS PASS 32 CLEAR discards trailing moves; fresh serial RPM starts, excludes debugger clients and STOP cancels it");
}
int main(void)
{
  uint16_t counts[4]={0};
  htim5.Instance->ARR=9999;
  Motor_Init(); assert(base_starts==0); forced();
  assert(g_tuning_channel==0 && g_tuning_rpm==30);
  MotorTuningExample_Process();
  assert(feedback().mode==MOTOR_IDLE && g_tuning_state==MOTOR_TUNING_IDLE);
  AppRTOS_TimerISR(counts); assert(!notifications);
  if(!SCHEDULER_SAVE()) AppRTOS_Start();
  assert(creations==3 && base_starts==1 && g_rtos_stats.core_clock_hz==400000000);
  puts("RTOS PASS 01 static task priorities/stacks, no TIM6 before control task starts");
  assert(Motor_SetOpenLoop(0,250)==MOTOR_OK);
  mock_dwt.CYCCNT=400000; counts[0]=UINT16_MAX; /* A forward: raw delta -1 across counter wrap. */
  AppRTOS_TimerISR(counts);
  assert(g_rtos_stats.sample_seq==1 && g_rtos_stats.completed_seq==0);
  assert(feedback().motor[0].delta==0); /* ISR captured, did not compute PI. */
  AppRTOS_TestStep();
  assert(g_rtos_stats.completed_seq==1 && feedback().motor[0].delta==1);
  assert(feedback().motor[0].pwm_permille==250 && !feedback().faults);
  assert(notifications==1 && mock_yields==1);
  puts("RTOS PASS 02 ISR capture/notification and task-only four-axis output commit");
  mock_dwt.CYCCNT=800000; AppRTOS_TimerISR(counts); /* deliberately do not run task */
  mock_dwt.CYCCNT=1200000; AppRTOS_TimerISR(counts);
  forced(); assert(g_rtos_stats.overruns==1 && feedback().faults==MOTOR_FAULT_TIMING);
  assert(Motor_SetTargetRPM(0,60)==MOTOR_FAULT);
  AppRTOS_TestStep(); forced();
  puts("RTOS PASS 03 missing completion stops PWM from ISR and latches timing fault");
  Motor_ClearFaults(); assert(!feedback().faults && feedback().mode==MOTOR_IDLE);
  mock_dwt.CYCCNT=1600000; AppRTOS_TimerISR(counts); AppRTOS_TestStep(); forced();
  assert(!feedback().faults);
  puts("RTOS PASS 04 clearing fault discards targets and cannot restart");
  Motor_SetOpenLoop(1,250);
  mock_dwt.CYCCNT=2400001; AppRTOS_TimerISR(counts); forced();
  assert(feedback().faults==MOTOR_FAULT_TIMING && g_rtos_stats.overruns==2);
  AppRTOS_TestStep(); Motor_ClearFaults();
  puts("RTOS PASS 05 delayed timer ISR (>1.5ms) independently latches timing fault");
  mock_dwt.CYCCNT=UINT32_MAX-100000; AppRTOS_TimerISR(counts); AppRTOS_TestStep();
  Motor_ClearFaults();
  uint32_t overruns=g_rtos_stats.overruns;
  mock_dwt.CYCCNT=299999; AppRTOS_TimerISR(counts); AppRTOS_TestStep();
  assert(g_rtos_stats.overruns==overruns && !feedback().faults && mock_primask==0);
  assert(g_rtos_stats.control_max_cycles>0);
  puts("RTOS PASS 06 DWT wrap, consistent completion and interrupt mask restored");
  all_tuning_tests(counts);
  body_tests(counts);
  serial_motion_tests(counts);
  serial_rpm_tests(counts);
  rpm_update_tests(counts);
  uint32_t sampled_at=g_rtos_stats.stack_sample_ms, samples=g_rtos_stats.stack_samples;
  unsigned scans=watermark_calls;
  assert(samples && scans==samples*3 && g_rtos_stats.control_stack_words==1 &&
         g_rtos_stats.communication_stack_words==2 && g_rtos_stats.service_stack_words==3);
  mock_time_ms=sampled_at+999; AppRTOS_TestServiceStep();
  assert(watermark_calls==scans && g_rtos_stats.stack_samples==samples);
  mock_time_ms=sampled_at+1000; AppRTOS_TestServiceStep();
  assert(watermark_calls==scans+3 && g_rtos_stats.stack_samples==samples+1);
  mock_time_ms=UINT32_MAX-10; AppRTOS_TestServiceStep();
  scans=watermark_calls;
  mock_time_ms+=999; AppRTOS_TestServiceStep(); assert(watermark_calls==scans);
  ++mock_time_ms; AppRTOS_TestServiceStep(); assert(watermark_calls==scans+3);
  assert(g_rtos_stats.stack_sample_ms==mock_time_ms);
  puts("RTOS PASS 23 stack diagnostics: initial sample, once-per-second boundary and timestamp wrap; control/RX/service still run every pass");
#if !IMU_ENABLE
  g_imu_sample.valid_mask=MS901M_ANGLE|MS901M_GYRO;
  g_imu_sample.angle_rad[2]=1.8;g_imu_sample.gyro_rad_s[2]=2;
  for(unsigned i=0;i<10;++i) tuning_tick(counts,(const int[4]){0,0,0,0});
  g_imu_sample.angle_ms=g_imu_sample.gyro_ms=feedback().time_ms;
  ++g_imu_sample.angle_seq;service();
  assert(g_chassis_pose.valid && g_odometry_feedback.flags==ODOM_IMU_DISABLED);
  assert(g_chassis_pose.yaw_rad==g_odometry_feedback.wheel_yaw_rad);
  assert(g_odometry_feedback.imu_age_ms==UINT32_MAX);
  puts("RTOS PASS 33 published pose/mileage remain wheel-only even if fresh IMU data is present");
#else
  g_imu_sample=(MS901MSample){0};
  for(unsigned i=0;i<10;++i) tuning_tick(counts,(const int[4]){0,0,0,0});
  double previous_yaw=g_chassis_pose.yaw_rad;
  g_imu_sample.valid_mask=MS901M_ANGLE|MS901M_GYRO;
  g_imu_sample.angle_rad[2]=1.8;
  g_imu_sample.angle_ms=g_imu_sample.gyro_ms=feedback().time_ms;
  ++g_imu_sample.angle_seq;g_chassis_pose_reset_request=0;
  /* Force a background pass without changing the motor snapshot time. */
  mock_time_ms+=10;service();
  assert(g_chassis_pose.valid && (g_odometry_feedback.flags&ODOM_IMU_USED));
  assert(fabs(g_chassis_pose.yaw_rad-previous_yaw)<1e-12);
  puts("RTOS PASS 33 fresh MS901M data reaches published pose without an initial heading jump");
#endif
  mock_time_ms+=100; AppRTOS_TestServiceStep();
  unsigned adc_before=adc_calls, servo_before=servo_calls, cmd_before=command_calls;
  uint32_t bg_before=g_rtos_stats.background_runs;
  for(unsigned i=0;i<4;++i) { mock_time_ms+=2; AppRTOS_TestServiceStep(); }
  assert(adc_calls==adc_before && g_rtos_stats.background_runs==bg_before);
  assert(servo_calls==servo_before+4 && command_calls==cmd_before+4);
  mock_time_ms+=2; AppRTOS_TestServiceStep();
  assert(adc_calls==adc_before+1 && g_rtos_stats.background_runs==bg_before+1);
  expected_delay=APP_RTOS_SERVICE_PERIOD_MS;
  if(!SCHEDULER_SAVE()) functions[2](NULL);
  expected_delay=APP_RTOS_COMM_PERIOD_MS;
  if(!SCHEDULER_SAVE()) functions[1](NULL);
  expected_delay=0;
  assert(APP_RTOS_SERVICE_PERIOD_MS==2U && APP_RTOS_BACKGROUND_PERIOD_MS==10U);
  puts("RTOS PASS 34 commands/servo every 2ms, background/ADC every 10ms, actual task delays verified");
  Motor_ClearFaults();service();g_tuning_mode=MOTOR_TUNING_RPM;
  begin_all(5000);g_tuning_rpm=-6000;++g_tuning_request_seq;service();targets_are(-6000);
  Motor_StopAll();service();
  begin_body((ChassisVelocity){2,-3,4});
  const float turn=4.0f*CHASSIS_YAW_LEVER_M;
  const float expected_fast[4]={5.0f-turn,-1.0f-turn,5.0f+turn,-1.0f+turn};
  for(unsigned i=0;i<4;++i)assert(fabsf(feedback().motor[i].target_mps-expected_fast[i])<.00001f);
  Motor_StopAll();service();targets_are(0);forced();
  puts("RTOS PASS 35 manual RPM and combined body requests above former limits reach the real motor driver");
  puts("ALL RTOS TEST GROUPS PASSED");
  return 0;
}
