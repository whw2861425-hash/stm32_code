#include "chassis_serial.h"
#include "motor_driver.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
volatile uint32_t g_motor_stop_generation,g_test_state,g_tuning_state;
static unsigned submits,stops;
static int parser_mode;
MotorResult Motor_GetStatus(MotorStatus *s)
{ *s=(MotorStatus){0,0,0,MOTOR_IDLE}; return MOTOR_OK; }
MotorResult Motor_SetTargetsMPS(const float *w)
{ (void)w; ++submits; return MOTOR_OK; }
void Motor_StopAll(void) { ++stops; ++g_motor_stop_generation; }
MotorResult Motor_KeepAlive(void) { return MOTOR_OK; }
MotorResult Motor_SetTargetsRPM(const float *w) { (void)w; ++submits; return MOTOR_OK; }
MotorResult Motor_GetFeedback(MotorSnapshot *s) { *s=(MotorSnapshot){0}; return MOTOR_OK; }
void Motor_ClearFaults(void) { Motor_StopAll(); }
ChassisResult Chassis_MapWheels(const ChassisVelocity *v,float *w)
{ for(unsigned i=0;i<4;++i) w[i]=v->vx_mps; return CHASSIS_OK; }
ChassisResult Chassis_ParseBytes(const uint8_t *p,size_t n,ChassisVelocity *v)
{
  (void)p; (void)n;
  if(parser_mode==0) v->vx_mps=.1f; /* Broken extension forgot the other fields. */
  if(parser_mode==1) *v=(ChassisVelocity){.1f,0,NAN};
  if(parser_mode==2) *v=(ChassisVelocity){.1f,0,0};
  if(parser_mode==3) *v=(ChassisVelocity){0,0,0};
  return CHASSIS_OK;
}
int main(void)
{
  Chassis_SerialInit();
  for(parser_mode=0;parser_mode<2;++parser_mode) {
    Chassis_ReceiveBytes((const uint8_t *)"$fake\n",6);
    assert(g_chassis_last_result==CHASSIS_INVALID && !submits && !stops && !g_chassis_serial_active);
  }
  parser_mode=2; Chassis_ReceiveBytes((const uint8_t *)"$fake\n",6);
  assert(submits==1 && g_chassis_accepted==1);
  parser_mode=3; Chassis_ReceiveBytes((const uint8_t *)"$fake\n",6);
  assert(stops==1 && !g_chassis_serial_active);
  puts("COMMANDHOOK PASS 01 incomplete/nonfinite weak parser cannot submit or accidentally STOP; complete velocity and STOP remain supported");
  return 0;
}
