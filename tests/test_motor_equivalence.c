#include "motor_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
void MotorReference_Init(MotorControl *,const uint16_t *);
void MotorReference_Stop(MotorControl *);
void MotorReference_ClearFaults(MotorControl *);
MotorResult MotorReference_SetTargets(MotorControl *,const float *);
MotorResult MotorReference_SetTarget(MotorControl *,uint8_t,float);
MotorResult MotorReference_SetOpen(MotorControl *,uint8_t,int16_t);
MotorResult MotorReference_KeepAlive(MotorControl *);
MotorResult MotorReference_Configure(MotorControl *,uint8_t,const MotorConfig *);
void MotorReference_Tick(MotorControl *,const uint16_t *);
static MotorControl actual,reference;
static uint16_t counts[4];
static uint32_t random_state=0x6612U;
static unsigned comparisons;
static uint32_t random32(void)
{
  random_state^=random_state<<13; random_state^=random_state>>17;
  random_state^=random_state<<5; return random_state;
}
static void same(void)
{
  assert(memcmp(&actual.feedback,&reference.feedback,sizeof actual.feedback)==0);
  assert(memcmp(actual.pi,reference.pi,sizeof actual.pi)==0);
  assert(memcmp(actual.config,reference.config,sizeof actual.config)==0);
  assert(memcmp(actual.open_command,reference.open_command,sizeof actual.open_command)==0);
  assert(memcmp(actual.updated_ms,reference.updated_ms,sizeof actual.updated_ms)==0);
  assert(memcmp(actual.started_ms,reference.started_ms,sizeof actual.started_ms)==0);
  assert(memcmp(actual.blank_ms,reference.blank_ms,sizeof actual.blank_ms)==0);
  assert(memcmp(actual.no_feedback_ms,reference.no_feedback_ms,sizeof actual.no_feedback_ms)==0);
  assert(memcmp(actual.previous,reference.previous,sizeof actual.previous)==0);
  assert(memcmp(actual.speed_history,reference.speed_history,sizeof actual.speed_history)==0);
  assert(memcmp(actual.speed_sum,reference.speed_sum,sizeof actual.speed_sum)==0);
  assert(memcmp(actual.speed_at,reference.speed_at,sizeof actual.speed_at)==0);
  assert(memcmp(actual.speed_used,reference.speed_used,sizeof actual.speed_used)==0);
  ++comparisons;
}
static void init(void)
{
  for(unsigned i=0;i<4;++i) counts[i]=(uint16_t)random32();
  MotorControl_Init(&actual,counts); MotorReference_Init(&reference,counts);
  /* The archived fixture retains the old connector calibration. Match the
     explicitly migrated configuration before comparing unchanged PI/tick math.
     New boot polarities are checked independently in test_motor.c. */
  for(uint8_t i=0;i<4;++i) {
    MotorConfig config=actual.config[i];
    assert(MotorReference_Configure(&reference,i,&config)==MOTOR_OK);
  }
  same();
  assert(actual.period_s==MOTOR_PERIOD_S && actual.mps_per_rpm==MOTOR_MPS_PER_RPM);
  assert(actual.ki_period_scale==MOTOR_PERIOD_S/MOTOR_REFERENCE_PERIOD_S);
  assert(actual.reference_counts_per_permille==MOTOR_REFERENCE_PWM_PERIOD/1000.0f);
  assert(actual.permille_per_reference_count==1000.0f/MOTOR_REFERENCE_PWM_PERIOD);
  for(unsigned n=1;n<=MOTOR_SPEED_WINDOW;++n) {
    float expected=60.0f/(MOTOR_COUNTS_PER_REV*MOTOR_PERIOD_S*(float)n);
    assert(actual.speed_scale[n-1]==expected && isfinite(expected));
  }
}
static void tick(int moving)
{
  if(moving) for(unsigned i=0;i<4;++i)
    counts[i]=(uint16_t)(counts[i]+(int)(random32()%601)-300);
  MotorControl_Tick(&actual,counts); MotorReference_Tick(&reference,counts); same();
}
int main(void)
{
  /* Compare only the legacy accepted speed domain; new unbounded targets are
     checked separately in test_motor.c. Keep the archived implementation intact. */
  init();
  for(unsigned k=0;k<100000;++k) {
    uint32_t choice=random32()%12; uint8_t channel=(uint8_t)(random32()%5);
    float rpm=(float)((int)(random32()%781)-390);
    switch(choice) {
      case 0: {
        float speeds[4];
        for(unsigned i=0;i<4;++i) speeds[i]=(float)((int)(random32()%781)-390);
        assert(MotorControl_SetTargets(&actual,speeds)==MotorReference_SetTargets(&reference,speeds)); break;
      }
      case 1:
        assert(MotorControl_SetTarget(&actual,channel,rpm)==MotorReference_SetTarget(&reference,channel,rpm)); break;
      case 2: {
        int16_t duty=(int16_t)((int)(random32()%2101)-1050);
        assert(MotorControl_SetOpen(&actual,channel,duty)==MotorReference_SetOpen(&reference,channel,duty)); break;
      }
      case 3:
        MotorControl_Stop(&actual); MotorReference_Stop(&reference); break;
      case 4:
        MotorControl_ClearFaults(&actual); MotorReference_ClearFaults(&reference); break;
      case 5:
        assert(MotorControl_KeepAlive(&actual)==MotorReference_KeepAlive(&reference)); break;
      case 6: {
        MotorConfig config=actual.config[channel%4];
        config.encoder_sign=(random32()&1)?1:-1;
        config.kp=(float)(random32()%1001); config.ki=(float)(random32()%10001);
        config.slew_rpm_s=(float)(1+random32()%4000);
        config.output_limit=(int16_t)(1+random32()%1001);
        assert(MotorControl_Configure(&actual,channel,&config)==MotorReference_Configure(&reference,channel,&config)); break;
      }
      case 7:
        assert(MotorControl_SetTarget(&actual,channel,NAN)==MotorReference_SetTarget(&reference,channel,NAN)); break;
      case 8:
        if(!(k%17)) actual.feedback.time_ms=reference.feedback.time_ms=UINT32_MAX-2;
        break;
      default: break;
    }
    same(); tick(1);
  }
  /* Explicit long idle, timeout, saturation/no-feedback and reversal paths. */
  init();
  float speeds[4]={390,-390,60,-60};
  assert(MotorControl_SetTargets(&actual,speeds)==MotorReference_SetTargets(&reference,speeds));
  for(unsigned k=0;k<600U/MOTOR_PERIOD_MS;++k) tick(1);
  assert(actual.feedback.faults==MOTOR_FAULT_TIMEOUT);
  MotorControl_ClearFaults(&actual); MotorReference_ClearFaults(&reference);
  for(unsigned k=0;k<1000;++k) tick(1);
  for(uint8_t i=0;i<4;++i)
    assert(MotorControl_SetOpen(&actual,i,200)==MotorReference_SetOpen(&reference,i,200));
  for(unsigned k=0;k<850U/MOTOR_PERIOD_MS;++k) {
    assert(MotorControl_KeepAlive(&actual)==MotorReference_KeepAlive(&reference)); tick(0);
  }
  assert(actual.feedback.faults==MOTOR_FAULT_NO_FEEDBACK);
  MotorControl_ClearFaults(&actual); MotorReference_ClearFaults(&reference);
  for(int sign=1;sign>=-1;sign-=2) {
    assert(MotorControl_SetOpen(&actual,0,(int16_t)(sign*200))==MotorReference_SetOpen(&reference,0,(int16_t)(sign*200)));
    tick(1); tick(1);
  }
  printf("EQUIVALENCE PASS period=%ums: %u bit-for-bit public state comparisons, 100000 random steps within legacy +/-390 RPM plus fault/idle/reversal paths\n",
         MOTOR_PERIOD_MS,comparisons);
  return 0;
}
