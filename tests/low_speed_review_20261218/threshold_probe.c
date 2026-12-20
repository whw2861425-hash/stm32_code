#include "motor_control.h"
#include <stdio.h>
#include <math.h>
int main(void){
float v[]={.08f*.1654f,.15f*.1654f,.025f,.040f,.205f};
for(int j=0;j<5;j++)for(int a=0;a<4;a++){
 MotorControl c;uint16_t enc[4]={0};MotorControl_Init(&c,enc);
 float r=v[j]/MOTOR_MPS_PER_RPM;
 if((a&2)&&r<15)c.config[0].ki*=(r<=6?3.5f:3.5f-(r-6)/6)/2;
 int t50=0,t80=0,t110=0,p100=0,p200=0;
 for(int t=1;t<=3000;t++){
 if(t%20==1) MotorControl_SetTarget(&c,0,r);
 if(t==1&&(a&1)&&r<30)c.pi[0].output=c.pi[0].integral=50*c.reference_counts_per_permille;
 MotorControl_Tick(&c,enc);
 int p=c.feedback.motor[0].pwm_permille;
 if(t==100)p100=p;if(t==200)p200=p;
 if(!t50&&p>=50)t50=t;if(!t80&&p>=80)t80=t;if(!t110&&p>=110)t110=t;
 if(t>=200&&t110)break;
 }
 printf("%.3f %d %d %d %d %d %d\n",r,a,p100,p200,t50,t80,t110);
}}
