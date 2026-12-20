#include "stm32_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned calls;
static uint8_t last_type, last_length, last_payload[64];
static void receive(uint8_t type,const uint8_t *p,uint8_t n,void *ctx)
{ (void)ctx; ++calls; last_type=type; last_length=n; memcpy(last_payload,p,n); }
static const uint8_t motion[]={0xAA,0x55,0x10,12,1,1,100,0,0xEC,0xFF,0xCE,0xFF,1,2,0x96,0x00,0xDA,0xFD};
static void feed(ProtoParser *p,const uint8_t *b,size_t n,uint32_t ms)
{ Proto_Feed(p,b,n,ms,receive,NULL); }
static size_t make(uint8_t *p,uint8_t type,uint8_t n)
{
  p[0]=0xAA;p[1]=0x55;p[2]=type;p[3]=n;
  uint16_t crc=proto_crc16(p+2,(uint16_t)n+2);
  p[n+4]=(uint8_t)crc;p[n+5]=(uint8_t)(crc>>8);return n+6U;
}
int main(void)
{
  ProtoParser p={0}; proto_motion_t m;
  assert(proto_crc16((const uint8_t *)"123456789",9)==0x4B37);
  feed(&p,motion,sizeof motion,0); assert(calls==1 && last_type==0x10 && last_length==12);
  assert(Proto_DecodeMotion(last_payload,last_length,&m));
  assert(m.seq==1 && m.mode==1 && m.v_y_mm_s==100 && m.v_x_mm_s==-20 && m.omega_mrad_s==-50);
  assert(m.servo==PROTO_UP && m.mech==PROTO_OPEN && m.gimbal_deg==150);
  puts("PROTO PASS 01 published downlink vector and independent Modbus check value");
  proto_state_t s={2,150,2850,-4500,100,-20,-50,12000,123456U,9000};uint8_t frame[70]={0};
  uint8_t expected[33]={0xAA,0x55,0x11,0x1B,2,0x96,0,0,0,0x22,0x0B,0,0,
      0x6C,0xEE,0xFF,0xFF,100,0,0xEC,0xFF,0xCE,0xFF,0xE0,0x2E,
      0x40,0xE2,0x01,0x00,0x28,0x23,0,0};
  uint16_t exp_crc=proto_crc16(expected+2,29);
  expected[31]=(uint8_t)exp_crc;expected[32]=(uint8_t)(exp_crc>>8);
  assert(Proto_EncodeState(&s,frame)==sizeof expected && memcmp(frame,expected,sizeof expected)==0);
  assert(Proto_EncodeState(NULL,frame)==0 && Proto_EncodeState(&s,NULL)==0);
  puts("PROTO PASS 02 exact 33-byte v4 uplink vector (27B payload) and packed sizes");
  for(unsigned at=0;at<=sizeof motion;++at) {
    Proto_Reset(&p);unsigned before=calls;
    feed(&p,motion,at,10);feed(&p,motion+at,sizeof motion-at,11);assert(calls==before+1);
  }
  Proto_Reset(&p);unsigned before=calls;
  for(unsigned i=0;i<sizeof motion;++i) feed(&p,motion+i,1,20+i);
  assert(calls==before+1);
  puts("PROTO PASS 03 every split and byte-at-a-time reception");
  uint8_t both[2*sizeof motion];memcpy(both,motion,sizeof motion);memcpy(both+sizeof motion,motion,sizeof motion);
  before=calls;feed(&p,both,sizeof both,40);assert(calls==before+2);
  uint8_t noise[]={0,0x55,0xAA,0xAA};feed(&p,noise,sizeof noise,41);
  before=calls;feed(&p,motion,sizeof motion,41);assert(calls==before+1);
  puts("PROTO PASS 04 coalesced frames, noise and overlapping AA headers");
  uint8_t bad[sizeof motion];memcpy(bad,motion,sizeof bad);bad[6]^=1;
  before=calls;feed(&p,bad,sizeof bad,42);feed(&p,motion,sizeof motion,42);
  assert(calls==before+1 && p.crc_errors);
  uint8_t nested[70]={0};nested[0]=0xAA;nested[1]=0x55;nested[2]=0x90;nested[3]=20;
  memcpy(nested+7,motion,sizeof motion);before=calls;feed(&p,nested,26,43);assert(calls==before+1);
  puts("PROTO PASS 05 CRC failure drops one byte and recovers an embedded valid frame");
  uint8_t oversized[]={0xAA,0x55,0x10,65};feed(&p,oversized,4,44);
  before=calls;feed(&p,motion,sizeof motion,44);assert(calls==before+1 && p.length_errors);
  memset(frame,0xA5,sizeof frame);size_t n=make(frame,0x99,64);
  before=calls;feed(&p,frame,n,45);assert(calls==before+1 && last_type==0x99 && last_length==64);
  n=make(frame,0x99,0);feed(&p,frame,n,45);assert(last_length==0);
  puts("PROTO PASS 06 oversized length, unknown types, empty and maximum payload");
  Proto_Reset(&p);before=calls;feed(&p,motion,7,100);Proto_Poll(&p,199);assert(p.used==7);
  Proto_Poll(&p,200);assert(!p.used && p.partial_timeouts);
  feed(&p,motion+7,sizeof motion-7,201);assert(calls==before);
  feed(&p,motion,sizeof motion,202);assert(calls==before+1);
  Proto_Reset(&p);feed(&p,motion,3,UINT32_MAX-49U);Proto_Poll(&p,50);assert(!p.used);
  puts("PROTO PASS 07 partial timeout boundary and uint32 clock wrap");
  uint8_t payload[]={255,1,0xD0,0x8A,0x30,0x75,0xFF,0xFF,2,2,0x2C,0x01};
  assert(Proto_DecodeMotion(payload,sizeof payload,&m));
  assert(m.v_y_mm_s==-30000 && m.v_x_mm_s==30000 && m.omega_mrad_s==-1 && m.gimbal_deg==300);
  payload[4]=0x31;assert(!Proto_DecodeMotion(payload,sizeof payload,&m));
  payload[1]=PROTO_STOP;assert(Proto_DecodeMotion(payload,sizeof payload,&m));
  assert(!m.v_y_mm_s && !m.v_x_mm_s && !m.omega_mrad_s);
  payload[4]=0x30;
  for (unsigned mode=2; mode<=255; ++mode) {
    payload[1]=(uint8_t)mode;
    assert(!Proto_DecodeMotion(payload,sizeof payload,&m));
  }
  payload[1]=PROTO_STOP;payload[8]=3;assert(!Proto_DecodeMotion(payload,sizeof payload,&m));
  puts("PROTO PASS 08 signed speed limits, forced-zero STOP and invalid modes/actions");
  s=(proto_state_t){255,INT32_MIN,INT32_MAX,0,INT16_MIN,INT16_MAX,-1,65535,UINT32_MAX,PROTO_SERVO_CDEG_UNKNOWN};
  Proto_EncodeState(&s,frame);
  assert(frame[5]==0 && frame[8]==0x80 && frame[12]==0x7F && frame[19]==0xFF &&
         frame[20]==0x7F && frame[23]==0xFF && frame[24]==0xFF &&
         frame[25]==0xFF && frame[28]==0xFF && frame[29]==0xFF && frame[30]==0x7F);
  puts("PROTO PASS 09 explicit little-endian encoding of signed extrema and 0x7FFF unknown servo");
  uint32_t random=1;
  for(unsigned trial=0;trial<10000;++trial) {
    random=random*1664525U+1013904223U;uint8_t b=(uint8_t)(random>>24);
    feed(&p,&b,1,300+trial/20);assert(p.used<=PROTO_MAX_FRAME);
    if(trial%83U==0) { Proto_Reset(&p);before=calls;feed(&p,motion,sizeof motion,300+trial/20);assert(calls==before+1); }
  }
  puts("PROTO PASS 10 deterministic noise stress with bounded storage and valid frame recovery");
  const uint8_t legacy[]={0xAA,0x55,0x10,8,1,1,100,0,0xCE,0xFF,1,1,1,0xF2};
  assert(!Proto_DecodeMotion(legacy+4,8,&m));
  assert(!Proto_DecodeMotion(motion+4,11,&m));
  assert(!Proto_DecodeMotion(NULL,12,&m) && !Proto_DecodeMotion(motion+4,12,NULL));
  uint8_t semantic[PROTO_MOTION_PAYLOAD_SIZE];memcpy(semantic,motion+4,sizeof semantic);
  semantic[9]=3;assert(!Proto_DecodeMotion(semantic,sizeof semantic,&m));
  semantic[9]=PROTO_CLOSE;
  semantic[10]=0x2D;semantic[11]=0x01;assert(!Proto_DecodeMotion(semantic,sizeof semantic,&m)); /* 301 rejected */
  semantic[10]=0xFF;semantic[11]=0xFF;assert(!Proto_DecodeMotion(semantic,sizeof semantic,&m)); /* -1 rejected */
  semantic[10]=0;semantic[11]=0;assert(Proto_DecodeMotion(semantic,sizeof semantic,&m) && m.gimbal_deg==0);
  semantic[10]=0x2C;semantic[11]=0x01;assert(Proto_DecodeMotion(semantic,sizeof semantic,&m) && m.gimbal_deg==300);
  puts("PROTO PASS 11 legacy payload lengths and invalid mech/angle rejected");
  return 0;
}
