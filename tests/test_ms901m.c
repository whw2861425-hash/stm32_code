#include "ms901m.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned frame(uint8_t *b,uint8_t head,uint8_t id,const uint8_t *d,unsigned n)
{ b[0]=0x55;b[1]=head;b[2]=id;b[3]=(uint8_t)n;memcpy(b+4,d,n);b[4+n]=0;for(unsigned i=0;i<4+n;++i)b[4+n]=(uint8_t)(b[4+n]+b[i]);return n+5; }
static void range(MS901MParser *p,unsigned g,unsigned a)
{ uint8_t b[6],v=(uint8_t)g;frame(b,0xAF,3,&v,1);MS901M_Feed(p,b,6,0);v=(uint8_t)a;frame(b,0xAF,4,&v,1);MS901M_Feed(p,b,6,0); }
int main(void)
{
 MS901MParser p;MS901M_Init(&p);
 const uint8_t angle[]={0x55,0x55,1,6,0,0,0,0,0,0x40,0xF1};
 MS901M_Feed(&p,angle,11,10);assert(p.packets==1 && fabs(p.sample.angle_rad[2]-1.5707963267948966)<1e-12);
 puts("MS901M PASS 01 documented attitude frame, checksum and sensor-frame units");
 uint8_t b[40],d[12]={0,0x40,0,0x80,0,0x20,0,0x80,0,0,0,0x40};unsigned n=frame(b,0x55,3,d,12);
 MS901M_Feed(&p,b,n,20);assert(!(p.sample.valid_mask&MS901M_GYRO));
 for(unsigned g=0;g<4;++g)for(unsigned a=0;a<4;++a){range(&p,g,a);MS901M_Feed(&p,b,n,30);
 assert(p.sample.acceleration_g[0]==(double)(1U<<a));assert(p.sample.acceleration_g[1]==-(double)(2U<<a));
 assert(fabs(p.sample.gyro_rad_s[2]-(double)(250U<<g)*.5*3.14159265358979323846/180)<1e-12);}
 assert(p.sample.gyro_ms==30 && p.sample.acceleration_ms==30);
 assert(p.sample.gyro_saturated && p.sample.accel_saturated);
 puts("MS901M PASS 02 no guessed scales; all 16 range combinations and signed accel/gyro offsets");
 uint8_t q[6];MS901M_ReadRangeCommand(3,q);const uint8_t expect[]={0x55,0xAF,0x83,1,0,0x88};assert(!memcmp(q,expect,6));
 uint8_t bad=4;frame(b,0xAF,3,&bad,1);MS901M_Init(&p);MS901M_Feed(&p,b,6,0);assert(!p.ranges_valid);
 puts("MS901M PASS 03 exact read-only register command and invalid range rejection");
 for(unsigned k=0;k<=11;++k){MS901M_Init(&p);MS901M_Feed(&p,angle,k,0);MS901M_Feed(&p,angle+k,11-k,1);assert(p.packets==1);}
 MS901M_Init(&p);for(unsigned i=0;i<11;++i)MS901M_Feed(&p,angle+i,1,i);assert(p.packets==1);
 puts("MS901M PASS 04 every split and byte-wise arrival");
 MS901M_Init(&p);memcpy(b,angle,11);b[10]^=1;MS901M_Feed(&p,b,11,0);assert(!p.packets && p.checksum_errors);
 uint8_t noise[]={1,2,0x55,0x55,0x55,0xFF};MS901M_Feed(&p,noise,sizeof noise,1);MS901M_Feed(&p,angle,11,1);assert(p.packets==1 && p.length_errors);
 puts("MS901M PASS 05 checksum/length corruption and overlapping header recovery");
 MS901M_Init(&p);frame(b,0x55,1,d,5);MS901M_Feed(&p,b,10,0);assert(!p.sample.valid_mask);
 frame(b,0x55,2,d,7);MS901M_Feed(&p,b,12,0);assert(!p.sample.valid_mask && p.unknown_packets==2);
 puts("MS901M PASS 06 wrong known length and unsupported frames never publish samples");
 MS901M_Init(&p);MS901M_Feed(&p,angle,5,UINT32_MAX-49);MS901M_Poll(&p,50);assert(!p.used && p.timeouts==1);
 range(&p,0,0);MS901M_ResetStream(&p);assert(!p.ranges_valid && !p.sample.valid_mask && p.sample.epoch);
 MS901M_Feed(&p,angle,11,60);assert(p.sample.angle_seq==1);
 puts("MS901M PASS 07 timeout wrap and stream gap invalidate samples and range configuration");
 uint32_t seed=3;for(unsigned i=0;i<100000;++i){seed=seed*1664525U+1013904223U;uint8_t x=(uint8_t)(seed>>24);MS901M_Feed(&p,&x,1,i/50);assert(p.used<33);}
 MS901M_ResetStream(&p);unsigned before=p.packets;MS901M_Feed(&p,angle,11,3000);assert(p.packets==before+1);
 puts("MS901M PASS 08 bounded noisy-stream stress and recovery");
 const uint8_t quat[]={0,0x40,0,0xC0,0,0x40,0,0x40};
 frame(b,0x55,2,quat,sizeof quat);MS901M_Feed(&p,b,13,3010);
 assert(p.sample.quaternion_seq==1 && p.sample.quaternion_ms==3010 && (p.sample.valid_mask&MS901M_QUATERNION));
 assert(p.sample.quaternion[0]==.5 && p.sample.quaternion[1]==-.5 && p.sample.quaternion[3]==.5);
 const uint8_t magnetic[]={0x34,0x12,0xFF,0xFF,0,0x80,0x2E,0xFB};
 frame(b,0x55,4,magnetic,sizeof magnetic);MS901M_Feed(&p,b,13,3020);
 assert((p.sample.valid_mask&MS901M_MAG) && p.sample.magnetic_ms==3020);
 assert(p.sample.magnetic_counts[0]==4660 && p.sample.magnetic_counts[1]==-1 &&
        p.sample.magnetic_counts[2]==-32768 && p.sample.magnetic_temp_cdeg==-1234);
 range(&p,1,1);assert((p.sample.valid_mask&(MS901M_QUATERNION|MS901M_MAG))==(MS901M_QUATERNION|MS901M_MAG));
 MS901M_ResetStream(&p);assert(!p.sample.valid_mask);
 puts("MS901M PASS 09 quaternion/magnetic/temperature signed fields, independent range and stream validity");
 return 0;
}
