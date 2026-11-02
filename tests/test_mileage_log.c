#include "mileage_log.h"
#include "debug_uart.h"
#include "fused_odometry.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
volatile OdometryFeedback g_odometry_feedback;
volatile uint8_t g_chassis_csv_enabled;
uint32_t uart_mock_time,uart_mock_mask,uart_mock_ipsr;
static uint8_t wire[256];static unsigned sends;static HAL_StatusTypeDef result=HAL_OK;
void UART2_Process(void){}
HAL_StatusTypeDef UART2_SendAsync(const uint8_t *p,uint16_t n)
{assert(n<sizeof wire);memcpy(wire,p,n);wire[n]=0;++sends;return result;}
uint16_t Chassis_CRC16(const uint8_t *p,size_t n)
{uint16_t c=0xFFFF;while(n--){c^=(uint16_t)*p++<<8;for(unsigned i=0;i<8;++i)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));}return c;}
int main(void)
{
  MileageLog_Init();MileageLog_Process();assert(!sends);
  g_chassis_csv_enabled=1;MileageLog_Process();assert(sends==1 && strstr((char *)wire,"#ODOM,time_ms,x_right_m"));
  g_odometry_feedback=(OdometryFeedback){.pose={2.85,-.15,-.7853981633974483,1234,1},.distance_m=3.25,.wheel_yaw_rad=-.8,.imu_age_ms=10,.flags=1};
  MileageLog_Process();assert(sends==2 && strstr((char *)wire,"ODOM,1234,0.150000,2.850000,-0.785398,3.250000"));
  char *star=strchr((char *)wire,'*');unsigned crc;assert(star && sscanf(star+1,"%4X",&crc)==1 && crc==Chassis_CRC16(wire,(size_t)(star-(char *)wire)));
  FILE *f=fopen("tests/synthetic_csv_wire.txt","wb");assert(f);fwrite(wire,1,strlen((char *)wire),f);fclose(f);
  puts("MILEAGE PASS 01 disabled by default; header and CRC-framed right/forward-coordinate CSV rows");
  uart_mock_time=49;MileageLog_Process();assert(sends==2);uart_mock_time=50;result=HAL_BUSY;MileageLog_Process();assert(sends==3 && g_mileage_log_dropped==1 && g_mileage_log_frames==1);
  uart_mock_time=100;result=HAL_OK;MileageLog_Process();assert(g_mileage_log_frames==2);
  puts("MILEAGE PASS 02 20Hz pacing, no backlog bursts and visible busy drops");
  g_chassis_csv_enabled=0;MileageLog_Process();g_chassis_csv_enabled=1;MileageLog_Process();assert(strstr((char *)wire,"#ODOM,time_ms"));
  assert(!uart_mock_mask);
  puts("MILEAGE PASS 03 leaving CSV mode resets its header state without resetting mileage");
  return 0;
}
