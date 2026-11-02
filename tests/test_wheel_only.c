#include "fused_odometry.h"
#include "imu_uart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#if IMU_ENABLE != 0
#error "This test validates the wheel-only build"
#endif
UART_HandleTypeDef huart3={USART3,0,HAL_UART_STATE_READY,HAL_UART_STATE_READY};
uint32_t uart_mock_time,uart_mock_mask,uart_mock_ipsr;
static unsigned receives,reconfigurations;
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{ (void)h;(void)p;(void)n;++receives;return HAL_ERROR; }
HAL_StatusTypeDef IMU_TestConfigureBaud(uint32_t baud)
{ (void)baud;++reconfigurations;return HAL_ERROR; }
static const double tick=(double)MOTOR_WHEEL_PERIMETER_M/MOTOR_COUNTS_PER_REV;
static MotorSnapshot m;
static FusedOdometry f;
static MS901MSample imu;
static void step(int a,int b,int c,int d)
{
  int values[4]={a,b,c,d};
  for(unsigned i=0;i<4;++i)m.motor[i].total_count+=values[i];
  m.time_ms+=10;imu.angle_ms=imu.gyro_ms=m.time_ms;
  ++imu.angle_seq;++imu.gyro_seq;
  assert(FusedOdometry_Update(&f,&m,&imu,m.time_ms)==CHASSIS_OK);
  assert(f.feedback.pose.valid && f.feedback.flags==ODOM_IMU_DISABLED);
  assert(f.feedback.imu_age_ms==UINT32_MAX && !f.imu_aligned);
  assert(f.feedback.gyro_bias_rad_s==0 && !f.feedback.rejected_steps);
}
int main(void)
{
  IMU_Init();assert(IMUUART_StartReceive()==HAL_OK && !receives);
  for(unsigned i=0;i<10;++i) {uart_mock_time+=2000;IMU_Process();}
  assert(!reconfigurations && !receives && !g_imu_online && !g_imu_detected_baud);
  assert(!g_imu_queries && g_imu_sample_age_ms==UINT32_MAX);
  puts("WHEELONLY PASS 01 disabled IMU never arms RX or sends range queries; missing hardware cannot fail startup");
  huart3.ErrorCode=HAL_UART_ERROR_ORE;
  IMUUART_RxCpltCallback(&huart3);IMUUART_ErrorCallback(&huart3);
  assert(!g_imu_rx_bytes && !g_imu_rx_errors && !g_imu_sample.valid_mask && !uart_mock_mask);
  puts("WHEELONLY PASS 02 dormant sensor callbacks leave command UARTs and diagnostics untouched");

  assert(FusedOdometry_Reset(&f,&m)==CHASSIS_OK);
  imu.valid_mask=MS901M_ANGLE|MS901M_GYRO;imu.angle_rad[2]=1.8;imu.gyro_rad_s[2]=2;
  step(1000,1000,1000,1000);step(-1000,-1000,-1000,-1000);
  assert(fabs(f.feedback.pose.x_m)<1e-12 && f.feedback.pose.yaw_rad==0);
  assert(fabs(f.feedback.distance_m-2000*tick)<1e-12);
  imu.angle_rad[2]=NAN;imu.gyro_rad_s[2]=INFINITY;
  step(1000,-1000,1000,-1000);
  assert(fabs(f.feedback.pose.y_m-1000*tick)<1e-12 && f.feedback.pose.yaw_rad==0);
  assert(fabs(f.feedback.distance_m-3000*tick)<1e-12);
  puts("WHEELONLY PASS 03 forward/reverse/sideways mileage ignores even fresh and nonfinite sensor data");
  FusedOdometry_Reset(&f,&m);step(-1000,1000,1000,-1000);
  double yaw=1000*tick/CHASSIS_YAW_LEVER_M;
  assert(f.feedback.distance_m==0 && fabs(f.feedback.pose.yaw_rad-yaw)<1e-12);
  assert(f.feedback.pose.yaw_rad==f.feedback.wheel_yaw_rad);
  puts("WHEELONLY PASS 04 yaw comes from wheel counts and in-place rotation adds no center mileage");
  FusedOdometry_Reset(&f,&m);step(-500,1500,1500,-500);
  double radius=CHASSIS_YAW_LEVER_M*.5;
  assert(fabs(f.feedback.pose.x_m-radius*sin(yaw))<1e-10);
  assert(fabs(f.feedback.pose.y_m-radius*(1-cos(yaw)))<1e-10);
  assert(fabs(f.feedback.distance_m-500*tick)<1e-12);
  FusedOdometry_Reset(&f,&m);
  assert(f.feedback.distance_m==0 && f.feedback.pose.x_m==0 && f.feedback.pose.yaw_rad==0);
  assert(f.feedback.flags==ODOM_IMU_DISABLED && f.feedback.pose.valid);
  puts("WHEELONLY PASS 05 wheel-only arc integration and explicit pose/mileage reset remain available");
  return 0;
}
