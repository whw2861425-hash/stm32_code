#include "mileage_log.h"
#include "fused_odometry.h"
#include "chassis_serial.h"
#include "debug_uart.h"
#include <stdio.h>
static uint8_t header_sent;
static uint32_t last_ms;
volatile uint32_t g_mileage_log_frames, g_mileage_log_dropped;
void MileageLog_Init(void)
{
  header_sent = 0;
  last_ms = 0;
  g_mileage_log_frames = g_mileage_log_dropped = 0;
}
void MileageLog_Process(void)
{
  UART2_Process();
  if (!g_chassis_csv_enabled) {
    header_sent = 0;
    return;
  }
  if (!header_sent) {
    static const char header[] = "\r\n#ODOM,time_ms,x_right_m,y_forward_m,yaw_rad,distance_m,wheel_"
                                 "yaw_rad,imu_age_ms,flags,valid\r\n";
    if (UART2_SendAsync((const uint8_t *)header, (uint16_t)(sizeof header - 1U)) == HAL_OK) {
      header_sent = 1;
      last_ms = HAL_GetTick() - MILEAGE_LOG_PERIOD_MS;
    }
    return;
  }
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - last_ms) < MILEAGE_LOG_PERIOD_MS)
    return;
  last_ms = now;
  OdometryFeedback s;
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  s = g_odometry_feedback;
  __set_PRIMASK(key);
  char line[UART2_TX_CAPACITY];
  int n = snprintf(line, sizeof line, "ODOM,%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%lu,%lu,%u",
                   (unsigned long)s.pose.time_ms, -s.pose.y_m, s.pose.x_m, s.pose.yaw_rad,
                   s.distance_m, s.wheel_yaw_rad, (unsigned long)s.imu_age_ms,
                   (unsigned long)s.flags, (unsigned)s.pose.valid);
  if (n <= 0 || (size_t)n + 7U >= sizeof line) {
    ++g_mileage_log_dropped;
    return;
  }
  uint16_t crc = Chassis_CRC16((const uint8_t *)line, (size_t)n);
  int tail = snprintf(line + n, sizeof line - (size_t)n, "*%04X\r\n", (unsigned)crc);
  if (tail != 7) {
    ++g_mileage_log_dropped;
    return;
  }
  if (UART2_SendAsync((const uint8_t *)line, (uint16_t)(n + tail)) == HAL_OK)
    ++g_mileage_log_frames;
  else
    ++g_mileage_log_dropped;
}
