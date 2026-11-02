#ifndef CHASSIS_SERIAL_H
#define CHASSIS_SERIAL_H
#include "chassis_command.h"
#include "app_config.h"

/* All calls, command ownership and debugger clients belong to service task.
   Each valid nonzero command renews motor watchdog; no automatic keepalive.
   Poll before feeding bytes; gap epoch changes reset incomplete frames. */
void Chassis_SerialInit(void);
/* Debug USART3 may stop/clear at all times; movement is blocked while the
   Raspberry Pi owns a live 200ms command lease. Service task only. */
void Chassis_SerialSetMotionAllowed(uint8_t allowed);
void Chassis_SerialPoll(uint32_t now_ms, uint32_t rx_gap_epoch);
void Chassis_ReceiveBytes(const uint8_t *bytes, size_t length);
extern volatile uint32_t g_chassis_rx_bytes, g_chassis_accepted, g_chassis_rejected;
extern volatile uint32_t g_chassis_rx_resets, g_chassis_partial_timeouts;
/* Accepted duplicate commands renew without reapplying targets. */
extern volatile uint32_t g_chassis_target_updates, g_chassis_renewals;
/* Additional CRC-framed commands: R,channel,rpm (0..3 single, 4 all;
   signed integer RPM, up to five digits; zero stops all), CLEAR (only stopped/coasted below
   3 RPM). STOP/CLEAR discard trailing commands and never restart a target. */
extern volatile uint8_t g_chassis_serial_active;
extern volatile uint8_t g_chassis_csv_enabled, g_chassis_odom_reset_request;
extern volatile ChassisResult g_chassis_last_result;
#endif
