#ifndef RPI_LINK_H
#define RPI_LINK_H
#include "stm32_protocol.h"
#include "app_config.h"

/* Pi 负责轨迹；MCU 检查 v3 字段范围、CRC、看门狗、故障及 PWM。
 * 线上动作 1=UP/CLOSE，2=DOWN/OPEN；脉宽与开关见 app_config.h。 */
typedef struct {
  uint8_t enabled, channel;
  uint16_t action1_us, action2_us;
} RPiActuator;
extern const RPiActuator g_rpi_servo_action, g_rpi_mech_action;
extern volatile uint32_t g_rpi_accepted, g_rpi_rejected, g_rpi_unknown;
extern volatile uint32_t g_rpi_watchdog_trips, g_rpi_tx_frames, g_rpi_tx_dropped;
extern volatile uint32_t g_rpi_unmapped_actions;
extern volatile uint8_t g_rpi_mode, g_rpi_online, g_rpi_last_seq;
extern ProtoParser g_rpi_parser;
void RPiLink_Init(void);
/* Service task is sole command/actuator owner. */
void RPiLink_Service(void);
/* Runs from the 1kHz timer ISR; no serial I/O, allocation or RTOS calls. */
void RPiLink_WatchdogTick(uint32_t now_ms);
/* Communication task: 50Hz state plus pending start notifications on USART1. */
void RPiLink_Transmit(void);
int RPiLink_DebugMotionAllowed(void);
#endif
