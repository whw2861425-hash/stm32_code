#ifndef S288_SERVO_H
#define S288_SERVO_H

#include <stdint.h>
#include "app_config.h"

enum {
  S288_FAULT_NONE = 0U,
  S288_FAULT_MERROR = 1U,
  S288_FAULT_OVERTEMP = 2U,
  S288_FAULT_BOOT_TIMEOUT = 4U
};

typedef struct {
  uint32_t tx_count;
  uint32_t rx_ok;
  uint32_t crc_err;
  uint32_t no_reply;
  uint32_t uart_err;
  uint32_t brr;
  uint32_t kernel_hz;
  uint32_t fb_time_ms;
  uint32_t fb_merror;
  uint32_t fb_mwarn;
  int32_t fb_temp;
  uint32_t fb_sensor;
  float fb_vol;
  float fb_pos;
  float fb_expos;
  float fb_spd;
  float fb_tor;
  float boot_pos;
  float cmd_pos;
  float cmd_vel;
  int16_t servo_cdeg;
  int16_t target_deg;
  uint8_t fb_valid;
  uint8_t fb_mode;
  uint8_t boot_anchored;
  uint8_t armed;
  uint8_t fault_latched;
  uint8_t fault_reason;
  float int_tor;
} S288Status;

typedef struct {
  uint8_t latched;
  uint8_t reason;
  uint8_t overtemp_streak;
  uint8_t recovering;
  uint32_t healthy_since_ms;
  uint32_t last_healthy_ms;
} S288FaultState;

typedef struct {
  float home_pos_rad;
  float cmd_pos_rad;
  float cmd_vel_rad_s;
  float int_tor;
  uint8_t prev_armed;
  int16_t prev_target_deg;
} S288ControlState;

extern volatile S288Status g_s288_status;

float S288_WrapPi(float rad);
float S288_AnchorHomeRad(float fb_pos_rad);
int16_t S288_PositionCdeg(float home_pos_rad, float pos_rad);
void S288_FaultReset(S288FaultState *fs);
uint8_t S288_CheckFeedback(volatile S288Status *status, S288FaultState *fs, uint32_t now_ms,
                           uint8_t reply_ok);
uint8_t S288_UpdateFaultState(S288FaultState *fs, uint32_t merror, int32_t temp_c, uint32_t now_ms);
void S288_ControllerReset(S288ControlState *st, float home_pos_rad, float init_pos_rad,
                          int16_t init_deg);
void S288_ControllerStep(S288ControlState *st, uint8_t armed, int16_t target_deg, uint8_t fb_valid,
                         uint8_t fb_fresh, float fb_pos_rad, float dt_s, float *out_pos_rad,
                         float *out_tor_nm, float *out_kp, float *out_kd);

/* Unstalls STM32H7 USART234578 glitch-free clock mux after SYSRESETREQ when PLL2Q was active. */
void S288_RecoverUartClockMux(void);
void S288_Init(void);
/* Called from service task (RPiLink_Service) on accepted Pi frames. */
void S288_SetTargetDeg(int16_t deg);
/* ISR-safe watchdog notification called from 1 kHz RPi watchdog (holds angle by default). */
void S288_OnWatchdogTrip(void);
/* Called periodically from lowest-priority communication task (500 Hz). */
void S288_Process(void);
/* Returns signed rear servo angle in 0.01 deg, or 0x7FFF if unavailable/stale. */
int16_t S288_GetServoCdeg(uint32_t now_ms);

#endif
