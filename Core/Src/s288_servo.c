#include "s288_servo.h"
#include "s288_protocol.h"
#include "stm32_protocol.h"
#ifndef S288_HOST_TEST
#include "stm32h7xx_hal.h"
#endif
#include <math.h>
#include <string.h>

#define S288_DEG_TO_RAD (S288_PI / 180.0f)
#define S288_RAD_TO_CDEG (18000.0f / S288_PI)
#define S288_WIRE_ZERO_DEG 150

volatile S288Status g_s288_status;

static float clampf(float v, float lo, float hi)
{
  if (!(v >= lo))
    return lo;
  return v > hi ? hi : v;
}

float S288_WrapPi(float rad)
{
  if (!isfinite(rad))
    return 0.0f;
  float w = fmodf(rad + S288_PI, 2.0f * S288_PI);
  if (w < 0.0f)
    w += 2.0f * S288_PI;
  return w - S288_PI;
}

float S288_AnchorHomeRad(float fb_pos_rad)
{
  if (!isfinite(fb_pos_rad))
    return 0.0f;
#if S288_ABS_HOME_ENABLE
  return fb_pos_rad + S288_WrapPi(S288_HOME_RAD - fb_pos_rad);
#else
  return fb_pos_rad;
#endif
}

int16_t S288_PositionCdeg(float home_pos_rad, float pos_rad)
{
  float cdeg = ((float)S288_HOME_CMD_DEG - (float)S288_WIRE_ZERO_DEG) * 100.0f +
               (float)S288_DIR_SIGN * (pos_rad - home_pos_rad) * S288_RAD_TO_CDEG;
  if (!isfinite(cdeg))
    return PROTO_SERVO_CDEG_UNKNOWN;
  if (cdeg >= 32766.0f)
    return 32766;
  if (cdeg <= -32768.0f)
    return -32768;
  return (int16_t)(cdeg < 0.0f ? cdeg - 0.5f : cdeg + 0.5f);
}

void S288_FaultReset(S288FaultState *fs)
{
  if (!fs)
    return;
  memset(fs, 0, sizeof *fs);
}

uint8_t S288_CheckFeedback(volatile S288Status *status, S288FaultState *fs, uint32_t now_ms,
                           uint8_t reply_ok)
{
  if ((uint32_t)(now_ms - status->fb_time_ms) > S288_STALE_MS)
    status->fb_valid = 0U;
  if (!reply_ok || !status->fb_valid)
    fs->recovering = 0U;
  return status->fb_valid;
}

uint8_t S288_UpdateFaultState(S288FaultState *fs, uint32_t merror, int32_t temp_c, uint32_t now_ms)
{
  if (!fs)
    return 0U;

  if (merror != 0U) {
    fs->latched = 1U;
    fs->reason |= S288_FAULT_MERROR;
    fs->recovering = 0U;
  }

  if (temp_c > S288_MAX_TEMP_C) {
    if (fs->overtemp_streak < 5U)
      ++fs->overtemp_streak;
    if (fs->overtemp_streak >= 5U) {
      fs->latched = 1U;
      fs->reason |= S288_FAULT_OVERTEMP;
      fs->recovering = 0U;
    }
  } else {
    fs->overtemp_streak = 0U;
  }

  if (fs->latched) {
    if (merror == 0U && temp_c <= S288_RECOVER_TEMP_C) {
      if (!fs->recovering || (uint32_t)(now_ms - fs->last_healthy_ms) > S288_STALE_MS) {
        fs->recovering = 1U;
        fs->healthy_since_ms = now_ms;
      } else if ((uint32_t)(now_ms - fs->healthy_since_ms) >= S288_FAULT_RECOVER_MS) {
        fs->latched = 0U;
        fs->reason &= (uint8_t)~(S288_FAULT_MERROR | S288_FAULT_OVERTEMP);
        fs->recovering = 0U;
      }
      fs->last_healthy_ms = now_ms;
    } else {
      fs->recovering = 0U;
    }
  }
  return fs->latched;
}

void S288_ControllerReset(S288ControlState *st, float home_pos_rad, float init_pos_rad,
                          int16_t init_deg)
{
  if (!st)
    return;
  st->home_pos_rad = home_pos_rad;
  st->cmd_pos_rad = init_pos_rad;
  st->cmd_vel_rad_s = 0.0f;
  st->int_tor = 0.0f;
  st->prev_armed = 0U;
  st->prev_target_deg = init_deg;
}

void S288_ControllerStep(S288ControlState *st, uint8_t armed, int16_t target_deg, uint8_t fb_valid,
                         uint8_t fb_fresh, float fb_pos_rad, float dt_s, float *out_pos_rad,
                         float *out_tor_nm, float *out_kp, float *out_kd)
{
  if (!st || !out_pos_rad || !out_tor_nm || !out_kp || !out_kd)
    return;

  dt_s = clampf(dt_s, 0.0005f, 0.050f);
  if (target_deg < 0)
    target_deg = 0;
  else if (target_deg > PROTO_GIMBAL_MAX_DEG)
    target_deg = PROTO_GIMBAL_MAX_DEG;

  if (!armed) {
    st->cmd_vel_rad_s = 0.0f;
    st->int_tor = 0.0f;
    if (fb_valid && isfinite(fb_pos_rad))
      st->cmd_pos_rad = fb_pos_rad;
    st->prev_armed = 0U;
    *out_pos_rad = st->cmd_pos_rad;
    *out_tor_nm = 0.0f;
    *out_kp = 0.0f;
    *out_kd = 0.0f;
    return;
  }

  if (!st->prev_armed) {
    st->cmd_vel_rad_s = 0.0f;
    st->int_tor = 0.0f;
    if (fb_valid && isfinite(fb_pos_rad))
      st->cmd_pos_rad = fb_pos_rad;
  } else if (target_deg != st->prev_target_deg) {
    st->int_tor = 0.0f;
  }
  st->prev_armed = 1U;
  st->prev_target_deg = target_deg;

  float goal = st->home_pos_rad +
               (float)S288_DIR_SIGN * ((float)target_deg - (float)S288_HOME_CMD_DEG) * S288_DEG_TO_RAD;
  float err = goal - st->cmd_pos_rad;
  float abs_err = fabsf(err);
  /* Smooth braking velocity bound: v_brake = sqrt(2 * a_max * |err|). */
  float v_brake = sqrtf(2.0f * S288_MAX_ACCEL_RAD_S2 * abs_err);
  float v_des = (err >= 0.0f ? 1.0f : -1.0f) * fminf(S288_MAX_RATE_RAD_S, v_brake);
  float dv_max = S288_MAX_ACCEL_RAD_S2 * dt_s;
  float dv = clampf(v_des - st->cmd_vel_rad_s, -dv_max, dv_max);
  st->cmd_vel_rad_s += dv;
  float step = st->cmd_vel_rad_s * dt_s;
  uint8_t settled = 0U;
  if (abs_err <= fabsf(step) + 0.0005f) {
    st->cmd_pos_rad = goal;
    st->cmd_vel_rad_s = 0.0f;
    settled = 1U;
  } else {
    st->cmd_pos_rad += step;
  }

  /* Scheme A: outer anti-windup torque integral active only after trajectory settles,
   * using fresh high-resolution rotor-derived fb_pos (never raw fb_expos). */
  if (!settled) {
    st->int_tor = 0.0f;
  } else if (fb_valid && fb_fresh && isfinite(fb_pos_rad)) {
    float pos_err = goal - fb_pos_rad;
    float abs_pos_err = fabsf(pos_err);
    if (abs_pos_err <= S288_I_BAND_RAD) {
      if (abs_pos_err > S288_I_DEADBAND_RAD) {
        float i_max = fminf(S288_I_TOR_MAX, S288_LIM_TOR);
        st->int_tor = clampf(st->int_tor + S288_KI * pos_err * dt_s, -i_max, i_max);
      }
    } else if (abs_pos_err > 3.0f * S288_I_BAND_RAD) {
      st->int_tor = 0.0f;
    }
  }

  *out_pos_rad = st->cmd_pos_rad;
  *out_tor_nm = clampf(st->int_tor, -S288_LIM_TOR, S288_LIM_TOR);
  *out_kp = clampf(S288_KP, 0.0f, S288_LIM_KP);
  *out_kd = clampf(S288_KD, 0.0f, S288_LIM_KD);
}

#ifndef S288_HOST_TEST

#define S288_PORT UART5
#define S288_GPIO GPIOB
#define S288_PIN GPIO_PIN_13
#define S288_GPIO_AF GPIO_AF14_UART5
#define S288_REPLY_TIMEOUT_US 600U

static S288Cmd_t s288_cmd;
static S288Data_t s288_fbk;
static S288ControlState s288_ctrl;
static S288FaultState s288_fault;
static uint8_t s288_rxbuf[64];
static volatile int16_t req_target_deg = S288_HOME_CMD_DEG;
static volatile uint8_t req_armed = 0U;
static volatile uint8_t req_disarm = 0U;
static uint8_t s288_inited = 0U;
static uint32_t last_step_ms = 0U;
static uint8_t boot_anchored = 0U;
static uint8_t boot_homing = 0U;
static uint32_t boot_home_start_ms = 0U;
static uint8_t fault_latched = 0U;
static uint8_t last_rx_ok = 0U;

static int find_reply(uint32_t n)
{
  int saw_bad = 0;
  for (uint32_t i = 0; i + 26U <= n; ++i) {
    if (s288_rxbuf[i] != 0xFCU || s288_rxbuf[i + 1U] != 0xEEU)
      continue;
    memcpy(&s288_fbk.motor_recv_data.head[0], &s288_rxbuf[i], 26U);
    s288_fbk.rxlen = 26U;
    S288Proto_Unpack(&s288_fbk);
    if (s288_fbk.correct && s288_fbk.motor_id == S288_ID)
      return 1;
    saw_bad = 1;
  }
  if (saw_bad)
    ++g_s288_status.crc_err;
  return 0;
}

void S288_RecoverUartClockMux(void)
{
  /* After SYSRESETREQ while USART234578SEL was PLL2Q, PLL2 turns off while the
   * glitch-free mux tries to switch back to D2PCLK1, stalling USART3 TEACK/REACK.
   * Briefly clocking PLL2Q with USART28SEL=0 (D2PCLK1) completes the mux switch
   * before MX_USART3_UART_Init() runs, then turns PLL2 back off cleanly. */
  MODIFY_REG(RCC->D2CCIP2R, RCC_D2CCIP2R_USART28SEL, RCC_USART234578CLKSOURCE_D2PCLK1);
  if ((RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM2) == 0U)
    MODIFY_REG(RCC->PLLCKSELR, RCC_PLLCKSELR_DIVM2, 32U << RCC_PLLCKSELR_DIVM2_Pos);
  SET_BIT(RCC->PLLCFGR, RCC_PLLCFGR_DIVQ2EN);
  SET_BIT(RCC->CR, RCC_CR_PLL2ON);

  uint32_t t0 = HAL_GetTick();
  while ((RCC->CR & RCC_CR_PLL2RDY) == 0U && (uint32_t)(HAL_GetTick() - t0) < 10U) {
  }
  for (volatile uint32_t i = 0U; i < 128U; ++i) {
  }

  CLEAR_BIT(RCC->CR, RCC_CR_PLL2ON);
  t0 = HAL_GetTick();
  while ((RCC->CR & RCC_CR_PLL2RDY) != 0U && (uint32_t)(HAL_GetTick() - t0) < 10U) {
  }
}

void S288_Init(void)
{
  RCC_PeriphCLKInitTypeDef per = {0};
  GPIO_InitTypeDef g = {0};
  PLL2_ClocksTypeDef pll2 = {0};

  memset((void *)&g_s288_status, 0, sizeof g_s288_status);
  g_s288_status.servo_cdeg = PROTO_SERVO_CDEG_UNKNOWN;
  g_s288_status.target_deg = S288_HOME_CMD_DEG;
  req_target_deg = S288_HOME_CMD_DEG;
  req_armed = (uint8_t)S288_BOOT_AUTO_HOME;
  req_disarm = 0U;
  boot_anchored = 0U;
  boot_homing = (uint8_t)S288_BOOT_AUTO_HOME;
  boot_home_start_ms = 0U;
  fault_latched = 0U;
  S288_FaultReset(&s288_fault);
  last_rx_ok = 0U;
  S288_ControllerReset(&s288_ctrl, 0.0f, 0.0f, S288_HOME_CMD_DEG);
  last_step_ms = HAL_GetTick();

  /* PLL2Q = 64 MHz HSI / 4 * 30 / 5 = 96 MHz -> USART234578 kernel clock.
   * UART5 @ 6 Mbps => BRR = 16 exact (0.00% error).
   * USART2/USART3 @ 115200 => BRR = 833 (0.04% error, compatible with debug/MS901M). */
  per.PeriphClockSelection = RCC_PERIPHCLK_USART234578;
  per.PLL2.PLL2M = 4U;
  per.PLL2.PLL2N = 30U;
  per.PLL2.PLL2P = 2U;
  per.PLL2.PLL2Q = 5U;
  per.PLL2.PLL2R = 2U;
  per.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  per.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  per.PLL2.PLL2FRACN = 0U;
  per.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK)
    return;

  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  if (pll2.PLL2_Q_Frequency == 0U)
    return;

  /* Re-sync USART2/USART3 BRR to the new 96 MHz kernel clock before RX starts. */
  if (UART2_DEBUG_ENABLE) {
    uint32_t u2_cr1 = USART2->CR1;
    CLEAR_BIT(USART2->CR1, USART_CR1_UE);
    USART2->BRR = (pll2.PLL2_Q_Frequency + (UART2_BAUDRATE / 2U)) / UART2_BAUDRATE;
    USART2->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
    USART2->CR1 = u2_cr1;
  }

  uint32_t u3_cr1 = USART3->CR1;
  CLEAR_BIT(USART3->CR1, USART_CR1_UE);
  USART3->BRR = (pll2.PLL2_Q_Frequency + (IMU_BAUDRATE / 2U)) / IMU_BAUDRATE;
  USART3->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
  USART3->CR1 = u3_cr1;

  __HAL_RCC_UART5_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_NVIC_DisableIRQ(UART5_IRQn);
  CLEAR_BIT(S288_PORT->CR1, USART_CR1_UE);

  /* Configure PB13 AF14 OD+PU for single-wire half-duplex S288 bus. */
  g.Pin = S288_PIN;
  g.Mode = GPIO_MODE_AF_OD;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = S288_GPIO_AF;
  HAL_GPIO_Init(S288_GPIO, &g);

  S288_PORT->CR1 = 0U;
  S288_PORT->CR2 = 0U;
  S288_PORT->CR3 = USART_CR3_HDSEL;
  S288_PORT->PRESC = 0U;
  S288_PORT->BRR = (pll2.PLL2_Q_Frequency + 3000000U) / 6000000U;
  S288_PORT->ICR = 0xFFFFFFFFU;
  /* Enable 16-byte hardware FIFO, RX on, TX off (bus released while idle). */
  S288_PORT->CR1 = USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_UE;

  g_s288_status.brr = S288_PORT->BRR;
  g_s288_status.kernel_hz = pll2.PLL2_Q_Frequency;
  s288_inited = 1U;
}

void S288_SetTargetDeg(int16_t deg)
{
  if (deg < 0)
    deg = 0;
  else if (deg > PROTO_GIMBAL_MAX_DEG)
    deg = PROTO_GIMBAL_MAX_DEG;
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  req_target_deg = deg;
  req_disarm = 0U;
  req_armed = 1U;
  __set_PRIMASK(key);
}

void S288_OnWatchdogTrip(void)
{
#if S288_WATCHDOG_DISARM
  req_disarm = 1U;
#else
  /* Keep actively holding the last valid target angle on Pi link watchdog so
   * the gimbal never goes limp or sag-snaps on transient >200 ms link gaps.
   * Over-temperature (>82 C) and hardware MError still disarm immediately. */
#endif
}

static int exchange_once(void)
{
  uint32_t n = 0U;
  const uint8_t *tx = (const uint8_t *)&s288_cmd.motor_send_data;

  /* Switch to TX-only (RE=0 prevents self-echo) with push-pull drive for 6 Mbps edges. */
  CLEAR_BIT(S288_PORT->CR1, USART_CR1_RE);
  while (S288_PORT->ISR & USART_ISR_RXNE_RXFNE)
    (void)S288_PORT->RDR;
  S288_PORT->ICR =
      USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF | USART_ICR_IDLECF;
  S288_GPIO->OTYPER &= ~S288_PIN;
  SET_BIT(S288_PORT->CR1, USART_CR1_TE);
  uint32_t t_wait = HAL_GetTick();
  while (!(S288_PORT->ISR & USART_ISR_TEACK)) {
    if ((uint32_t)(HAL_GetTick() - t_wait) >= 2U) {
      S288_GPIO->OTYPER |= S288_PIN;
      S288_PORT->CR1 = (S288_PORT->CR1 & ~USART_CR1_TE) | USART_CR1_RE;
      return 0;
    }
  }

  for (unsigned i = 0; i < 20U; ++i) {
    while (!(S288_PORT->ISR & USART_ISR_TXE_TXFNF)) {
      if ((uint32_t)(HAL_GetTick() - t_wait) >= 2U) {
        S288_GPIO->OTYPER |= S288_PIN;
        S288_PORT->CR1 = (S288_PORT->CR1 & ~USART_CR1_TE) | USART_CR1_RE;
        return 0;
      }
    }
    S288_PORT->TDR = tx[i];
  }
  /* Wait interruptibly while TX FIFO drains; once TXFE sets, only the final
   * byte remains in the shift register (<= 1.67 us at 6 Mbps). */
  while (!(S288_PORT->ISR & USART_ISR_TXFE)) {
    if ((uint32_t)(HAL_GetTick() - t_wait) >= 2U)
      break;
  }

  /* Release bus immediately after last stop bit under a bounded <= 2 us IRQ
   * mask so 1 kHz TIM6 preemption cannot hold PB13 push-pull into S288's reply. */
  uint32_t bus_key = __get_PRIMASK();
  __disable_irq();
  uint32_t tc_guard = 4000U;
  while (!(S288_PORT->ISR & USART_ISR_TC) && --tc_guard != 0U) {
  }
  S288_PORT->ICR =
      USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF | USART_ICR_IDLECF;
  S288_GPIO->OTYPER |= S288_PIN;
  S288_PORT->CR1 = (S288_PORT->CR1 & ~USART_CR1_TE) | USART_CR1_RE;
  __set_PRIMASK(bus_key);
  ++g_s288_status.tx_count;

  uint32_t t0_ms = HAL_GetTick();
  uint32_t start_cyc = DWT->CYCCNT;
  uint32_t max_cyc = (SystemCoreClock / 1000000U) * S288_REPLY_TIMEOUT_US;
  uint8_t dwt_alive = 0U;

  while ((uint32_t)(HAL_GetTick() - t0_ms) < 2U) {
    uint32_t isr = S288_PORT->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
      g_s288_status.uart_err |= isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE);
      S288_PORT->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
    }
    while (S288_PORT->ISR & USART_ISR_RXNE_RXFNE) {
      uint8_t b = (uint8_t)S288_PORT->RDR;
      if (n < sizeof s288_rxbuf)
        s288_rxbuf[n++] = b;
    }
    if (S288_PORT->ISR & USART_ISR_IDLE) {
      S288_PORT->ICR = USART_ICR_IDLECF;
      if (n >= 26U)
        break;
    }
    if (n >= sizeof s288_rxbuf)
      break;
    uint32_t elapsed = DWT->CYCCNT - start_cyc;
    if (elapsed != 0U)
      dwt_alive = 1U;
    if (dwt_alive && elapsed >= max_cyc)
      break;
  }

  return (n >= 26U) ? find_reply(n) : 0;
}

void S288_Process(void)
{
  if (!s288_inited)
    return;

  uint32_t now_ms = HAL_GetTick();
  uint32_t dt_ms = now_ms - last_step_ms;
  last_step_ms = now_ms;
  if (dt_ms == 0U)
    dt_ms = 1U;
  if (dt_ms > 50U)
    dt_ms = 50U;
  float dt_s = (float)dt_ms * 0.001f;

  uint32_t key = __get_PRIMASK();
  __disable_irq();
  if (req_disarm) {
    req_armed = 0U;
    req_disarm = 0U;
    boot_homing = 0U;
  }
  uint8_t armed = req_armed;
  int16_t tgt_deg = boot_homing ? S288_HOME_CMD_DEG : req_target_deg;
  __set_PRIMASK(key);

  if (boot_homing && boot_anchored && now_ms - boot_home_start_ms >= S288_BOOT_HOME_TIMEOUT_MS) {
    /* Hand off to active target instead of permanently locking out S288. */
    boot_homing = 0U;
    s288_fault.reason |= S288_FAULT_BOOT_TIMEOUT;
  }
  /* Mode 0 keeps polling. Re-arm ramps from the newly measured position. */
  uint8_t valid = S288_CheckFeedback(&g_s288_status, &s288_fault, now_ms, last_rx_ok);
  uint8_t active = (uint8_t)(armed && boot_anchored && valid && !fault_latched);
  float out_pos = 0.0f, out_tor = 0.0f, out_kp = 0.0f, out_kd = 0.0f;
  S288_ControllerStep(&s288_ctrl, active, tgt_deg, g_s288_status.fb_valid, last_rx_ok,
                      g_s288_status.fb_pos, dt_s, &out_pos, &out_tor, &out_kp, &out_kd);

  s288_cmd.id = S288_ID;
  s288_cmd.mode = active ? 1U : 0U;
  s288_cmd.timeout = active ? 1U : 0U;
  s288_cmd.outputTor = out_tor;
  s288_cmd.outputSpd = 0.0f;
  s288_cmd.outputPos = out_pos;
  s288_cmd.Kp = out_kp;
  s288_cmd.Kd = out_kd;

  S288Proto_Pack(&s288_cmd);

  if (exchange_once()) {
    uint32_t rx_ms = HAL_GetTick();
    last_rx_ok = 1U;
    if (!boot_anchored) {
      float home_rad = S288_AnchorHomeRad(s288_fbk.outputPos);
      S288_ControllerReset(&s288_ctrl, home_rad, s288_fbk.outputPos, tgt_deg);
      boot_anchored = 1U;
      boot_home_start_ms = rx_ms;
    }
    fault_latched = S288_UpdateFaultState(&s288_fault, s288_fbk.MError, s288_fbk.Temp, rx_ms);
    if (fault_latched) {
      s288_ctrl.int_tor = 0.0f;
    }
    if (boot_homing && active && !fault_latched && s288_fbk.mode == 1U &&
        s288_ctrl.cmd_pos_rad == s288_ctrl.home_pos_rad &&
        fabsf(s288_fbk.outputPos - s288_ctrl.home_pos_rad) <= S288_BOOT_HOME_POS_TOL_RAD &&
        fabsf(s288_fbk.outputSpd) <= S288_BOOT_HOME_SPEED_TOL_RAD_S) {
      boot_homing = 0U;
    }
    int16_t cdeg = S288_PositionCdeg(s288_ctrl.home_pos_rad, s288_fbk.outputPos);

    key = __get_PRIMASK();
    __disable_irq();
    ++g_s288_status.rx_ok;
    g_s288_status.fb_time_ms = rx_ms;
    g_s288_status.fb_valid = 1U;
    g_s288_status.fb_mode = s288_fbk.mode;
    g_s288_status.fb_temp = s288_fbk.Temp;
    g_s288_status.fb_sensor = s288_fbk.sensor;
    g_s288_status.fb_vol = s288_fbk.vol;
    g_s288_status.fb_merror = s288_fbk.MError;
    g_s288_status.fb_mwarn = s288_fbk.MWarn;
    g_s288_status.fb_pos = s288_fbk.outputPos;
    g_s288_status.fb_expos = s288_fbk.ExPos;
    g_s288_status.fb_spd = s288_fbk.outputSpd;
    g_s288_status.fb_tor = s288_fbk.outputTor;
    g_s288_status.boot_pos = s288_ctrl.home_pos_rad;
    g_s288_status.cmd_pos = s288_ctrl.cmd_pos_rad;
    g_s288_status.cmd_vel = s288_ctrl.cmd_vel_rad_s;
    g_s288_status.int_tor = s288_ctrl.int_tor;
    g_s288_status.servo_cdeg = cdeg;
    g_s288_status.boot_anchored = boot_anchored;
    g_s288_status.armed = (uint8_t)(active && !fault_latched);
    g_s288_status.fault_latched = fault_latched;
    g_s288_status.fault_reason = s288_fault.reason;
    g_s288_status.target_deg = tgt_deg;
    __set_PRIMASK(key);
  } else {
    last_rx_ok = 0U;
    ++g_s288_status.no_reply;
    g_s288_status.int_tor = s288_ctrl.int_tor;
    g_s288_status.target_deg = tgt_deg;
    g_s288_status.armed = active;
    g_s288_status.fault_latched = fault_latched;
    g_s288_status.fault_reason = s288_fault.reason;
  }
}

int16_t S288_GetServoCdeg(uint32_t now_ms)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  uint8_t valid = g_s288_status.fb_valid && g_s288_status.boot_anchored;
  uint32_t fb_ms = g_s288_status.fb_time_ms;
  int16_t cdeg = g_s288_status.servo_cdeg;
  __set_PRIMASK(key);

  if (!valid || (uint32_t)(now_ms - fb_ms) > S288_STALE_MS)
    return PROTO_SERVO_CDEG_UNKNOWN;
  return cdeg;
}

#endif /* S288_HOST_TEST */
