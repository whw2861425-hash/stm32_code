#include "s288_servo.h"
#include "s288_protocol.h"
#include "stm32_protocol.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef S288_TEST_EXPECT_ABS_HOME
#define S288_TEST_EXPECT_ABS_HOME 1
#endif
_Static_assert(S288_ABS_HOME_ENABLE == S288_TEST_EXPECT_ABS_HOME, "unexpected S288 home mode");

static int failed = 0;

static void check(int cond, const char *msg)
{
  if (!cond) {
    fprintf(stderr, "FAIL: %s\n", msg);
    ++failed;
  } else {
    printf("PASS: %s\n", msg);
  }
}

static int nearf(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

int main(void)
{
  const float deg2rad = S288_PI / 180.0f;

  /* 1. WrapPi and home selection across the 0/360 seam */
  check(nearf(S288_WrapPi(0.0f), 0.0f, 1e-5f), "wrap_pi(0)");
  check(nearf(S288_WrapPi(350.0f * deg2rad), -10.0f * deg2rad, 1e-4f), "wrap_pi(350 deg) == -10 deg");
  check(nearf(S288_WrapPi(-350.0f * deg2rad), 10.0f * deg2rad, 1e-4f), "wrap_pi(-350 deg) == +10 deg");
  check(nearf(S288_WrapPi(NAN), 0.0f, 1e-5f), "wrap_pi(NaN) == 0");

#if S288_ABS_HOME_ENABLE
  float next_turn_home = S288_HOME_RAD + 2.0f * S288_PI;
  check(nearf(S288_AnchorHomeRad(S288_HOME_RAD - 1.0f), S288_HOME_RAD, 1e-4f),
        "displaced boot feedback selects the fixed calibration");
  check(nearf(S288_AnchorHomeRad(next_turn_home - 0.25f), next_turn_home, 1e-4f),
        "multi-turn boot selects the nearest equivalent fixed calibration");
  check(nearf(S288_AnchorHomeRad(S288_HOME_RAD - 2.0f * S288_PI + 0.5f),
              S288_HOME_RAD - 2.0f * S288_PI, 1e-4f),
        "negative-turn boot selects the equivalent fixed calibration");
#else
  check(S288_AnchorHomeRad(-20.0f * deg2rad) == -20.0f * deg2rad &&
            S288_AnchorHomeRad(340.0f * deg2rad) == 340.0f * deg2rad &&
            S288_AnchorHomeRad(455.0f * deg2rad) == 455.0f * deg2rad,
        "power-on reference preserves negative and multi-turn positions");
#endif

  /* 2. Startup target and subsequent commands in the boot reference frame */
  S288ControlState st;
  float init_pos = S288_HOME_RAD + 2.0f * S288_PI - 20.0f * deg2rad;
  float home = S288_AnchorHomeRad(init_pos);
  S288_ControllerReset(&st, home, init_pos, S288_HOME_CMD_DEG);

  float out_pos = 0.0f, out_tor = 0.0f, out_kp = 0.0f, out_kd = 0.0f;
  float prev_pos = init_pos;
  int monotonic_ok = 1;
  int int_zero_during_slew = 1;
  for (int k = 0; k < 600; ++k) {
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 1U, st.cmd_pos_rad, 0.002f, &out_pos,
                        &out_tor, &out_kp, &out_kd);
    if (out_pos < prev_pos - 1e-5f || out_pos > home + 1e-4f)
      monotonic_ok = 0;
    if (fabsf(home - out_pos) > 0.001f && fabsf(out_tor) > 1e-6f)
      int_zero_during_slew = 0;
    prev_pos = out_pos;
  }
#if S288_ABS_HOME_ENABLE
  check(monotonic_ok && nearf(out_pos, home, 1e-4f),
        "boot auto-home ramps from the feedback position to the fixed calibration");
#else
  check(monotonic_ok && out_pos == init_pos && st.cmd_vel_rad_s == 0.0f && out_tor == 0.0f,
        "relative-home override holds the captured position without a position step");
#endif
  check(int_zero_during_slew, "integral stays zero during slew (integral separation)");
  check(nearf(out_kp, S288_KP, 1e-5f) && nearf(out_kd, S288_KD, 1e-5f),
        "active step outputs configured Kp/Kd");

  check(S288_PositionCdeg(home, home) == 0, "calibration position (150 deg) reports signed 0 deg");
  check(S288_PositionCdeg(home, NAN) == PROTO_SERVO_CDEG_UNKNOWN, "nonfinite position reports unknown");
  const int16_t targets[] = {300, 0, 150, 255};
  const int16_t expected_cdeg[] = {15000, -15000, 0, 10500};
  int targets_ok = 1;
  for (unsigned i = 0; i < sizeof targets / sizeof targets[0]; ++i) {
    for (int k = 0; k < 2600; ++k) {
      S288_ControllerStep(&st, 1U, targets[i], 1U, 1U, out_pos, 0.002f, &out_pos, &out_tor,
                          &out_kp, &out_kd);
    }
    float expected_rad =
        home + (float)S288_DIR_SIGN * (float)(targets[i] - S288_HOME_CMD_DEG) * deg2rad;
    if (!nearf(out_pos, expected_rad, 1e-4f) ||
        S288_PositionCdeg(home, out_pos) != expected_cdeg[i] ||
        st.home_pos_rad != home || st.cmd_vel_rad_s != 0.0f)
      targets_ok = 0;
  }
  check(targets_ok, "wire targets 300, 0, 150 and 255 reach and report signed +150, -150, 0 and +105 deg");

  /* Out-of-range targets clamp cleanly to [0, 300]. */
  for (int k = 0; k < 2600; ++k) {
    S288_ControllerStep(&st, 1U, -20, 1U, 1U, out_pos, 0.002f, &out_pos, &out_tor, &out_kp, &out_kd);
  }
  int clamp_ok = S288_PositionCdeg(home, out_pos) == -15000;
  for (int k = 0; k < 2600; ++k) {
    S288_ControllerStep(&st, 1U, 350, 1U, 1U, out_pos, 0.002f, &out_pos, &out_tor, &out_kp, &out_kd);
  }
  clamp_ok = clamp_ok && S288_PositionCdeg(home, out_pos) == 15000;
  check(clamp_ok, "out-of-range targets (-20, 350) clamp to 0 (-150 deg) and 300 (+150 deg)");

  float moved_pos = home + 25.0f * deg2rad;
  S288_ControllerStep(&st, 0U, S288_HOME_CMD_DEG, 1U, 1U, moved_pos, 0.002f, &out_pos, &out_tor,
                      &out_kp, &out_kd);
  for (int k = 0; k < 600; ++k) {
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 1U, out_pos, 0.002f, &out_pos, &out_tor,
                        &out_kp, &out_kd);
  }
  check(nearf(out_pos, home, 1e-4f) && st.home_pos_rad == home,
        "returning to 150 (0 deg) after disarm uses the fixed calibration");

  /* 3. Scheme A PID hold: eliminate steady-state error under constant 0.03 N*m load */
  S288_ControllerReset(&st, 0.0f, 0.0f, S288_HOME_CMD_DEG);
  float plant_pos = 0.0f;
  float plant_vel = 0.0f;
  const float load_tor = -0.03f; /* constant external disturbance torque */
  const float inertia = 0.0005f;
  const float damping = 0.02f;
  for (int k = 0; k < 1500; ++k) { /* 3.0 seconds at 500 Hz */
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 1U, plant_pos, 0.002f, &out_pos, &out_tor, &out_kp,
                        &out_kd);
    float motor_tor = out_tor + out_kp * (out_pos - plant_pos) - out_kd * plant_vel;
    float acc = (motor_tor + load_tor - damping * plant_vel) / inertia;
    plant_vel += acc * 0.002f;
    plant_pos += plant_vel * 0.002f;
  }
  check(fabsf(plant_pos) <= S288_I_DEADBAND_RAD + 1e-4f,
        "PID hold pulls disturbed plant error into <= 0.03 deg deadband");
  check(nearf(st.int_tor, -load_tor, 0.005f),
        "PID integrator matches steady disturbance torque (~+0.03 N*m)");

  /* Verify deadband suppresses hunting: inside deadband int_tor stays frozen */
  float held_tor = st.int_tor;
  for (int k = 0; k < 200; ++k) {
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 1U, 0.0002f, 0.002f, &out_pos, &out_tor, &out_kp,
                        &out_kd);
  }
  check(nearf(st.int_tor, held_tor, 1e-7f), "deadband freezes integrator without hunting");

  /* 4. Stale feedback does not wind up integrator */
  float before_stale = st.int_tor;
  for (int k = 0; k < 500; ++k) {
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 0U, -0.02f, 0.002f, &out_pos, &out_tor, &out_kp,
                        &out_kd);
  }
  check(nearf(st.int_tor, before_stale, 1e-7f), "stale feedback does not wind up integrator");

  /* 5. Anti-windup clamp under extreme sustained disturbance */
  for (int k = 0; k < 2000; ++k) {
    S288_ControllerStep(&st, 1U, S288_HOME_CMD_DEG, 1U, 1U, -0.03f, 0.002f, &out_pos, &out_tor, &out_kp,
                        &out_kd);
  }
  check(nearf(st.int_tor, S288_I_TOR_MAX, 1e-5f) && nearf(out_tor, S288_I_TOR_MAX, 1e-5f),
        "anti-windup clamps integral torque at +S288_I_TOR_MAX (0.08 N*m)");

  /* 6. Target change resets integrator */
  S288_ControllerStep(&st, 1U, 200, 1U, 1U, 0.0f, 0.002f, &out_pos, &out_tor, &out_kp, &out_kd);
  check(nearf(st.int_tor, 0.0f, 1e-7f) && nearf(out_tor, 0.0f, 1e-7f),
        "target change zeroes integrator");

  /* 7. Disarm resets integrator, velocity, Kp/Kd/tor and tracks feedback */
  S288_ControllerStep(&st, 0U, 200, 1U, 1U, 0.42f, 0.002f, &out_pos, &out_tor, &out_kp, &out_kd);
  check(nearf(out_tor, 0.0f, 1e-7f) && nearf(out_kp, 0.0f, 1e-7f) && nearf(out_kd, 0.0f, 1e-7f) &&
            nearf(out_pos, 0.42f, 1e-5f),
        "disarm zeroes torque/gains and tracks current position");

  /* 8. Thermal hysteresis and auto-recovery (no permanent lockout at normal operating temps) */
  S288FaultState fs;
  S288_FaultReset(&fs);
  check(S288_UpdateFaultState(&fs, 0U, 71, 100U) == 0U &&
            S288_UpdateFaultState(&fs, 0U, S288_MAX_TEMP_C, 200U) == 0U,
        "normal 71..82 C operating temperature does not latch fault");
  /* Single-sample spike > MAX_TEMP does not trip; 5 consecutive samples trip */
  check(S288_UpdateFaultState(&fs, 0U, S288_MAX_TEMP_C + 1, 210U) == 0U &&
            S288_UpdateFaultState(&fs, 0U, S288_MAX_TEMP_C, 212U) == 0U,
        "single-sample overtemp glitch is debounced");
  for (uint32_t k = 0U; k < 5U; ++k)
    S288_UpdateFaultState(&fs, 0U, S288_MAX_TEMP_C + 1, 300U + 2U * k);
  check(fs.latched == 1U && (fs.reason & S288_FAULT_OVERTEMP) != 0U,
        "sustained overtemp (>82 C) latches fault");
  /* Inside hysteresis band (> RECOVER_TEMP) stays latched */
  check(S288_UpdateFaultState(&fs, 0U, S288_RECOVER_TEMP_C + 1, 1000U) == 1U &&
            S288_UpdateFaultState(&fs, 0U, S288_RECOVER_TEMP_C + 1, 2000U) == 1U,
        "temperature inside hysteresis band stays latched");
  /* Below RECOVER_TEMP recovers after S288_FAULT_RECOVER_MS */
  for (uint32_t i = 0; i < S288_FAULT_RECOVER_MS; i += 2U)
    S288_UpdateFaultState(&fs, 0U, S288_RECOVER_TEMP_C, 3000U + i);
  check(fs.latched &&
            S288_UpdateFaultState(&fs, 0U, S288_RECOVER_TEMP_C, 3000U + S288_FAULT_RECOVER_MS - 1U) == 1U &&
            S288_UpdateFaultState(&fs, 0U, S288_RECOVER_TEMP_C, 3000U + S288_FAULT_RECOVER_MS) == 0U,
        "overtemp auto-recovers after continuous cooldown below hysteresis limit");
  /* Transient MError trips immediately and recovers once cleared; persistent MError stays latched */
  check(S288_UpdateFaultState(&fs, 1U, 60, 4000U) == 1U && (fs.reason & S288_FAULT_MERROR) != 0U &&
            S288_UpdateFaultState(&fs, 1U, 60, 5000U) == 1U,
        "persistent hardware MError stays latched");
  check(S288_UpdateFaultState(&fs, 0U, 60, 6000U) == 1U &&
            S288_UpdateFaultState(&fs, 0U, 60, 7000U) == 1U,
        "a second healthy reply after a one-second gap cannot clear MError");
  S288Status status = {0};
  status.fb_valid = 1U;
  status.fb_time_ms = 7000U;
  check(S288_CheckFeedback(&status, &fs, 7002U, 0U) && !fs.recovering,
        "one dropped reply interrupts cooldown without disarming");
  for (uint32_t i = 0; i < S288_FAULT_RECOVER_MS; i += 2U)
    S288_UpdateFaultState(&fs, 0U, 60, 7004U + i);
  check(fs.latched && !S288_UpdateFaultState(&fs, 0U, 60, 7004U + S288_FAULT_RECOVER_MS),
        "cleared transient MError auto-recovers after cooldown");

  status.fb_time_ms = UINT32_MAX - 50U;
  uint32_t end = status.fb_time_ms + S288_STALE_MS;
  check(S288_CheckFeedback(&status, &fs, end, 0U) &&
            !S288_CheckFeedback(&status, &fs, end + 1U, 0U),
        "feedback expires across tick wrap");
  S288ControlState lost = {0};
  float lp, lt, lk, ld;
  S288_ControllerReset(&lost, 0, 0, 150);
  lost.prev_armed = 1;
  lost.int_tor = 0.05f;
  lost.cmd_vel_rad_s = 1.0f;
  S288_ControllerStep(&lost, status.fb_valid, 240, 0, 0, 0, .002f, &lp, &lt, &lk, &ld);
  check(!lk && !ld && !lt && !lost.cmd_vel_rad_s && !lost.prev_armed,
        "stale feedback disables gains and clears motion and torque");
  S288_ControllerStep(&lost, 1, 240, 1, 1, -0.5f, .002f, &lp, &lt, &lk, &ld);
  check(lk > 0 && fabsf(lp + 0.5f) < .0001f, "resume from measured position");

  if (failed) {
    fprintf(stderr, "S288 HOST TEST FAILED (%d failures)\n", failed);
    return 1;
  }
  printf("ALL S288 HOST TESTS PASSED\n");
  return 0;
}
