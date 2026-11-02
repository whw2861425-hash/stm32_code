/* Offline response estimates using the real control code and an approximate
   plant. These checks are not hardware, load, or RTOS timing validation. */
#include "motor_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(MOTOR_PERIOD_MS == 1, "Response simulation uses production 1ms settings");
enum { SIM_MS = 6000, DELAY_CAPACITY = 128 };
typedef struct { double gain, tau, friction; unsigned delay_ms; } Plant;
typedef struct { float kp, ki, slew; } Parameters;
typedef struct { double t5, t2, overshoot; int peak_pwm; } Metrics;

static Metrics simulate(unsigned channel, float target, Parameters p, Plant plant)
{
  MotorControl c;
  uint16_t counts[MOTOR_COUNT] = {0};
  int16_t history[DELAY_CAPACITY] = {0};
  double speed = 0, position = 0, peak = 0;
  unsigned last5 = 0, last2 = 0;
  int peak_pwm = 0;
  const double decay = exp(-.001 / plant.tau);
  const int target_sign = target > 0 ? 1 : -1;
  assert(plant.delay_ms < DELAY_CAPACITY);
  MotorControl_Init(&c, counts);
  MotorConfig config = c.config[channel];
  config.kp = p.kp; config.ki = p.ki; config.slew_rpm_s = p.slew;
  assert(MotorControl_Configure(&c, (uint8_t)channel, &config) == MOTOR_OK);
  assert(MotorControl_SetTarget(&c, (uint8_t)channel, target) == MOTOR_OK);
  for (unsigned ms = 1; ms <= SIM_MS; ++ms) {
    if (ms % 100U == 0U) assert(MotorControl_KeepAlive(&c) == MOTOR_OK);
    MotorControl_Tick(&c, counts);
    assert(!c.feedback.faults);
    int duty = c.feedback.motor[channel].pwm_permille;
    assert(abs(duty) <= config.output_limit);
    if (abs(duty) > peak_pwm) peak_pwm = abs(duty);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i)
      if (i != channel) assert(c.feedback.motor[i].pwm_permille == 0);
    history[ms % DELAY_CAPACITY] = (int16_t)duty;
    int applied = ms > plant.delay_ms ?
        history[(ms - plant.delay_ms) % DELAY_CAPACITY] : 0;
    double equilibrium = fmax(0, fabs(plant.gain * applied) - plant.friction);
    if (applied < 0) equilibrium = -equilibrium;
    double next = decay * speed + (1 - decay) * equilibrium;
    position += (speed + next) * .5 * (.001 * MOTOR_COUNTS_PER_REV / 60.0);
    speed = next;
    counts[channel] = (uint16_t)(llround(position) * config.encoder_sign);
    // Sample the same display estimate as historical 50Hz VOFA comparison.
    if (ms % 20U == 0U) {
      double displayed = c.feedback.motor[channel].filtered_rpm;
      if (fabs(displayed - target) > fabs(target) * .05) last5 = ms;
      if (fabs(displayed - target) > fabs(target) * .02) last2 = ms;
      if (target_sign * displayed > peak) peak = target_sign * displayed;
    }
  }
  Metrics m = {last5 < SIM_MS - 500U ? (last5 + 20U) * .001 : INFINITY,
               last2 < SIM_MS - 500U ? (last2 + 20U) * .001 : INFINITY,
               fmax(0, peak / fabs(target) - 1) * 100, peak_pwm};
  return m;
}

static void sweep(Plant plant, float kp)
{
  const float slopes[] = {390, 600, 780};
  const float integrals[] = {370, 450, 550};
  const float targets[] = {60, 300, 390};
  puts("kp,ki_10ms,slew_rpm_s,target_rpm,estimated_t5_s,estimated_t2_s,estimated_overshoot_pct,peak_pwm_permille");
  for (unsigned s = 0; s < 3; ++s)
    for (unsigned k = 0; k < 3; ++k)
      for (unsigned t = 0; t < 3; ++t) {
        Parameters p = {kp, integrals[k], slopes[s]};
        Metrics m = simulate(3, targets[t], p, plant);
        printf("%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%.3f,%d\n",
               p.kp, p.ki, p.slew, targets[t], m.t5, m.t2, m.overshoot, m.peak_pwm);
      }
}

static void study(void)
{
  const float gains[] = {370, 700, 1000};
  const float integrals[] = {370, 450};
  const float slopes[] = {600, 780};
  const float targets[] = {60, 300, 390};
  const Parameters baseline = {370, 370, 390};
  puts("kp,ki_10ms,slew_rpm_s,worst_t2_regression_s,worst_overshoot_pct,mean_highspeed_t2_gain_s");
  for (unsigned k = 0; k < 3; ++k)
    for (unsigned i = 0; i < 2; ++i)
      for (unsigned s = 0; s < 2; ++s) {
        Parameters p = {gains[k], integrals[i], slopes[s]};
        double regression = -INFINITY, overshoot = 0, improvement = 0;
        for (unsigned g = 0; g < 3; ++g)
          for (unsigned t = 0; t < 3; ++t)
            for (unsigned d = 0; d < 3; ++d)
              for (unsigned target = 0; target < 3; ++target) {
                Plant plant = {(double[]){.40, .461202026, .52}[g], (double[]){.02, .06, .12}[t],
                                4.281052642, (unsigned[]){0, 15, 30}[d]};
                Metrics old = simulate(3, targets[target], baseline, plant);
                Metrics now = simulate(3, targets[target], p, plant);
                regression = fmax(regression, now.t2 - old.t2);
                overshoot = fmax(overshoot, now.overshoot);
                if (target) improvement += old.t2 - now.t2;
              }
        printf("%.0f,%.0f,%.0f,%.2f,%.3f,%.3f\n", p.kp, p.ki, p.slew,
               regression, overshoot, improvement / 54);
      }
}

int main(int argc, char **argv)
{
  if (argc == 2 && strcmp(argv[1], "--study") == 0) {
    study();
    return 0;
  }
  if ((argc == 6 || argc == 7) && strcmp(argv[1], "--sweep") == 0) {
    Plant fitted = {strtod(argv[2], NULL), strtod(argv[3], NULL),
                    strtod(argv[4], NULL), (unsigned)strtoul(argv[5], NULL, 10)};
    sweep(fitted, argc == 7 ? strtof(argv[6], NULL) : 370);
    return 0;
  }
  const Parameters baseline = {370, 370, 390};
  const Parameters selected = {MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI,
                               MOTOR_DEFAULT_SLEW_RPM_S};
  // Include slower and weaker approximate plants, encoder quantization,
  // installed feedback signs, both directions and every channel.
  const double gains[] = {.40, .461202026, .52};
  const double taus[] = {.02, .06, .12};
  const unsigned delays[] = {0, 15, 30};
  const float targets[] = {60, -60, 300, -300, 390, -390};
  unsigned cases = 0, high_cases = 0;
  double min_improvement = INFINITY, worst_overshoot = 0, high_improvement = 0;
  for (unsigned g = 0; g < 3; ++g)
    for (unsigned t = 0; t < 3; ++t)
      for (unsigned d = 0; d < 3; ++d)
        for (unsigned axis = 0; axis < MOTOR_COUNT; ++axis)
          for (unsigned target = 0; target < 6; ++target) {
            Plant plant = {gains[g], taus[t], 4.281052642, delays[d]};
            Metrics old = simulate(axis, targets[target], baseline, plant);
            Metrics now = simulate(axis, targets[target], selected, plant);
            // Allow one 50Hz observation interval in the worst slow-model
            // case. Require an actual average gain at high speed below.
            if (!(now.t2 <= old.t2 + .020001) || now.overshoot >= 5)
              fprintf(stderr, "Response comparison: gain=%.3f tau=%.3f delay=%ums channel=%u target=%.0f old_t2=%.2f new_t2=%.2f overshoot=%.3f%%\n",
                      plant.gain, plant.tau, plant.delay_ms, axis, targets[target],
                      old.t2, now.t2, now.overshoot);
            assert(isfinite(old.t2) && isfinite(now.t2));
            if (!(now.t2 <= old.t2 + .020001) || now.overshoot >= 5) return 1;
            if (old.t2 - now.t2 < min_improvement) min_improvement = old.t2 - now.t2;
            if (now.overshoot > worst_overshoot) worst_overshoot = now.overshoot;
            if (fabsf(targets[target]) >= 300) {
              high_improvement += old.t2 - now.t2;
              ++high_cases;
            }
            ++cases;
          }
  printf("RESPONSE PASS 01 %u approximate plant cases: worst 2%% settling regression <=20ms, overshoot <5%%, valid signs and PWM limits\n", cases);
  if (high_improvement / high_cases <= .2) return 1;
  printf("RESPONSE PASS 02 mean high-speed 2%% settling gain >0.20s across the model grid\n");
  printf("ESTIMATE ONLY mean high-speed gain %.3fs; worst regression %.2fs; worst overshoot %.3f%%; hardware unverified\n",
         high_improvement / high_cases, fmax(0, -min_improvement), worst_overshoot);
  Plant fitted = {.461202026, .020122449, 4.281052642, 15};
  Metrics old = simulate(3, 390, baseline, fitted);
  Metrics now = simulate(3, 390, selected, fitted);
  printf("ESTIMATE ONLY 390RPM baseline: 5%%=%.2fs 2%%=%.2fs; selected: 5%%=%.2fs 2%%=%.2fs\n",
         old.t5, old.t2, now.t5, now.t2);
  return 0;
}
