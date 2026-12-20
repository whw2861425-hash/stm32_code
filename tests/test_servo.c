#include "servo.h"
#include <assert.h>
#include <stdio.h>

static TIM_TypeDef regs12, regs2;
TIM_HandleTypeDef htim12 = {&regs12, {199U, 3002U}};
TIM_HandleTypeDef htim2 = {&regs2, {199U, 19999U}};
static uint32_t tick;
static unsigned starts, errors;
static int fail_output = -1;
uint32_t HAL_GetTick(void) { return tick; }
void Error_Handler(void) { ++errors; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  unsigned output = starts % SERVO_COUNT;
  const uint32_t channels[] = {TIM_CHANNEL_1, TIM_CHANNEL_3, TIM_CHANNEL_4};
  assert(timer == (output == 0U ? &htim12 : &htim2));
  assert(regs12.CCR1 == 0U && regs2.CCR3 == 0U && regs2.CCR4 == 0U);
  assert(channel == channels[output]);
  ++starts;
  return (int)output == fail_output ? HAL_ERROR : HAL_OK;
}
static void pulse(uint8_t channel, uint16_t expected)
{
  assert(g_servo_applied_us[channel] == expected);
  assert(g_servo_request_us[channel] == expected);
  uint32_t actual = channel == 0U ? regs12.CCR1 :
                    channel == 1U ? regs2.CCR3 : regs2.CCR4;
  assert(actual == expected);
  assert(regs12.CCR2 == 0U);
}
static void process(uint32_t now) { tick = now; Servo_Process(); }

static void check_boot(void)
{
  pulse(0, GRIPPER_BOOT_US);
  pulse(1, GIMBAL_BOOT_US);
  pulse(SERVO_ARM, ARM_BOOT_US);
  assert(g_gripper_state == (GRIPPER_BOOT_US == GRIPPER_OPEN_US ? GRIPPER_OPEN :
                             GRIPPER_BOOT_US == GRIPPER_CLOSE_US ? GRIPPER_CLOSE : 0));
  assert(g_gimbal_state == (GIMBAL_BOOT_US == GIMBAL_UP_US ? GIMBAL_UP :
                            GIMBAL_BOOT_US == GIMBAL_DOWN_US ? GIMBAL_DOWN : 0));
  assert(g_arm_state == (ARM_BOOT_US == ARM_DOWN_US ? ARM_DOWN :
                         ARM_BOOT_US == ARM_UP_US ? ARM_UP : 0));
}

int main(void)
{
  Servo_Init();
  assert(SERVO_COUNT == 3U && starts == 3U && errors == 0U && g_servo_invalid_requests == 0U);
  check_boot();
  process(100);
  check_boot();
  puts("SERVO PASS 01 boot applies all configured positions");
  Servo_StopAll();

  const uint16_t angles[] = {0, 45, 90, 135, 180};
  const uint16_t pulses[] = {500, 1000, 1500, 2000, 2500};
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) {
    for (unsigned i = 0; i < sizeof angles / sizeof angles[0]; ++i) {
      assert(Servo_SetAngle(ch, angles[i]) == HAL_OK);
      pulse(ch, pulses[i]);
    }
    uint16_t previous = 0U;
    for (uint16_t angle = 0; angle <= 180U; ++angle) {
      assert(Servo_SetAngle(ch, angle) == HAL_OK);
      assert(g_servo_applied_us[ch] >= previous);
      assert(g_servo_applied_us[ch] >= 500U && g_servo_applied_us[ch] <= 2500U);
      previous = g_servo_applied_us[ch];
    }
  }
  puts("SERVO PASS 02 all three reference angle tables and monotonic full travel");

  assert(Servo_SetPulseUs(SERVO_ANALOG, 1434U) == HAL_OK);
  assert(Servo_SetPulseUs(SERVO_DIGITAL, 1876U) == HAL_OK);
  assert(Servo_SetPulseUs(SERVO_THIRD, 1678U) == HAL_OK);
  const uint16_t bad[] = {1, 499, 2501, 65535};
  unsigned rejected = g_servo_invalid_requests;
  for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch)
      assert(Servo_SetPulseUs(ch, bad[i]) == HAL_ERROR);
  assert(Servo_SetPulseUs(SERVO_COUNT, 1500) == HAL_ERROR);
  assert(Servo_SetAngle(255, 90) == HAL_ERROR);
  assert(Servo_SetAngle(0, 181) == HAL_ERROR);
  assert(Servo_SetAngle(1, 65535) == HAL_ERROR);
  assert(g_servo_invalid_requests == rejected + 4U * SERVO_COUNT + 4U);
  pulse(0, 1434); pulse(1, 1876); pulse(2, 1678);
  const uint16_t manual[] = {500, 625, 1399, 1601, 2500, 1434};
  for (unsigned i = 0; i < sizeof manual / sizeof manual[0]; ++i) {
    g_servo_request_us[SERVO_GRIPPER] = manual[i];
    process(100);
    pulse(0, manual[i]); pulse(1, 1876); pulse(2, 1678);
  }
  for (unsigned us = 499; us <= 2501; us += 2002) {
    assert(Servo_SetPulseUs(SERVO_GRIPPER, us) == HAL_ERROR);
    g_servo_request_us[0] = us;
    process(100);
    pulse(0, 1434);
  }
  puts("SERVO PASS 03 invalid IDs/angles/pulses rejected without changing any output");

  assert(Servo_Stop(SERVO_ANALOG) == HAL_OK);
  pulse(0, 0); pulse(1, 1876); pulse(2, 1678);
  Servo_StopAll();
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) pulse(ch, 0);
  assert(Servo_Stop(SERVO_COUNT) == HAL_ERROR);
  puts("SERVO PASS 04 independent disable, stop all, invalid stop");

  assert(Servo_MoveToAngle(0, 90, 1000) == HAL_ERROR);
  assert(Servo_MoveToAngle(SERVO_THIRD, 90, 1000) == HAL_ERROR);
  assert(Servo_MoveToAngle(0, 90, 0) == HAL_OK); pulse(0, 1500);
  assert(Servo_MoveToAngle(SERVO_COUNT, 90, 1000) == HAL_ERROR);
  assert(Servo_MoveToAngle(0, 181, 1000) == HAL_ERROR);
  assert(Servo_MoveToAngle(0, 180, 60001) == HAL_ERROR);
  assert(Servo_MoveToAngle(0, 180, UINT32_MAX) == HAL_ERROR);
  pulse(0, 1500);
  puts("SERVO PASS 05 timed moves require a starting pulse; immediate and input validation");

  assert(Servo_SetAngle(0, 0) == HAL_OK);
  assert(Servo_SetAngle(1, 180) == HAL_OK);
  assert(Servo_SetAngle(SERVO_THIRD, 90) == HAL_OK);
  tick = 100;
  assert(Servo_MoveToAngle(0, 180, 1000) == HAL_OK);
  assert(Servo_MoveToAngle(1, 0, 2000) == HAL_OK);
  assert(Servo_MoveToAngle(SERVO_THIRD, 0, 500) == HAL_OK);
  process(100); pulse(0, 500); pulse(1, 2500); pulse(2, 1500);
  process(350); pulse(0, 1000); pulse(1, 2250); pulse(2, 1000);
  process(600); pulse(0, 1500); pulse(1, 2000); pulse(2, 500);
  assert(!g_servo_moving[SERVO_THIRD]);
  process(1100); pulse(0, 2500); pulse(1, 1500); pulse(2, 500);
  assert(!g_servo_moving[0] && g_servo_moving[1]);
  process(2100); pulse(0, 2500); pulse(1, 500); pulse(2, 500);
  assert(!g_servo_moving[1]);
  puts("SERVO PASS 06 three concurrent moves on two timers, independent direction/duration/completion");

  tick = 3000;
  assert(Servo_MoveToAngle(0, 0, 1000) == HAL_OK);
  process(3250); pulse(0, 2000);
  assert(Servo_MoveToAngle(0, 180, 500) == HAL_OK);
  process(3500); pulse(0, 2250);
  process(3750); pulse(0, 2500);
  assert(!g_servo_moving[0]);
  assert(Servo_MoveToAngle(0, 180, 100) == HAL_OK);
  assert(!g_servo_moving[0]);
  puts("SERVO PASS 07 retarget from current command and same-target no-op");

  tick = UINT32_MAX - 49U;
  assert(Servo_MoveToAngle(0, 0, 100) == HAL_OK);
  process(0); pulse(0, 1500);
  process(50); pulse(0, 500);
  assert(!g_servo_moving[0]);
  puts("SERVO PASS 08 HAL tick wrap-around interpolation and completion");

  tick = 100;
  assert(Servo_MoveToAngle(0, 180, 60000) == HAL_OK);
  process(30100); pulse(0, 1500);
  process(60101); pulse(0, 2500);
  assert(!g_servo_moving[0]);
  puts("SERVO PASS 09 maximum duration and missed service interval finish at target");

  tick = 70000;
  assert(Servo_MoveToAngle(0, 0, 1000) == HAL_OK);
  g_servo_request_us[0] = 1434;
  process(70200); pulse(0, 1434);
  assert(!g_servo_moving[0]);
  assert(Servo_MoveToAngle(SERVO_THIRD, 180, 1000) == HAL_OK);
  g_servo_request_us[SERVO_THIRD] = 1600;
  process(70300); pulse(SERVO_THIRD, 1600);
  assert(!g_servo_moving[SERVO_THIRD]);
  g_servo_request_us[1] = 1;
  g_servo_request_us[SERVO_THIRD] = 2501;
  rejected = g_servo_invalid_requests;
  process(70400); pulse(1, 500); pulse(SERVO_THIRD, 1600);
  assert(g_servo_invalid_requests == rejected + 2U);
  g_servo_request_us[0] = 0;
  process(70600); pulse(0, 0);
  puts("SERVO PASS 10 debugger pulse/disable overrides and invalid mailbox rejection");

  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) {
    assert(Servo_SetAngle(ch, 90) == HAL_OK);
    assert(Servo_MoveToAngle(ch, ch == 1U ? 0U : 180U, 1000) == HAL_OK);
  }
  Servo_StopAll(); process(80000);
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) {
    pulse(ch, 0); assert(!g_servo_moving[ch]);
  }
  Servo_Init(); assert(g_servo_invalid_requests == 0);
  check_boot();
  Servo_StopAll();
  puts("SERVO PASS 11 stop cancels motion; successful reinitialization reapplies all boot positions");

  htim12.Init.Prescaler = 200;
  unsigned previous_starts = starts;
  Servo_Init(); assert(errors == 1U && starts == previous_starts);
  htim12.Init.Prescaler = 199; htim12.Init.Period = 9999;
  Servo_Init(); assert(errors == 2U && starts == previous_starts);
  htim12.Init.Period = 3002; htim2.Init.Prescaler = 200;
  Servo_Init(); assert(errors == 3U && starts == previous_starts);
  htim2.Init.Prescaler = 199; htim2.Init.Period = 9999;
  Servo_Init(); assert(errors == 4U && starts == previous_starts);
  htim2.Init.Period = 19999; fail_output = 1;
  Servo_Init(); assert(errors == 5U && starts == previous_starts + 2U);
  puts("SERVO PASS 12 both timers validated before any start; PWM start failure enters error handler");
  fail_output = -1; starts = 0; errors = 0;
  Servo_Init();
  assert(g_gripper_request == 0 && g_gimbal_request == 0 && errors == 0);
  Servo_StopAll();
  assert(Servo_SetPulseUs(SERVO_THIRD, 1700) == HAL_OK);
  assert(Servo_SetGripperState(GRIPPER_OPEN) == HAL_OK);
  pulse(0, GRIPPER_OPEN_US); pulse(1, 0); pulse(2, 1700);
  assert(Servo_SetGripperState(GRIPPER_CLOSE) == HAL_OK);
  pulse(0, GRIPPER_CLOSE_US); pulse(1, 0); pulse(2, 1700);
  assert(Servo_SetGimbalState(GIMBAL_UP) == HAL_OK);
  pulse(0, GRIPPER_CLOSE_US); pulse(1, GIMBAL_UP_US); pulse(2, 1700);
  assert(Servo_SetGimbalState(GIMBAL_DOWN) == HAL_OK);
  pulse(0, GRIPPER_CLOSE_US); pulse(1, GIMBAL_DOWN_US); pulse(2, 1700);
  puts("SERVO PASS 13 four configured state pulses route only to PB14/PB15");

  g_servo_request_us[0] = 1434; /* State command wins in the same service tick. */
  g_gripper_request = GRIPPER_OPEN;
  g_gimbal_request = GIMBAL_UP;
  process(81000);
  pulse(0, GRIPPER_OPEN_US); pulse(1, GIMBAL_UP_US); pulse(2, 1700);
  assert(g_gripper_request == 0 && g_gimbal_request == 0);
  g_servo_request_us[0] = 1434;
  g_servo_request_us[1] = 1765;
  process(81010); process(81020);
  pulse(0, 1434); pulse(1, 1765); pulse(2, 1700);
  puts("SERVO PASS 14 state mailboxes are one-shot; later raw pulse edits remain effective");

  rejected = g_servo_invalid_requests;
  assert(Servo_SetGripperState((GripperState)0) == HAL_ERROR);
  assert(Servo_SetGimbalState((GimbalState)3) == HAL_ERROR);
  g_gripper_request = 256;
  g_gimbal_request = UINT32_MAX;
  process(81100);
  assert(g_servo_invalid_requests == rejected + 4U);
  assert(g_gripper_request == 0 && g_gimbal_request == 0);
  pulse(0, 1434); pulse(1, 1765); pulse(2, 1700);
  puts("SERVO PASS 15 invalid named states are rejected once without changing outputs");

  tick = 81200;
  assert(Servo_MoveToAngle(0, 180, 1000) == HAL_OK);
  assert(Servo_MoveToAngle(1, 0, 1000) == HAL_OK);
  g_gripper_request = GRIPPER_CLOSE;
  g_gimbal_request = GIMBAL_DOWN;
  process(81300); process(83000);
  pulse(0, GRIPPER_CLOSE_US); pulse(1, GIMBAL_DOWN_US); pulse(2, 1700);
  assert(!g_servo_moving[0] && !g_servo_moving[1]);
  Servo_StopAll();
  g_gripper_request = GRIPPER_CLOSE; g_gimbal_request = GIMBAL_DOWN;
  process(83010);
  pulse(0, GRIPPER_CLOSE_US); pulse(1, GIMBAL_DOWN_US); pulse(2, 0);
  puts("SERVO PASS 16 named states cancel ramps and can repeat after stop");

  g_gripper_request = GRIPPER_OPEN; g_gimbal_request = GIMBAL_UP;
  assert(Servo_Stop(SERVO_ANALOG) == HAL_OK);
  assert(g_gripper_request == 0 && g_gimbal_request == GIMBAL_UP);
  process(83100); pulse(0, 0); pulse(1, GIMBAL_UP_US);
  g_gripper_request = GRIPPER_OPEN; g_gimbal_request = GIMBAL_DOWN;
  Servo_StopAll(); process(83110);
  for (uint8_t ch = 0; ch < SERVO_COUNT; ++ch) pulse(ch, 0);
  assert(g_gripper_request == 0 && g_gimbal_request == 0);
  assert(Servo_SetAngle(SERVO_THIRD, 90U) == HAL_OK);
  g_gripper_request = GRIPPER_CLOSE; g_gimbal_request = GIMBAL_DOWN;
  Servo_Init(); process(83200);
  check_boot();
  assert(g_gripper_request == 0 && g_gimbal_request == 0 && errors == 0);
  puts("SERVO PASS 17 reinitialization discards pending requests and restores all boot positions");
  Servo_StopAll();
  assert(!g_gripper_state && !g_gimbal_state);
  assert(Servo_SetGripperState(GRIPPER_OPEN)==HAL_OK && g_gripper_state==GRIPPER_OPEN);
  assert(Servo_SetGripperState(GRIPPER_CLOSE)==HAL_OK && g_gripper_state==GRIPPER_CLOSE);
  assert(Servo_SetGimbalState(GIMBAL_UP)==HAL_OK && g_gimbal_state==GIMBAL_UP);
  assert(Servo_SetGimbalState(GIMBAL_DOWN)==HAL_OK && g_gimbal_state==GIMBAL_DOWN);
  process(83210);assert(g_gripper_state==GRIPPER_CLOSE && g_gimbal_state==GIMBAL_DOWN);
  assert(Servo_SetGripperState((GripperState)99)==HAL_ERROR && g_gripper_state==GRIPPER_CLOSE);
  assert(Servo_SetPulseUs(0,1434)==HAL_OK && !g_gripper_state);
  assert(Servo_SetPulseUs(1,1765)==HAL_OK && !g_gimbal_state);
  g_gripper_request=GRIPPER_OPEN;g_gimbal_request=GIMBAL_UP;process(83220);
  assert(g_gripper_state==GRIPPER_OPEN && g_gimbal_state==GIMBAL_UP);
  assert(Servo_MoveToAngle(0,180,1000)==HAL_OK && !g_gripper_state);
  Servo_StopAll();assert(!g_gripper_state && !g_gimbal_state);
  puts("SERVO PASS 18 software state follows named/raw/debug output, invalid commands preserve state, ramp/stop clears it");
  g_arm_request = ARM_UP;
  Servo_Init();
  check_boot();
  process(84000);
  assert(g_arm_request == 0);
  check_boot();
  g_servo_request_us[SERVO_ARM] = 1434;
  g_arm_request = ARM_UP;
  process(84002);
  assert(!g_arm_request && g_arm_state == ARM_UP);
  pulse(SERVO_ARM, ARM_UP_US);
  pulse(0, GRIPPER_BOOT_US); pulse(1, GIMBAL_BOOT_US);
  assert(Servo_SetArmState(ARM_DOWN) == HAL_OK && g_arm_state == ARM_DOWN);
  rejected = g_servo_invalid_requests;
  g_arm_request = 257U;
  process(84004);
  assert(!g_arm_request && g_servo_invalid_requests == rejected + 1 && g_arm_state == ARM_DOWN);
  assert(Servo_SetArmState((ArmState)3) == HAL_ERROR);
  pulse(SERVO_ARM, ARM_DOWN_US);
  assert(Servo_MoveToAngle(SERVO_ARM, ARM_DOWN_US == 500U ? 180U : 0U, 500) == HAL_OK);
  assert(g_servo_moving[SERVO_ARM] && !g_arm_state);
  g_arm_request = ARM_DOWN;
  process(84006);
  assert(!g_servo_moving[SERVO_ARM] && g_arm_state == ARM_DOWN);
  pulse(SERVO_ARM, ARM_DOWN_US);
  assert(Servo_SetArmState(ARM_UP) == HAL_OK && g_arm_state == ARM_UP);
  pulse(SERVO_ARM, ARM_UP_US);
  g_arm_request = ARM_DOWN;
  assert(Servo_Stop(SERVO_ARM) == HAL_OK);
  process(84007);
  assert(!g_arm_request && !g_arm_state);
  pulse(SERVO_ARM, 0);
  g_arm_request = ARM_UP;
  Servo_StopAll();
  process(84008);
  assert(!g_arm_state && !g_arm_request);
  pulse(SERVO_ARM, 0);
  puts("SERVO PASS 19 arm boot, independent presets, priority, invalid command, ramp and stop");
  puts("ALL SERVO TESTS PASSED (19 groups)");
  return 0;
}
