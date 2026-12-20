"""Offline checks of the single configuration entry and CubeMX recovery path."""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def run(*args):
    result = subprocess.run(args, cwd=ROOT, capture_output=True, text=True,
                            encoding="utf-8", errors="replace")
    if result.returncode:
        raise AssertionError(result.stdout + result.stderr)
    return result.stdout


class AppConfigTests(unittest.TestCase):
    def test_parameter_definitions_have_one_owner(self):
        config = (ROOT / "Core/Inc/app_config.h").read_text(encoding="utf-8")
        names = set(re.findall(r"(?m)^#define\s+(\w+)", config)) - {"APP_CONFIG_H"}
        for file in (ROOT / "Core").rglob("*"):
            if file.suffix not in (".c", ".h") or file.name == "app_config.h":
                continue
            definitions = set(re.findall(r"(?m)^#define\s+(\w+)", file.read_text(encoding="utf-8-sig")))
            self.assertFalse(names & definitions, f"Duplicate parameter in {file}: {names & definitions}")

    def test_editing_config_reaches_control_and_odometry(self):
        # Change the file itself in a private copy, as a user does when tuning.
        # Verify measured count->speed and count->pose behavior, not just macros.
        with tempfile.TemporaryDirectory(prefix="tb6612_config_") as temp:
            folder = Path(temp)
            shutil.copytree(ROOT / "Core", folder / "Core")
            header = folder / "Core/Inc/app_config.h"
            text = header.read_text(encoding="utf-8")
            for name, value in {
                "MOTOR_DEFAULT_KP": "321.0f", "MOTOR_DEFAULT_KI": "123.0f",
                "MOTOR_DEFAULT_SLEW_RPM_S": "456.0f", "MOTOR_DEFAULT_OUTPUT_LIMIT": "600",
                "MOTOR_COUNTS_PER_REV": "6000.0f", "MOTOR_WHEEL_DIAMETER_M": "0.1f",
                "CHASSIS_WHEELBASE_M": "0.3f", "CHASSIS_TRACK_WIDTH_M": "0.4f",
            }.items():
                text, count = re.subn(r"(?m)^(#define\s+" + name + r"\s+)\S+", r"\g<1>" + value, text)
                self.assertEqual(count, 1, name)
            header.write_text(text, encoding="utf-8")
            probe = folder / "probe.c"
            probe.write_text(r'''
#include "motor_feedback.h"
#include "chassis_command.h"
#include <assert.h>
MotorResult Motor_SetTargetsMPS(const float wheels[4]) { (void)wheels; return MOTOR_OK; }
int main(void) {
  uint16_t counts[4] = {0};
  MotorControl control;
  MotorControl_Init(&control, counts);
  assert(control.config[0].kp == 321.0f && control.config[3].ki == 123.0f);
  assert(control.config[2].slew_rpm_s == 456.0f && control.config[1].output_limit == 600);
  counts[1] = (uint16_t)(6 * MOTOR_ENCODER_SIGN_B);
  MotorControl_Tick(&control, counts);
  assert(fabsf(control.feedback.motor[1].raw_rpm - 60.0f) < 0.001f);
  assert(fabsf(control.feedback.motor[1].raw_mps - 0.314159265f) < 0.00001f);
  MotorSnapshot snapshot = {0};
  ChassisOdometry odom;
  Chassis_OdometryInit(&odom);
  assert(Chassis_OdometryReset(&odom, &snapshot, 0, 0, 0) == CHASSIS_OK);
  snapshot.time_ms = 10;
  for (unsigned i = 0; i < 4; ++i) snapshot.motor[i].total_count = 6000;
  assert(Chassis_OdometryUpdate(&odom, &snapshot) == CHASSIS_OK);
  assert(fabs(odom.pose.x_m - 0.314159265) < 0.00001 && fabs(odom.pose.y_m) < 1e-8);
  snapshot.time_ms = 20;
  snapshot.motor[0].total_count -= 600;
  snapshot.motor[1].total_count -= 600;
  snapshot.motor[2].total_count += 600;
  snapshot.motor[3].total_count += 600;
  assert(Chassis_OdometryUpdate(&odom, &snapshot) == CHASSIS_OK);
  assert(fabs(odom.pose.yaw_rad - 0.0314159265 / 0.35) < 0.00001);
  assert(MotorFeedback_IsStopped(&snapshot, 0.5f));
  snapshot.motor[0].control_rpm = NAN;
  assert(!MotorFeedback_IsStopped(&snapshot, 0.5f));
  snapshot.motor[0].control_rpm = 0.6f;
  assert(!MotorFeedback_IsStopped(&snapshot, 0.5f));
  assert(MotorFeedback_IsStopped(&snapshot, 3.0f));
  return 0;
}
''', encoding="utf-8")
            executable = folder / "probe.exe"
            run("gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-I" + str(folder / "Core/Inc"), str(probe),
                *(str(folder / "Core/Src" / (name + ".c")) for name in
                  ("motor_control", "motor_pi", "chassis_command")), "-lm", "-o", str(executable))
            run(str(executable))

    def test_regeneration_restores_parameters_and_is_idempotent(self):
        with tempfile.TemporaryDirectory(prefix="tb6612_regen_") as temp:
            folder = Path(temp)
            shutil.copytree(ROOT / "Core", folder / "Core")
            (folder / "MDK-ARM").mkdir()
            shutil.copy2(ROOT / "MDK-ARM/TB6612.uvprojx", folder / "MDK-ARM")
            # Mimic CubeMX dropping application-specific block names.
            for name in ("tim.c", "usart.c"):
                path = folder / "Core/Src" / name
                text = re.sub(r"[ \t]*/\* USER CODE BEGIN \w+_AppConfig \*/.*?/\* USER CODE END \w+_AppConfig \*/\n?",
                              "", path.read_text(encoding="utf-8"), flags=re.S)
                path.write_text(text, encoding="utf-8")
            run(sys.executable, str(ROOT / "tools/integrate_freertos.py"), str(folder))
            files = list((folder / "Core").rglob("*.c")) + list((folder / "Core").rglob("*.h"))
            before = {p: p.read_bytes() for p in files}
            run(sys.executable, str(ROOT / "tools/integrate_freertos.py"), str(folder))
            self.assertEqual(before, {p: p.read_bytes() for p in files})
            tim = (folder / "Core/Src/tim.c").read_text(encoding="utf-8")
            uart = (folder / "Core/Src/usart.c").read_text(encoding="utf-8")
            for num, init_kind, period in ((5, "PWM", "MOTOR_PWM_PERIOD"),
                    (6, "Base", "MOTOR_CONTROL_TIMER_PERIOD"),
                    (12, "PWM", "GRIPPER_FRAME_US - 1U"), (2, "Base", "SERVO_FRAME_US - 1U")):
                self.assertRegex(tim, rf"htim{num}.Init.Period = {re.escape(period)};\s*/\* USER CODE END TIM{num}_AppConfig \*/\s*if \(HAL_TIM_{init_kind}_Init")
            for num, baud in ((1, "UART1_BAUDRATE"), (2, "UART2_BAUDRATE"), (3, "IMU_BAUDRATE")):
                self.assertIn(f"huart{num}.Init.BaudRate = {baud};", uart)
            config = (folder / "Core/Inc/FreeRTOSConfig.h").read_text(encoding="utf-8")
            self.assertIn("((size_t)APP_RTOS_HEAP_BYTES)", config)


if __name__ == "__main__":
    unittest.main(verbosity=2)
