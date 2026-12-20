$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
  & (Join-Path $PSScriptRoot 'check_project.ps1')
  & python (Join-Path $PSScriptRoot 'test_app_config.py')
  if ($LASTEXITCODE -ne 0) { throw 'Central configuration checks failed' }
  & python (Join-Path $PSScriptRoot 'test_link_diagnosis.py')
  if ($LASTEXITCODE -ne 0) { throw 'Communication diagnosis checks failed' }
  & python (Join-Path $PSScriptRoot 'test_pc_navigation.py')
  if ($LASTEXITCODE -ne 0) { throw 'PC waypoint navigation checks failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -Itests/gpio -ICore/Inc tests/test_schematic_gpio.c Core/Src/gpio.c -o tests/test_schematic_gpio.exe
  if ($LASTEXITCODE -ne 0) { throw 'Schematic GPIO compilation failed' }
  & ./tests/test_schematic_gpio.exe
  if ($LASTEXITCODE -ne 0) { throw 'Schematic GPIO tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -ICore/Inc -Itests tests/test_uart_rx_dma.c Core/Src/control_uart_rx.c -o tests/test_uart_rx_dma.exe
  if ($LASTEXITCODE -ne 0) { throw 'RX DMA compilation failed' }
  & ./tests/test_uart_rx_dma.exe | Tee-Object -FilePath tests/uart_rx_dma_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'RX DMA tests failed' }
  foreach ($port in 1,2) {
    $selection = $port - 1
    & gcc -std=c11 -O2 -Wall -Wextra -Werror "-DIMU_UART_PINMAP=$selection" "-DEXPECTED_PORT=$port" -ICore/Inc tests/test_imu_pinmap.c -o "tests/test_imu_pinmap_$port.exe"
    if ($LASTEXITCODE -ne 0) { throw 'IMU pinmap compilation failed' }
    & "./tests/test_imu_pinmap_$port.exe"
    if ($LASTEXITCODE -ne 0) { throw 'IMU pinmap test failed' }
  }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DSERVO_HOST_TEST -ICore/Inc -Itests tests/test_servo.c Core/Src/servo.c -o tests/test_servo.exe
  if ($LASTEXITCODE -ne 0) { throw 'Servo compilation failed' }
  & ./tests/test_servo.exe | Tee-Object -FilePath tests/servo_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Servo tests failed' }
  foreach ($boot in @('GRIPPER_CLOSE_US,GIMBAL_DOWN_US,ARM_UP_US', '1420U,1510U,1620U')) {
    $grip, $gimbal, $arm = $boot.Split(',')
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -DSERVO_HOST_TEST "-DGRIPPER_BOOT_US=$grip" "-DGIMBAL_BOOT_US=$gimbal" "-DARM_BOOT_US=$arm" -ICore/Inc -Itests tests/test_servo.c Core/Src/servo.c -o tests/test_servo_boot.exe
    if ($LASTEXITCODE -ne 0) { throw "Servo boot compilation failed ($boot)" }
    & ./tests/test_servo_boot.exe
    if ($LASTEXITCODE -ne 0) { throw "Servo boot tests failed ($boot)" }
  }
  # Override all state pulses to catch swapped/unused compile-time configuration.
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DSERVO_HOST_TEST -DGRIPPER_OPEN_US=1410U -DGRIPPER_CLOSE_US=1580U -DGIMBAL_UP_US=1800U -DGIMBAL_DOWN_US=1900U -DARM_UP_US=1750U -DARM_DOWN_US=1250U -ICore/Inc -Itests tests/test_servo.c Core/Src/servo.c -o tests/test_servo_config.exe
  if ($LASTEXITCODE -ne 0) { throw 'Servo configuration compilation failed' }
  & ./tests/test_servo_config.exe | Tee-Object -FilePath tests/servo_config_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Servo configuration tests failed' }
  # Equal pulses must still preserve the explicit OPEN/CLOSE and UP/DOWN states.
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DSERVO_HOST_TEST -DGRIPPER_OPEN_US=1500U -DGRIPPER_CLOSE_US=1500U -DGIMBAL_UP_US=1500U -DGIMBAL_DOWN_US=1500U -DARM_UP_US=1500U -DARM_DOWN_US=1500U -ICore/Inc -Itests tests/test_servo.c Core/Src/servo.c -o tests/test_servo_equal.exe
  if ($LASTEXITCODE -ne 0) { throw 'Equal-pulse servo compilation failed' }
  & ./tests/test_servo_equal.exe | Tee-Object -FilePath tests/servo_equal_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Equal-pulse servo tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DMOTOR_HOST_TEST -DMOTOR_PERIOD_MS=10U '-DMOTOR_LOW_SPEED_KI_MULTIPLIER=1.0f' '-DMOTOR_LAUNCH_PERMILLE=0U' -ICore/Inc -Itests -Itests/fixtures tests/test_motor.c tests/fixtures/factory_pi_reference.c Core/Src/motor_pi.c Core/Src/motor_control.c Core/Src/motor_encoder.c Core/Src/motor_output.c Core/Src/motor_driver.c Core/Src/motor_tuning_example.c Core/Src/chassis_command.c Core/Src/chassis_serial.c -lm -o tests/test_motor.exe
  if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed' }
  & ./tests/test_motor.exe | Tee-Object -FilePath tests/results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Motor tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_serial.c tests/stub_imu_callbacks.c Core/Src/control_uart.c Core/Src/control_uart_rx.c Core/Src/debug_uart.c Core/Src/vofa.c Core/Src/motor_telemetry.c -lm -o tests/test_serial.exe
  if ($LASTEXITCODE -ne 0) { throw 'Serial compilation failed' }
  & ./tests/test_serial.exe | Tee-Object -FilePath tests/serial_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Serial tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_stm32_protocol.c Core/Src/stm32_protocol.c -o tests/test_stm32_protocol.exe
  if ($LASTEXITCODE -ne 0) { throw 'Protocol compilation failed' }
  & ./tests/test_stm32_protocol.exe
  if ($LASTEXITCODE -ne 0) { throw 'Protocol tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_rpi_link.c Core/Src/rpi_link.c Core/Src/stm32_protocol.c Core/Src/chassis_command.c -lm -o tests/test_rpi_link.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi link compilation failed' }
  & ./tests/test_rpi_link.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi link tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DRPI_ACTUATORS_ENABLE=0 -ICore/Inc -Itests tests/test_rpi_link.c Core/Src/rpi_link.c Core/Src/stm32_protocol.c Core/Src/chassis_command.c -lm -o tests/test_rpi_disabled.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi actuator-disabled compilation failed' }
  & ./tests/test_rpi_disabled.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi actuator-disabled tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DRPI_LATERAL_HOLD_ENABLE=1 -ICore/Inc -Itests tests/test_rpi_link.c Core/Src/rpi_link.c Core/Src/stm32_protocol.c Core/Src/chassis_command.c -lm -o tests/test_rpi_heading_hold.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi heading-hold compilation failed' }
  & ./tests/test_rpi_heading_hold.exe
  if ($LASTEXITCODE -ne 0) { throw 'Pi heading-hold tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_dual_uart.c tests/stub_imu_callbacks.c Core/Src/control_uart.c Core/Src/control_uart_rx.c Core/Src/debug_uart.c -o tests/test_dual_uart.exe
  if ($LASTEXITCODE -ne 0) { throw 'Dual UART compilation failed' }
  & ./tests/test_dual_uart.exe
  if ($LASTEXITCODE -ne 0) { throw 'Dual UART tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_ms901m.c Core/Src/ms901m.c -lm -o tests/test_ms901m.exe
  if ($LASTEXITCODE -ne 0) { throw 'MS901M parser compilation failed' }
  & ./tests/test_ms901m.exe
  if ($LASTEXITCODE -ne 0) { throw 'MS901M parser tests failed' }
  foreach ($sign in 1,-1) {
    $mountExe = "tests/test_imu_mount_$sign.exe"
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -DIMU_MOUNT_UP_AXIS=1 "-DIMU_YAW_SIGN=$sign" -ICore/Inc tests/test_imu_mount.c Core/Src/fused_odometry.c -lm -o $mountExe
    if ($LASTEXITCODE -ne 0) { throw 'IMU mounting compilation failed' }
    & "./$mountExe"
    if ($LASTEXITCODE -ne 0) { throw 'IMU mounting test failed' }
  }

  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DIMU_ENABLE=1 -DIMU_MOUNT_UP_AXIS=3 -ICore/Inc tests/test_fused_odometry.c Core/Src/fused_odometry.c -lm -o tests/test_fused_odometry.exe
  if ($LASTEXITCODE -ne 0) { throw 'Fusion compilation failed' }
  & ./tests/test_fused_odometry.exe
  if ($LASTEXITCODE -ne 0) { throw 'Fusion tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DIMU_ENABLE=1 -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_imu_uart.c Core/Src/control_uart.c Core/Src/control_uart_rx.c Core/Src/debug_uart.c Core/Src/imu_uart.c Core/Src/ms901m.c -lm -o tests/test_imu_uart.exe
  if ($LASTEXITCODE -ne 0) { throw 'IMU UART compilation failed' }
  & ./tests/test_imu_uart.exe
  if ($LASTEXITCODE -ne 0) { throw 'IMU UART tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DIMU_ENABLE=0 -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_wheel_only.c Core/Src/fused_odometry.c Core/Src/imu_uart.c Core/Src/ms901m.c -lm -o tests/test_wheel_only.exe
  if ($LASTEXITCODE -ne 0) { throw 'Wheel-only compilation failed' }
  & ./tests/test_wheel_only.exe
  if ($LASTEXITCODE -ne 0) { throw 'Wheel-only tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DUART_HOST_TEST -DUART1_RX_DMA_ENABLE=0 -ICore/Inc -Itests tests/test_mileage_log.c Core/Src/mileage_log.c -o tests/test_mileage_log.exe
  if ($LASTEXITCODE -ne 0) { throw 'Mileage log compilation failed' }
  & ./tests/test_mileage_log.exe
  if ($LASTEXITCODE -ne 0) { throw 'Mileage log tests failed' }
  # The former 10ms build above retains extracted factory traces as a regression
  # baseline. These executables exercise the ACTUAL 1ms production settings.
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_motor_1khz.c Core/Src/motor_control.c Core/Src/motor_pi.c -lm -o tests/test_motor_1khz.exe
  if ($LASTEXITCODE -ne 0) { throw '1kHz compilation failed' }
  & ./tests/test_motor_1khz.exe | Tee-Object -FilePath tests/1khz_results.txt
  if ($LASTEXITCODE -ne 0) { throw '1kHz tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_chassis.c Core/Src/chassis_command.c -lm -o tests/test_chassis.exe
  if ($LASTEXITCODE -ne 0) { throw 'Chassis compilation failed' }
  & ./tests/test_chassis.exe | Tee-Object -FilePath tests/chassis_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Chassis tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DCHASSIS_TEST_HOOKS -ICore/Inc tests/test_chassis.c Core/Src/chassis_command.c -lm -o tests/test_chassis_hooks.exe
  if ($LASTEXITCODE -ne 0) { throw 'Chassis hook compilation failed' }
  & ./tests/test_chassis_hooks.exe | Tee-Object -FilePath tests/chassis_hook_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Chassis hook tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_chassis_serial.c Core/Src/chassis_command.c Core/Src/chassis_serial.c -lm -o tests/test_chassis_serial.exe
  if ($LASTEXITCODE -ne 0) { throw 'Command protocol compilation failed' }
  & ./tests/test_chassis_serial.exe | Tee-Object -FilePath tests/command_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Command protocol tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DCHASSIS_TEST_HOOKS -ICore/Inc tests/test_chassis_serial_hooks.c Core/Src/chassis_command.c Core/Src/chassis_serial.c -lm -o tests/test_chassis_serial_hooks.exe
  if ($LASTEXITCODE -ne 0) { throw 'Command extension compilation failed' }
  & ./tests/test_chassis_serial_hooks.exe | Tee-Object -FilePath tests/command_hook_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Command extension tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DS288_HOST_TEST -ICore/Inc tests/test_s288_servo.c Core/Src/s288_servo.c -lm -o tests/test_s288_servo.exe
  if ($LASTEXITCODE -ne 0) { throw 'S288 servo compilation failed' }
  & ./tests/test_s288_servo.exe
  if ($LASTEXITCODE -ne 0) { throw 'S288 servo tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -DRTOS_HOST_TEST -DMOTOR_HOST_TEST -DIMU_MOUNT_UP_AXIS=3 -DUART2_DEBUG_ENABLE=1 -Itests/rtos -ICore/Inc -Itests tests/test_rtos.c Core/Src/fused_odometry.c Core/Src/app_rtos.c Core/Src/motor_control.c Core/Src/motor_pi.c Core/Src/motor_driver.c Core/Src/motor_output.c Core/Src/motor_encoder.c Core/Src/motor_tuning_example.c Core/Src/chassis_command.c Core/Src/chassis_serial.c -lm -o tests/test_rtos.exe
  if ($LASTEXITCODE -ne 0) { throw 'RTOS hardware simulation compilation failed' }
  & ./tests/test_rtos.exe | Tee-Object -FilePath tests/rtos_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'RTOS hardware simulation tests failed' }
  & gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/test_motor_response.c Core/Src/motor_control.c Core/Src/motor_pi.c -lm -o tests/test_motor_response.exe
  if ($LASTEXITCODE -ne 0) { throw 'Response model compilation failed' }
  & ./tests/test_motor_response.exe | Tee-Object -FilePath tests/response_results.txt
  if ($LASTEXITCODE -ne 0) { throw 'Response model checks failed' }
  # Keep archived equivalence comparisons in the original gain mode.
  foreach ($period in 1,2,10) {
    $executable = "tests/test_motor_equivalence_${period}ms.exe"
    & gcc -std=c11 -O2 -Wall -Wextra -Werror "-DMOTOR_PERIOD_MS=${period}U" '-DMOTOR_LOW_SPEED_KI_MULTIPLIER=1.0f' '-DMOTOR_LAUNCH_PERMILLE=0U' -ICore/Inc tests/test_motor_equivalence.c tests/fixtures/motor_control_reference.c Core/Src/motor_control.c Core/Src/motor_pi.c -lm -o $executable
    if ($LASTEXITCODE -ne 0) { throw "Equivalence compilation failed: ${period}ms" }
    & "./$executable" | Tee-Object -FilePath "tests/equivalence_${period}ms_results.txt"
    if ($LASTEXITCODE -ne 0) { throw "Control equivalence failed: ${period}ms" }
  }
} finally { Pop-Location }

