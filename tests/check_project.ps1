param([string]$ProjectRoot = (Split-Path $PSScriptRoot -Parent))
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $ProjectRoot).Path
$ioc = Get-Content (Join-Path $root 'TB6612.ioc') -Raw
$tim = Get-Content (Join-Path $root 'Core/Src/tim.c') -Raw
$header = Get-Content (Join-Path $root 'Core/Inc/tim.h') -Raw
$main = Get-Content (Join-Path $root 'Core/Src/main.c') -Raw
$irq = Get-Content (Join-Path $root 'Core/Src/stm32h7xx_it.c') -Raw
$driver = Get-Content (Join-Path $root 'Core/Src/motor_driver.c') -Raw
[xml]$project = Get-Content (Join-Path $root 'MDK-ARM/TB6612.uvprojx') -Raw
$includePaths = (@($project.SelectNodes('//IncludePath') | ForEach-Object { $_.InnerText })) -join ';'

function Require-Match([string]$content, [string]$pattern, [string]$reason) {
  if ($content -notmatch $pattern) { throw "Project integration check failed: $reason" }
}

Require-Match $ioc '(?m)^Mcu\.IP\d+=TIM6\r?$' 'TIM6 must be enabled in the .ioc'
Require-Match $ioc '(?m)^TIM6\.Prescaler=199\r?$' 'TIM6 prescaler must be 199'
Require-Match $ioc '(?m)^TIM6\.Period=999\r?$' 'TIM6 period must be 999 for 1 ms'
Require-Match $ioc '(?m)^RCC\.APB1Freq_Value=100000000\r?$' 'These timer parameters require the current 100 MHz APB1 clock'
Require-Match $ioc '(?m)^NVIC\.TIM6_DAC_IRQn=true\\:5\\:0\\:' 'TIM6 interrupt must be enabled at priority 5'
Require-Match $header 'extern\s+TIM_HandleTypeDef\s+htim6\s*;' 'tim.h must declare htim6'
Require-Match $tim '(?m)^TIM_HandleTypeDef\s+htim6\s*;' 'tim.c must define htim6'
Require-Match $tim 'htim6\.Init\.Prescaler\s*=\s*199\s*;' 'TIM6 hardware prescaler'
Require-Match $tim 'htim6\.Init\.Period\s*=\s*999\s*;' 'TIM6 hardware period'
Require-Match (Get-Content (Join-Path $root 'Core/Inc/app_config.h') -Raw) '(?m)^#define MOTOR_PERIOD_MS 1U\r?$' 'Control calculations must use the same 1 ms as TIM6'
foreach ($timerConfig in @(@(5,'MOTOR_PWM_PERIOD','PWM'), @(6,'MOTOR_CONTROL_TIMER_PERIOD','Base'), @(12,'GRIPPER_FRAME_US - 1U','PWM'), @(2,'SERVO_FRAME_US - 1U','Base'))) {
  $timerNumber,$periodMacro,$initKind = $timerConfig
  $escapedPeriod = [regex]::Escape($periodMacro)
  Require-Match $tim "htim$timerNumber\.Init\.Period = $escapedPeriod;\s*/\* USER CODE END TIM${timerNumber}_AppConfig \*/\s*if \(HAL_TIM_${initKind}_Init" "TIM$timerNumber must apply central parameters before HAL initialization"
}
Require-Match $tim '__HAL_RCC_TIM6_CLK_ENABLE\s*\(' 'TIM6 clock must be enabled'
Require-Match $tim 'HAL_NVIC_EnableIRQ\s*\(\s*TIM6_DAC_IRQn\s*\)' 'TIM6 NVIC must be enabled'
Require-Match $main 'MX_TIM6_Init\s*\(\s*\)\s*;[\s\S]*Motor_Init\s*\(\s*\)\s*;' 'TIM6 must be initialized before Motor_Init'
if ([regex]::Matches($irq, 'void\s+TIM6_DAC_IRQHandler\s*\(').Count -ne 1) {
  throw 'Project integration check failed: exactly one TIM6 interrupt handler is required'
}
Require-Match $irq 'HAL_TIM_IRQHandler\s*\(\s*&htim6\s*\)' 'TIM6 handler must dispatch to HAL'


Require-Match ($includePaths.Replace('\','/')) '(?:^|;)\.\./Core/Inc(?:;|$)' 'Keil must retain the standard Core header include path'
if (-not (Test-Path -LiteralPath (Join-Path $root 'Core/Inc/motor_tuning_example.h'))) {
  throw 'Project integration check failed: tuning header must be in Core/Inc'
}
Require-Match ((@($project.SelectNodes('//FilePath') | ForEach-Object { $_.InnerText })) -join ';') '\.\./Core/Src/motor_tuning_example\.c(?:;|$)' 'Tuning source must be registered from Core/Src'
foreach ($n in 1,3,4,8) {
  Require-Match $ioc "(?m)^TIM$n\.EncoderMode=TIM_ENCODERMODE_TI1\r?`$" "TIM$n must retain 2x encoder counting"
  $body = [regex]::Match($tim, "void\s+MX_TIM${n}_Init\s*\(void\)[\s\S]*?/\* USER CODE END TIM${n}_Init 2 \*/").Value
  Require-Match $body 'sConfig\.EncoderMode\s*=\s*TIM_ENCODERMODE_TI1' "TIM$n generated encoder counting mode"
  Require-Match $tim "htim$n\.Init\.Period\s*=\s*65535\s*;" "TIM$n must retain 16-bit counting"
}
$files = @($project.Project.Targets.Target.Groups.Group.Files.File.FileName)
foreach ($name in 'motor_pi','motor_control','motor_encoder','motor_output','motor_driver','servo','s288_protocol','s288_servo','control_uart','control_uart_rx','debug_uart','stm32_protocol','rpi_link','ms901m','imu_uart','fused_odometry','mileage_log','voltage_monitor','motor_tuning_example','vofa','motor_telemetry','app_rtos','chassis_command','chassis_serial') {
  if (@($files | Where-Object { $_ -eq "$name.c" }).Count -ne 1) {
    throw "Project integration check failed: $name.c must appear exactly once in the Keil project"
  }
}
Require-Match $main 'MotorTelemetry_Init\s*\(\s*\)\s*;' 'Telemetry must initialize its scheduler'
Require-Match $main 'S288_RecoverUartClockMux\s*\(\s*\)\s*;' 'STM32H7 soft-reset UART clock mux recovery must run before MX_USART3_UART_Init'
Require-Match $main 'S288_Init\s*\(\s*\)\s*;' 'S288 initialization must be wired in main.c'
$s288Source = Get-Content (Join-Path $root 'Core/Src/s288_servo.c') -Raw
Require-Match $s288Source '#define\s+S288_PORT\s+UART5\b' 'S288 must use UART5'
Require-Match $s288Source '#define\s+S288_GPIO\s+GPIOB\b' 'S288 must use GPIOB'
Require-Match $s288Source '#define\s+S288_PIN\s+GPIO_PIN_13\b' 'S288 must use PB13'
Require-Match $s288Source 'GPIO_AF14_UART5\b' 'PB13 must use AF14 for UART5'
Require-Match $s288Source '__HAL_RCC_UART5_CLK_ENABLE\s*\(\s*\)' 'UART5 clock must be enabled before register access'
Require-Match $s288Source 'USART2->BRR\s*=' 'USART2 BRR must be re-synced after switching USART234578 to PLL2Q'
Require-Match $s288Source 'USART3->BRR\s*=' 'USART3 BRR must be re-synced after switching USART234578 to PLL2Q'
Require-Match $main 'S288_Init\s*\(\s*\)\s*;[\s\S]*UART2_StartReceive\s*\(\s*\)' 'S288 clock switch must precede UART2 RX start'
if ($ioc -match '(?m)^PB13\.') { throw 'PB13 is reserved for S288 UART5; do not assign a conflicting signal in CubeMX' }

Require-Match $irq 'HAL_UART_IRQHandler\s*\(\s*&huart1\s*\)' 'USART1 must dispatch its RX/TX interrupt'
Require-Match $ioc '(?m)^USART1\.BaudRate=921600\r?$' 'Raspberry Pi binary port must use 921600 baud'
Require-Match $ioc '(?m)^USART2\.BaudRate=115200\r?$' 'Independent debug port must use 115200 baud'
Require-Match $ioc '(?m)^PD5\.Signal=USART2_TX\r?$' 'Debug TX on PD5'
Require-Match $ioc '(?m)^PD6\.Signal=USART2_RX\r?$' 'Debug RX on PD6'
Require-Match $ioc '(?m)^USART3\.BaudRate=115200\r?$' 'MS901M fixed module baud'
Require-Match $ioc '(?m)^PC10\.Signal=USART3_TX\r?$' 'MS901M IOC default TX PC10'
Require-Match $ioc '(?m)^PC11\.Signal=USART3_RX\r?$' 'MS901M IOC default RX PC11'

$mainHeader = Get-Content (Join-Path $root 'Core/Inc/main.h') -Raw
$gpioSource = Get-Content (Join-Path $root 'Core/Src/gpio.c') -Raw
foreach ($entry in @(@('PE3','K1',3,'GPIOE'), @('PC5','K2',5,'GPIOC'))) {
  $pad,$label,$bit,$port = $entry
  foreach ($setting in @('Signal=GPIO_Input', "GPIO_Label=$label", 'GPIO_PuPd=GPIO_PULLUP')) {
    Require-Match $ioc "(?m)^$pad\.$setting\r?`$" "$label $setting"
  }
  Require-Match $mainHeader "#define\s+${label}_Pin\s+GPIO_PIN_$bit\b" "$label pin"
  Require-Match $mainHeader "#define\s+${label}_GPIO_Port\s+$port\b" "$label port"
}
foreach ($entry in @(@('PB2','DIP_SW1',2,'GPIOB'), @('PE8','DIP_SW2',8,'GPIOE'), @('PE10','DIP_SW3',10,'GPIOE'), @('PE12','DIP_SW4',12,'GPIOE'))) {
  $pad,$label,$bit,$port = $entry
  Require-Match $ioc "(?m)^$pad\.Signal=GPIO_Input\r?`$" "$label input mode matches schematic"
  Require-Match $ioc "(?m)^$pad\.GPIO_Label=$label\r?`$" "$label IOC label matches schematic"
  Require-Match $ioc "(?m)^$pad\.GPIO_PuPd=GPIO_NOPULL\r?`$" "$label uses the external pull-up"
  Require-Match $mainHeader "#define\s+${label}_Pin\s+GPIO_PIN_$bit\b" "$label physical pin matches schematic"
  Require-Match $mainHeader "#define\s+${label}_GPIO_Port\s+$port\b" "$label GPIO port matches schematic"
}
Require-Match $ioc '(?m)^PE14\.GPIO_Label=MAGNET_CTRL\r?$' 'PE14 is the Q1 gate control'
Require-Match $ioc '(?m)^PE14\.Signal=GPIO_Output\r?$' 'PE14 Q1 gate output enabled'
Require-Match $ioc '(?m)^PE14\.PinState=GPIO_PIN_RESET\r?$' 'Q1 gate starts low'
Require-Match $mainHeader '#define\s+MAGNET_CTRL_Pin\s+GPIO_PIN_14\b' 'Q1 control pin matches schematic'
Require-Match $gpioSource 'HAL_GPIO_WritePin\(MAGNET_CTRL_GPIO_Port, MAGNET_CTRL_Pin, GPIO_PIN_RESET\)' 'Q1 gate must be preloaded low'
Require-Match $gpioSource 'GPIO_ReadDipSwitches\s*\(void\)' 'DIP input reader is available'
$uartSource = Get-Content (Join-Path $root 'Core/Src/usart.c') -Raw
foreach ($role in 'TX','RX') {
  Require-Match $mainHeader "#define\s+IMU_${role}_Pin\s+IMU_UART_${role}_PIN\b" "MS901M $role configurable pin macro"
  Require-Match $mainHeader "#define\s+IMU_${role}_GPIO_Port\s+IMU_UART_GPIO_PORT\b" "MS901M $role configurable GPIO port"
}
$appConfig = Get-Content (Join-Path $root 'Core/Inc/app_config.h') -Raw
$imuConfig = (Get-Content (Join-Path $root 'Core/Inc/imu_uart_config.h') -Raw) + $appConfig
Require-Match $mainHeader '#include "imu_uart_config.h"' 'Main header must load pinmap selection'
Require-Match $imuConfig '#ifndef IMU_UART_PINMAP' 'Compiler must be able to override MS901M pinmap'
Require-Match $imuConfig '#ifndef IMU_ENABLE' 'IMU enable must be compiler-overridable'
Require-Match $main 'IMU_ENABLE\s*&&\s*IMUUART_StartReceive' 'IMU receive startup must honor the enable switch'
Require-Match $imuConfig '#elif IMU_UART_PINMAP == IMU_UART_PC10_PC11' 'PC10/PC11 alternate supported'
$imuMsp = [regex]::Match($uartSource, 'else if\(uartHandle->Instance==USART3\)[\s\S]*?/\* USER CODE END USART3_MspInit 1 \*/').Value
Require-Match $imuMsp 'IMU_UART_GPIO_CLK_ENABLE\s*\(' 'MS901M selected GPIO clock enabled'
Require-Match $imuMsp 'HAL_GPIO_Init\(IMU_TX_GPIO_Port,\s*&GPIO_InitStruct\)' 'MS901M selected GPIO initialized'
Require-Match $imuMsp 'GPIO_AF7_USART3' 'MS901M USART3 alternate function 7'
Require-Match $uartSource 'HAL_GPIO_DeInit\(IMU_TX_GPIO_Port,\s*IMU_TX_Pin\|IMU_RX_Pin\)' 'MS901M deinit uses selected port'
Require-Match $ioc '(?m)^PD8\.GPIO_Label=MOTOR_CIN1\r?$' 'PD8 remains motor C direction'
Require-Match $ioc '(?m)^PD9\.GPIO_Label=MOTOR_CIN2\r?$' 'PD9 remains motor C direction'
Require-Match $irq 'HAL_UART_IRQHandler\s*\(\s*&huart3\s*\)' 'MS901M UART IRQ dispatch'
Require-Match $main 'IMUUART_StartReceive\s*\(' 'MS901M receiver starts before scheduler'
Require-Match $ioc '(?m)^Dma\.USART2_TX\.1\.Instance=DMA1_Stream1\r?$' 'Separate debug DMA stream'
Require-Match $irq 'HAL_UART_IRQHandler\s*\(\s*&huart2\s*\)' 'USART3 RX/TX interrupt dispatch'
Require-Match $irq 'HAL_DMA_IRQHandler\s*\(\s*&hdma_usart2_tx\s*\)' 'Debug DMA interrupt dispatch'
Require-Match $ioc '(?m)^ProjectManager\.StackSize=0x1000\r?$' 'IOC must reserve 4 KiB stack for telemetry and nested interrupts'
Require-Match (Get-Content (Join-Path $root 'MDK-ARM/startup_stm32h743xx.s') -Raw) 'Stack_Size\s+EQU\s+0x1000\b' 'Keil startup stack must agree with IOC'
$rtos = Get-Content (Join-Path $root 'Core/Src/app_rtos.c') -Raw
Require-Match $rtos 'HAL_TIM_Base_Start_IT\s*\(\s*&htim6\s*\)' 'RTOS control task must start TIM6'
Require-Match $rtos 'Motor_Process\s*\(\s*\)\s*;\s*MotorTuningExample_Process\s*\(\s*\)\s*;' 'Service task must retain both debugger/test clients'
Require-Match $main 'osKernelInitialize\s*\(\s*\)' 'Main must initialize CMSIS-RTOS2'
Require-Match $main 'MX_FREERTOS_Init\s*\(\s*\)' 'Main must initialize RTOS objects'
Require-Match $main 'osKernelStart\s*\(\s*\)' 'Main must start CMSIS-RTOS2'
Require-Match (Get-Content (Join-Path $root 'Core/Src/freertos.c') -Raw) 'AppRTOS_Init\s*\(\s*\)' 'CubeMX init must create four-axis tasks'
Require-Match $ioc '(?m)^NVIC.TimeBase=TIM7_IRQn\r?$' 'HAL tick must use TIM7'
Require-Match $irq 'HAL_TIM_IRQHandler\s*\(\s*&htim7\s*\)' 'HAL timebase IRQ must be connected'
Require-Match $main 'Motor_ControlTimerISR\s*\(' 'TIM6 callback must dispatch control sampling'
Require-Match $ioc '(?m)^VP_FREERTOS_VS_CMSIS_V2.Mode=CMSIS_V2\r?$' 'FreeRTOS must be enabled in CubeMX'
if ($irq -match 'void\s+(SVC_Handler|PendSV_Handler|SysTick_Handler)\s*\(') { throw 'Duplicate RTOS exception handler in generated IT source' }
Require-Match $includePaths 'Libs/FreeRTOS/include' 'Keil FreeRTOS includes'
Require-Match $main 'PLLN\s*=\s*50' '400 MHz PLL'
Require-Match $main 'SCB_EnableICache' 'Instruction cache'
Require-Match $main 'SCB_EnableDCache' 'Data cache'
Require-Match $tim 'htim5\.Init\.Period\s*=\s*9999' '20 kHz PWM at 200 MHz'
Require-Match $tim 'htim12\.Init\.Prescaler\s*=\s*199' 'PTK7462 requires 1 us ticks'
Require-Match $tim 'htim12\.Init\.Period\s*=\s*3002\s*;' 'Servo frame must be 3003 us'
Require-Match $ioc '(?m)^TIM12\.Prescaler=199\r?$' 'IOC servo tick must be 1 us'
Require-Match $ioc '(?m)^TIM12\.Period=3002\r?$' 'IOC servo frame must be 3003 us'
Require-Match $ioc '(?m)^PB14\.Signal=S_TIM12_CH1\r?$' 'PTK7462 PB14 / CH1'
Require-Match $appConfig '(?m)^#define GRIPPER_FRAME_US\s+3003U' '333 Hz gripper'
if ($ioc -match 'S_TIM12_CH2|PB15\.Signal' -or $tim -match 'htim12, &sConfigOC, TIM_CHANNEL_2') { throw 'PB15 must stay unused' }
Require-Match $main 'MX_TIM12_Init\s*\(\s*\)\s*;[\s\S]*Servo_Init\s*\(\s*\)\s*;' 'Servo initialization after timer'
Require-Match $rtos 'Servo_Process\s*\(\s*\)\s*;' 'Nonblocking servo service must be scheduled'
Require-Match $rtos 'RPiLink_WatchdogTick\s*\(\s*HAL_GetTick\s*\(\s*\)\s*\)' '1kHz independent Pi watchdog'
Require-Match $rtos 'RPiLink_Service\s*\(' 'Pi binary RX service'
Require-Match $rtos 'IMU_Process\s*\(' 'IMU parser service'
Require-Match $rtos 'FusedOdometry_Update\s*\(' 'Fusion uses count deltas and fresh IMU'
Require-Match $rtos 'MileageLog_Process\s*\(' 'CSV record TX scheduled'
Require-Match $rtos 'UART2_ReadStream\s*\(' 'ASCII debug RX routed to USART3'
Require-Match (Get-Content (Join-Path $root 'Core/Src/vofa.c') -Raw) 'UART2_SendAsync\s*\(' 'VOFA must use debug USART3'
Require-Match (Get-Content (Join-Path $root 'mcu_support/cm_backtrace_port.c') -Raw) '#define\s+CM_BT_UART\s+USART2' 'Crash text must use debug port'
Require-Match $ioc '(?m)^PB11\.Signal=S_TIM2_CH4\r?$' 'Third servo PB11 / TIM2 CH4'
Require-Match $ioc '(?m)^PB10\.Signal=S_TIM2_CH3\r?$' 'Gimbal PB10 / TIM2 CH3'
$servoSource = Get-Content (Join-Path $root 'Core/Src/servo.c') -Raw
foreach ($pin in 10,11) {
  $label = if ($pin -eq 10) { "SERVO2_PWM" } else { "SERVO3_PB11_PWM" }
  Require-Match $ioc "(?m)^PB$pin\.GPIO_Label=${label}\r?$" "Distinct PB$pin label"
  Require-Match $ioc "(?m)^PB$pin\.GPIO_PuPd=GPIO_PULLDOWN\r?$" "PB$pin pull-down"
  Require-Match $mainHeader "#define\s+${label}_Pin\s+GPIO_PIN_$pin\b" "PB$pin pin definition"
}
foreach ($clock in 1,2) {
  Require-Match $ioc "(?m)^RCC\.Tim${clock}OutputFreq_Value=200000000\r?$" '200MHz timer kernel'
}
Require-Match $ioc '(?m)^TIM2\.Prescaler=199\r?$' 'IOC TIM2 1 us tick'
Require-Match $ioc '(?m)^TIM2\.Period=19999\r?$' 'IOC TIM2 20 ms frame'
Require-Match $header 'extern\s+TIM_HandleTypeDef\s+htim2\s*;' 'Generated TIM2 handle'
Require-Match $tim 'htim2\.Init\.Prescaler\s*=\s*199\s*;' 'TIM2 generated prescaler'
Require-Match $tim 'htim2\.Init\.Period\s*=\s*19999\s*;' 'TIM2 generated period'
Require-Match $tim '__HAL_RCC_TIM2_CLK_ENABLE\s*\(' 'TIM2 clock enable'
Require-Match $tim 'GPIO_AF1_TIM2\b' 'TIM2 alternate function AF1'
Require-Match $main 'MX_TIM2_Init\s*\(\s*\)\s*;[\s\S]*Servo_Init\s*\(\s*\)\s*;' 'TIM2 initialized before Servo_Init'
foreach ($ch in 3,4) {
  Require-Match $ioc "(?m)^TIM2\.Pulse-PWM\\ Generation$ch\\ CH$ch=0\r?$" "IOC TIM2 CH$ch initial zero pulse"
  Require-Match $tim "HAL_TIM_PWM_ConfigChannel\(&htim2,\s*&sConfigOC,\s*TIM_CHANNEL_$ch\)" "TIM2 PWM channel $ch"
}
Require-Match $ioc '(?m)^VP_TIM2_VS_ClockSourceINT\.Mode=Internal\r?$' 'TIM2 internal clock required for regeneration'
Require-Match $tim 'GPIO_InitStruct\.Pin\s*=\s*SERVO2_PWM_Pin\s*\|\s*SERVO3_PB11_PWM_Pin' 'TIM2 GPIO routes CH3 and CH4 to PB10 and PB11'
Require-Match $servoSource '\{&htim2,\s*TIM_CHANNEL_4\}' 'Third servo routes to PB11'
Require-Match $servoSource '\{&htim12,\s*TIM_CHANNEL_1\},\s*\{&htim2,\s*TIM_CHANNEL_3\}' 'Gripper PB14 and gimbal PB10'
if ($servoSource -match 'htim12,\s*TIM_CHANNEL_2' -or $ioc -match 'S_TIM16_CH1' -or $tim -match '\bhtim16\b') {
  throw 'PB15 and former PB8 servo output must stay disabled'
}
Require-Match (Get-Content (Join-Path $root 'Core/Inc/servo.h') -Raw) '#include "servo_config.h"' 'Servo must use the centralized configuration'
Require-Match $appConfig '(?m)^#define SERVO_COUNT\s+3U\r?$' 'Exactly three logical servo outputs'
$config = Get-Content (Join-Path $root 'Core/Inc/FreeRTOSConfig.h') -Raw
Require-Match $config 'configUSE_TIMERS\s+0' 'Unused software timer service must not reserve a task/queue'
Require-Match $config 'configUSE_OS2_TIMER\s+0' 'CMSIS timer wrapper agrees with kernel configuration'
Require-Match $ioc '(?m)^FREERTOS.configUSE_TIMERS=0\r?$' 'CubeMX must preserve disabled software timers'
Require-Match (Get-Content (Join-Path $root 'Core/Src/freertos.c') -Raw) 'AppRTOS_Init\(\);\s*/\*[^*]*\*/\s*return;' 'Do not create CubeMX placeholder task'
if ($rtos -match 'Chassis_OdometryUpdate\s*\(') { throw 'Duplicate unpublished odometry calculation in service task' }
Require-Match $config 'configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY\s+5' 'TIM6 ISR RTOS priority boundary'
Require-Match $rtos 'xTaskCreateStatic' 'Application tasks must use static memory'
Require-Match $main 'FLASH_LATENCY_4' 'Conservative flash latency must survive regeneration'
Require-Match $includePaths 'Libs/FreeRTOS/portable/GCC/ARM_CM7/r0p1' 'ARMclang-compatible CM7 port'
Require-Match (Get-Content (Join-Path $root 'MDK-ARM/rtos_memory.sct') -Raw) 'app_rtos\.o \(\+RW \+ZI\)' 'RTOS stacks must be placed in DTCM'
foreach ($name in 'tasks.c','queue.c','list.c','port.c') {
  if (@($project.SelectNodes('//FileName') | Where-Object { $_.InnerText -eq $name }).Count -ne 1) {
    throw "Project integration check failed: kernel source $name must appear once"
  }
}
Require-Match ($project.SelectSingleNode('//Cads/VariousControls/MiscControls').InnerText) '-ffp-mode=full' 'NaN/Inf command checks must remain enabled'
Require-Match $ioc '(?m)^Dma.USART1_TX.0.Instance=DMA1_Stream0\r?$' 'USART1 TX DMA stream'
Require-Match $irq 'HAL_DMA_IRQHandler\s*\(\s*&hdma_usart1_tx\s*\)' 'DMA ISR must dispatch to HAL'
Require-Match $main 'MX_DMA_Init\s*\(\s*\)\s*;[\s\S]*MX_USART1_UART_Init' 'DMA clock before UART MSP initialization'
Require-Match (Get-Content (Join-Path $root 'Core/Src/control_uart.c') -Raw) 'HAL_UART_Transmit_DMA' 'Async UART must use DMA'
Require-Match (Get-Content (Join-Path $root 'MDK-ARM/rtos_memory.sct') -Raw) 'control_uart\.o \(\.dma_tx\)' 'DMA TX buffer must be in AXI memory'
Require-Match (Get-Content (Join-Path $root 'MDK-ARM/rtos_memory.sct') -Raw) 'control_uart_rx\.o \(\.dma_rx\)' 'DMA RX buffer must be in AXI memory'
$rxDma = Get-Content (Join-Path $root 'Core/Src/control_uart_rx.c') -Raw
Require-Match $rxDma 'hdma_pi_rx\.Instance\s*=\s*DMA1_Stream2' 'Pi circular RX reserves DMA1 stream2'
Require-Match $rxDma 'hdma_pi_rx\.Init\.Mode\s*=\s*DMA_CIRCULAR' 'Pi RX DMA must be circular'
Require-Match $rxDma 'void DMA1_Stream2_IRQHandler\(void\)' 'Pi RX DMA error interrupt handler'
Require-Match $uartSource 'UART1_RxDmaInit\(uartHandle\)' 'RX DMA must be initialized from USART1 MSP'
Require-Match $uartSource 'UART1_RxDmaDeInit\(uartHandle\)' 'RX DMA deinitialization'
if ($ioc -match 'Dma\.[^\r\n]*\.Instance=DMA1_Stream2') { throw 'DMA1 stream2 is reserved by application RX; do not assign it in CubeMX' }
Require-Match $ioc '(?m)^NVIC\.TIM7_IRQn=true\\:4\\:' 'IOC must preserve HAL timebase priority 4'
Require-Match (Get-Content (Join-Path $root 'Core/Inc/stm32h7xx_hal_conf.h') -Raw) 'TICK_INT_PRIORITY\s+\(4UL\)' 'HAL TIM7 priority must match IOC'
Require-Match $ioc '(?m)^ProjectManager.UAScriptAfterPath=.*post_generate_rtos_dma\.cmd\r?$' 'Regeneration must restore application integration'
Write-Output 'PROJECT INTEGRATION CHECK PASSED (400 MHz, 1kHz RTOS, 20kHz PWM, UART DMA, TIM7, sources, IRQ)'

