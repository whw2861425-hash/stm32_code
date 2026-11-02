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
foreach ($timerConfig in @(@(5,'MOTOR_PWM_PERIOD','PWM'), @(6,'MOTOR_CONTROL_TIMER_PERIOD','Base'), @(12,'SERVO_FRAME_US - 1U','PWM'), @(16,'SERVO_FRAME_US - 1U','Base'))) {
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
foreach ($name in 'motor_pi','motor_control','motor_encoder','motor_output','motor_driver','servo','control_uart','control_uart_rx','debug_uart','stm32_protocol','rpi_link','ms901m','imu_uart','fused_odometry','mileage_log','voltage_monitor','motor_tuning_example','vofa','motor_telemetry','app_rtos','chassis_command','chassis_serial') {
  if (@($files | Where-Object { $_ -eq "$name.c" }).Count -ne 1) {
    throw "Project integration check failed: $name.c must appear exactly once in the Keil project"
  }
}
Require-Match $main 'MotorTelemetry_Init\s*\(\s*\)\s*;' 'Telemetry must initialize its scheduler'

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
foreach ($entry in @(@('PE13','DIP_SW1',13), @('PE12','DIP_SW2',12), @('PE14','DIP_SW3',14), @('PE15','DIP_SW4',15))) {
  $pad,$label,$bit = $entry
  Require-Match $ioc "(?m)^$pad\.Signal=GPIO_Input\r?`$" "$label input mode matches schematic"
  Require-Match $ioc "(?m)^$pad\.GPIO_Label=$label\r?`$" "$label IOC label matches schematic"
  Require-Match $ioc "(?m)^$pad\.GPIO_PuPd=GPIO_PULLDOWN\r?`$" "$label open switch must read low"
  Require-Match $mainHeader "#define\s+${label}_Pin\s+GPIO_PIN_$bit\b" "$label physical pin matches schematic"
}
Require-Match $ioc '(?m)^PE8\.Signal=GPIO_Output\r?$' 'PE8 Q2 gate output enabled'
Require-Match $ioc '(?m)^PE8\.PinState=GPIO_PIN_RESET\r?$' 'Q2 gate starts low'
Require-Match $gpioSource 'HAL_GPIO_WritePin\(MAGNET_CTRL_GPIO_Port, MAGNET_CTRL_Pin, GPIO_PIN_RESET\)' 'Q2 gate must be preloaded low'
Require-Match $gpioSource 'GPIO_ReadDipSwitches\s*\(void\)' 'Raw DIP input reader is available'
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
Require-Match $tim 'htim12\.Init\.Prescaler\s*=\s*199' 'Servo must retain 50 Hz'
Require-Match $tim 'htim12\.Init\.Period\s*=\s*19999\s*;' 'Servo frame must be 20 ms'
Require-Match $ioc '(?m)^TIM12\.Prescaler=199\r?$' 'IOC servo tick must be 1 us'
Require-Match $ioc '(?m)^TIM12\.Period=19999\r?$' 'IOC servo frame must be 20 ms'
Require-Match $ioc '(?m)^PB14\.Signal=S_TIM12_CH1\r?$' 'Analog servo PB14 / CH1'
Require-Match $ioc '(?m)^PB15\.Signal=S_TIM12_CH2\r?$' 'Digital servo PB15 / CH2'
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
Require-Match $ioc '(?m)^PB8\.Signal=S_TIM16_CH1\r?$' 'Third servo PB8 / TIM16 CH1'
Require-Match $ioc '(?m)^PB8\.GPIO_Label=SERVO3_PWM\r?$' 'Third servo pin label'
Require-Match $ioc '(?m)^RCC\.APB2Freq_Value=100000000\r?$' 'TIM16 requires the configured 200MHz timer kernel'
$servoSource = Get-Content (Join-Path $root 'Core/Src/servo.c') -Raw
Require-Match $ioc '(?m)^TIM16\.Prescaler=199\r?$' 'IOC TIM16 1 us tick'
Require-Match $ioc '(?m)^TIM16\.Period=19999\r?$' 'IOC TIM16 20 ms frame'
Require-Match $ioc '(?m)^VP_TIM16_VS_ClockSourceINT\.Mode=Enable_Timer\r?$' 'TIM16 internal clock required for regeneration'
Require-Match $header 'extern\s+TIM_HandleTypeDef\s+htim16\s*;' 'Shared generated TIM16 handle'
Require-Match $tim 'htim16\.Init\.Prescaler\s*=\s*199\s*;' 'TIM16 generated prescaler'
Require-Match $tim 'htim16\.Init\.Period\s*=\s*19999\s*;' 'TIM16 generated period'
Require-Match $tim '__HAL_RCC_TIM16_CLK_ENABLE\s*\(' 'TIM16 clock must be enabled'
Require-Match $tim 'GPIO_AF1_TIM16' 'PB8 alternate function must be AF1'
Require-Match $main 'MX_TIM16_Init\s*\(\s*\)\s*;[\s\S]*Servo_Init\s*\(\s*\)\s*;' 'Generated TIM16 initialized before Servo_Init'
Require-Match $servoSource '\{&htim16,\s*TIM_CHANNEL_1\}' 'Third servo uses generated TIM16 handle'
Require-Match (Get-Content (Join-Path $root 'Core/Inc/servo.h') -Raw) '#include "servo_config.h"' 'Servo must use the centralized configuration'
Require-Match (Get-Content (Join-Path $root 'Core/Inc/app_config.h') -Raw) '(?m)^#define SERVO_COUNT\s+3U\r?$' 'Exactly three servo outputs'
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

