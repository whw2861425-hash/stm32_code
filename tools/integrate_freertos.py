"""Restore application FreeRTOS/Keil integration after CubeMX generation.
Run with the project directory as the optional first argument. Idempotent.
CubeMX owns clocks/peripherals and CMSIS-RTOS2 startup; application tasks use
native static kernel APIs. Keep all Core user modules and canonical Libs files.
"""
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
from apply_imu_pinmap import apply as apply_imu_pinmap
apply_imu_pinmap(root)
def edit(relative, transform):
    path = root / relative
    value = transform(path.read_text(encoding='utf-8-sig'))
    path.write_text(value, encoding='utf-8', newline='\n')

def block(text, name, body):
    pattern = rf'(/\* USER CODE BEGIN {re.escape(name)} \*/).*?(/\* USER CODE END {re.escape(name)} \*/)'
    indentation = re.search(rf'(?m)^([ \t]*)/\* USER CODE BEGIN {re.escape(name)} \*/', text)
    indent = indentation[1] if indentation else ''
    result, count = re.subn(pattern, lambda m: m[1]+'\n'+body+'\n'+indent+m[2], text, flags=re.S)
    if count != 1: raise ValueError(f'Expected one user block {name}, got {count}')
    return result

def main(text):
    # Conservative setting also covers earlier H743 revisions. CubeMX can
    # select a shorter latency for its default silicon revision.
    text = re.sub(r'(HAL_RCC_ClockConfig\(&RCC_ClkInitStruct, )FLASH_LATENCY_\d+',
                  r'\g<1>FLASH_LATENCY_4', text)
    includes = ['servo', 's288_servo', 'control_uart', 'debug_uart', 'imu_uart', 'voltage_monitor',
                'motor_driver', 'motor_telemetry']
    if (root / 'mcu_support/cm_backtrace_lite.h').exists():
        includes.append('cm_backtrace_lite')
        text = block(text, '1', '  cm_backtrace_init();')
    text = block(text, 'Includes', '\n'.join(f'#include "{n}.h"' for n in includes))
    text = block(text, 'Init', '')
    cache_calls = '\n'.join('  '+call+'();' for call in ('SCB_EnableICache', 'SCB_EnableDCache')
                            if call+'(' not in text)
    text = block(text, 'Init', cache_calls)
    text = block(text, 'SysInit', '  S288_RecoverUartClockMux();')
    text = block(text, '2', '''  Servo_Init();
  VoltageMonitor_Init();
  VoltageMonitor_RequestSample();
  if (UART1_StartReceive() != HAL_OK) Error_Handler();
#if S288_ENABLE
  S288_Init();
#endif
  if (UART2_DEBUG_ENABLE && UART2_StartReceive() != HAL_OK) Error_Handler();
  if (IMU_ENABLE && IMUUART_StartReceive() != HAL_OK) Error_Handler();
  Motor_Init();
  if (UART2_DEBUG_ENABLE) MotorTelemetry_Init();
''')
    text = block(text, 'WHILE', '  while (1)\n  {')
    text = block(text, '3', '  }')
    text = block(text, 'Callback 0', '  if (htim->Instance == TIM6) Motor_ControlTimerISR();')
    return text
edit('Core/Src/main.c', main)

def irq(text):
    text = block(text, 'Includes', '/* RTOS exception handlers are supplied by the port. */')
    for name in ('SVC_Handler', 'PendSV_Handler'):
        text = re.sub(r'void '+name+r'\(void\)\s*\{.*?\n\}',
                      '/* '+name+' is implemented by the FreeRTOS CM7 port. */', text, flags=re.S)
    # CMSIS-RTOS2 owns SysTick; TIM7 is the independent HAL time base.
    return re.sub(r'void SysTick_Handler\(void\)\s*\{.*?\n\}',
                  '/* SysTick_Handler is provided by cmsis_os2.c. */', text, flags=re.S)
edit('Core/Src/stm32h7xx_it.c', irq)

def freertos(text):
    text = block(text, 'Includes', '#include "app_rtos.h"')
    text = block(text, 'Init', '''  AppRTOS_Init();
  /* All application tasks already exist. Skip CubeMX's empty placeholder. */
  return;''')
    text = block(text, '4', '''void vApplicationStackOverflowHook(xTaskHandle task, char *name)
{ (void)task; (void)name; AppRTOS_Fatal(); }''')
    text = block(text, 'StartDefaultTask', '  (void)argument;\n  osThreadExit();')
    return text
edit('Core/Src/freertos.c', freertos)

# Application-owned DMA1 stream2 hooks survive CubeMX regeneration.
def uart_rx_dma_hooks(text):
    text = re.sub(r'(huart3.Init.BaudRate\s*=\s*)\d+', r'\g<1>115200', text)
    text = block(text, '0', '#include "control_uart.h"')
    text = block(text, 'USART1_MspInit 1', '    UART1_RxDmaInit(uartHandle);')
    return block(text, 'USART1_MspDeInit 0', '    UART1_RxDmaDeInit(uartHandle);')
edit('Core/Src/usart.c', uart_rx_dma_hooks)

# CubeMX does not own these named blocks. Reinstall them before HAL consumes
# Init, including after regeneration removes unknown USER CODE block names.
def init_override(text, block_name, marker, body):
    pattern = rf'[ \t]*/\* USER CODE BEGIN {block_name} \*/.*?/\* USER CODE END {block_name} \*/\n?'
    text = re.sub(pattern, '', text, flags=re.S)
    if text.count(marker) != 1:
        raise ValueError(f'Expected one HAL initialization marker: {marker}')
    content = f'  /* USER CODE BEGIN {block_name} */\n{body}\n  /* USER CODE END {block_name} */\n'
    return text.replace(marker, content + marker)

def timer_config(text):
    text = block(text, '0', '#include "app_config.h"')
    for num, prescaler, period, kind in (
        (5, 'MOTOR_PWM_PRESCALER', 'MOTOR_PWM_PERIOD', 'PWM'),
        (6, 'APP_TIMER_US_PRESCALER', 'MOTOR_CONTROL_TIMER_PERIOD', 'Base'),
        (12, 'SERVO_TIMER_PRESCALER', 'GRIPPER_FRAME_US - 1U', 'PWM'),
        (2, 'SERVO_TIMER_PRESCALER', 'SERVO_FRAME_US - 1U', 'Base'),
    ):
        text = init_override(text, f'TIM{num}_AppConfig',
            f'  if (HAL_TIM_{kind}_Init(&htim{num}) != HAL_OK)',
            f'  htim{num}.Init.Prescaler = {prescaler};\n  htim{num}.Init.Period = {period};')
    return text

def uart_config(text):
    for num, baud in ((1, 'UART1_BAUDRATE'), (2, 'UART2_BAUDRATE'), (3, 'IMU_BAUDRATE')):
        text = init_override(text, f'USART{num}_AppConfig',
            f'  if (HAL_UART_Init(&huart{num}) != HAL_OK)',
            f'  huart{num}.Init.BaudRate = {baud};')
    return text

edit('Core/Src/tim.c', timer_config)
edit('Core/Src/usart.c', uart_config)
edit('Core/Inc/stm32h7xx_hal_conf.h', lambda text: re.sub(
    r'(#define\s+TICK_INT_PRIORITY\s+)\(\d+UL\)', r'\g<1>(4UL)', text))

def config(text):
    for name in ('configUSE_TIMERS', 'configUSE_OS2_TIMER',
                 'configUSE_OS2_EVENTFLAGS_FROM_ISR', 'INCLUDE_xTimerPendFunctionCall'):
        text = re.sub(r'(#define\s+' + name + r'\s+)\d+', r'\g<1>0', text)
    text = block(text, 'Includes', '#include "app_config.h"\nvoid AppRTOS_Fatal(void);')
    for name, value in (
        ('configTICK_RATE_HZ', '((TickType_t)APP_RTOS_TICK_HZ)'),
        ('configMINIMAL_STACK_SIZE', '((uint16_t)APP_RTOS_IDLE_STACK_WORDS)'),
        ('configTOTAL_HEAP_SIZE', '((size_t)APP_RTOS_HEAP_BYTES)'),
    ):
        text = re.sub(r'(?m)^(#define\s+' + name + r'\s+)[^\n]+',
                      lambda match: match[1] + value, text)
    text = block(text, '1', '#define configASSERT(x) do { if (!(x)) AppRTOS_Fatal(); } while (0)')
    return block(text, 'Defines', '''#undef USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION
#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 0
/* No task time slicing: application priorities are distinct. */
#ifndef configUSE_TIME_SLICING
#define configUSE_TIME_SLICING 0
#endif''')
edit('Core/Inc/FreeRTOSConfig.h', config)

project = root / 'MDK-ARM/TB6612.uvprojx'
tree = ET.parse(project)
target = tree.find('./Targets/Target')
groups = target.find('Groups')
existing = {n.text for n in groups.findall('.//FilePath')}
# CubeMX adds its own kernel/port. Register exactly one AC6-compatible CM7
# implementation, with the CMSIS-RTOS2 adapter, rather than linking both.
for g in groups:
    files = g.find('Files')
    if files is not None:
        for f in list(files):
            path = f.findtext('FilePath', '')
            if 'FreeRTOS/' in path.replace('\\','/') or path.replace('\\','/').endswith('/jy61p.c'):
                existing.discard(path)
                files.remove(f)
for g in list(groups):
    if g.findtext('GroupName', '').startswith('Middlewares/') and not g.findall('./Files/File'):
        groups.remove(g)
app = next(g for g in groups if g.findtext('GroupName') == 'Application/User/Core')
def add(group, path):
    if any(item.replace('\\','/') == path.replace('\\','/') for item in existing): return
    files = group.find('Files')
    if files is None: files = ET.SubElement(group, 'Files')
    f = ET.SubElement(files, 'File')
    ET.SubElement(f, 'FileName').text = path.rsplit('/', 1)[-1]
    ET.SubElement(f, 'FileType').text = '1'
    ET.SubElement(f, 'FilePath').text = path
    existing.add(path)
for n in ('motor_pi', 'motor_control', 'motor_encoder', 'motor_output', 'motor_driver',
          'motor_tuning_example', 'servo', 's288_protocol', 's288_servo', 'control_uart',
          'control_uart_rx', 'voltage_monitor', 'vofa', 'motor_telemetry', 'app_rtos',
          'chassis_command', 'chassis_serial', 'dma', 'freertos', 'stm32h7xx_hal_timebase_tim',
          'debug_uart', 'stm32_protocol', 'rpi_link', 'ms901m', 'imu_uart', 'fused_odometry',
          'mileage_log'):
    add(app, '../Core/Src/'+n+'.c')
group = next((g for g in groups if g.findtext('GroupName') == 'FreeRTOS/Kernel'), None)
if group is None:
    group = ET.SubElement(groups, 'Group')
    ET.SubElement(group, 'GroupName').text = 'FreeRTOS/Kernel'
files = group.find('Files')
if files is not None:
    existing.difference_update(n.text for n in files.findall('./File/FilePath'))
    group.remove(files)
base = '../Libs/FreeRTOS/'
for p in ('tasks.c', 'queue.c', 'list.c', 'timers.c', 'event_groups.c',
          'portable/GCC/ARM_CM7/r0p1/port.c', 'portable/MemMang/heap_4.c',
          'CMSIS_RTOS_V2/cmsis_os2.c'):
    add(group, base+p)
inc = target.find('./TargetOption/TargetArmAds/Cads/VariousControls/IncludePath')
paths = [p for p in inc.text.split(';') if 'Middlewares/Third_Party/FreeRTOS' not in p]
for path in (base+'include', base+'portable/GCC/ARM_CM7/r0p1',
             base+'CMSIS_RTOS_V2', '../Drivers/CMSIS/RTOS2/Include'):
    if path not in paths: paths.append(path)
inc.text = ';'.join(paths)
# Keil defaults to finite-only FP in some releases: isfinite() must reject
# corrupt/debugger NaN/Inf commands. Keep hardware FPU with IEEE semantics.
misc = target.find('./TargetOption/TargetArmAds/Cads/VariousControls/MiscControls')
misc.text = (misc.text or '').replace('-ffp-mode=std', '')
if '-ffp-mode=full' not in misc.text:
    misc.text = (misc.text + ' -ffp-mode=full').strip()
linker = target.find('./TargetOption/TargetArmAds/LDads')
linker.find('umfTarg').text = '0'
linker.find('ScatterFile').text = './rtos_memory.sct'
(root / 'MDK-ARM/rtos_memory.sct').write_text('''; Native RTOS stacks/control/kernel state in 128 KiB DTCM.
LR_IROM1 0x08000000 0x00200000 {
  ER_IROM1 0x08000000 0x00200000 {
    *.o (RESET, +First)
    *(InRoot$$Sections)
    .ANY (+RO)
    .ANY (+XO)
  }
  RW_DTCM 0x20000000 0x00020000 {
    startup_stm32h743xx.o (+RW +ZI)
    app_rtos.o (+RW +ZI)
    motor_driver.o (+RW +ZI)
    motor_output.o (+RW +ZI)
    tasks.o (+RW +ZI)
  }
  RW_AXI 0x24000000 0x00080000 {
    control_uart.o (.dma_tx)
    control_uart_rx.o (.dma_rx)
    .ANY (+RW +ZI)
  }
}
''', encoding='utf-8')
ET.indent(tree, space='  ')
tree.write(project, encoding='utf-8', xml_declaration=True)
print('FreeRTOS and UART DMA integration restored:', root)
if (root / 'mcu_support/cm_backtrace_lite.c').exists():
    # Reuse the installed skill's project editor/handler reconciliation after
    # CubeMX regenerates the .uvprojx and exception stubs. The customised UART
    # port (motor stop + bounded register wait) is preserved by install-tracer.
    import subprocess
    skill = next((p for p in (
        Path.home() / '.agents/skills/stm32-autodebug',
        Path.home() / '.codex/skills/stm32-autodebug',
    ) if (p / 'kit/run_autodebug.py').exists()), Path.home() / '.agents/skills/stm32-autodebug')
    py_exe = skill / '.venv/Scripts/python.exe'
    subprocess.run([str(py_exe if py_exe.exists() else sys.executable), '-B',
                    str(skill / 'kit/run_autodebug.py'), '--project', str(project),
                    '--install-tracer', '--uart', 'USART2', '--family', 'h7'], check=True)
    # The kit preserves disabled HAL handlers in one outer comment. Escape
    # their inner comment openers as well as closers to avoid -Wcomment.
    it_path = root / 'Core/Src/stm32h7xx_it.c'
    it_text = it_path.read_text(encoding='utf-8')
    it_text = re.sub(r'(/\* AUTODEBUG disabled [^\n]*\n)(.*?)(\n\*/)',
                     lambda m: m[1] + m[2].replace('/*', '/ *') + m[3],
                     it_text, flags=re.S)
    it_path.write_text(it_text, encoding='utf-8', newline='\n')
