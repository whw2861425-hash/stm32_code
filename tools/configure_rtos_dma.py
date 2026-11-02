from pathlib import Path
import re
import subprocess
import sys
p = Path(__file__).resolve().parents[1] / 'TB6612.ioc'
text = p.read_text(encoding='utf-8-sig')
lines = dict(line.split('=', 1) for line in text.splitlines() if '=' in line and not line.startswith('#'))
ips = [v for k,v in lines.items() if re.fullmatch(r'Mcu.IP\d+',k)]
for ip in ('FREERTOS','DMA'):
    if ip not in ips: ips.append(ip)
for k in list(lines):
    if re.fullmatch(r'Mcu.IP\d+',k): del lines[k]
for i,v in enumerate(sorted(ips)): lines[f'Mcu.IP{i}']=v
lines['Mcu.IPNb']=str(len(ips))
pins = [v for k,v in lines.items() if re.fullmatch(r'Mcu.Pin\d+',k)]
pins = ['VP_SYS_VS_tim7' if v=='VP_SYS_VS_Systick' else v for v in pins]
if 'VP_FREERTOS_VS_CMSIS_V2' not in pins: pins.append('VP_FREERTOS_VS_CMSIS_V2')
for k in list(lines):
    if re.fullmatch(r'Mcu.Pin\d+',k) or k.startswith('VP_SYS_VS_Systick'): del lines[k]
for i,v in enumerate(pins): lines[f'Mcu.Pin{i}']=v
lines['Mcu.PinsNb']=str(len(pins))
lines.update({'VP_SYS_VS_tim7.Mode':'TIM7','VP_SYS_VS_tim7.Signal':'SYS_VS_tim7',
              'VP_FREERTOS_VS_CMSIS_V2.Mode':'CMSIS_V2','VP_FREERTOS_VS_CMSIS_V2.Signal':'FREERTOS_VS_CMSIS_V2',
              'FREERTOS.Tasks01':'defaultTask,24,256,StartDefaultTask,Default,NULL,Static,defaultTaskStack,defaultTaskTCB','FREERTOS.MEMORY_ALLOCATION':'2',
              'FREERTOS.configTOTAL_HEAP_SIZE':'4096','FREERTOS.configMINIMAL_STACK_SIZE':'256',
              'FREERTOS.configCHECK_FOR_STACK_OVERFLOW':'2','FREERTOS.configUSE_TIMERS':'1',
              'FREERTOS.configUSE_PREEMPTION':'1',
              'FREERTOS.configTICK_RATE_HZ':'1000',
              'FREERTOS.configUSE_PORT_OPTIMISED_TASK_SELECTION':'0',
              'FREERTOS.configMAX_PRIORITIES':'56',
              'FREERTOS.configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY':'5'})
lines.pop('FREERTOS.configUSE_TIME_SLICING', None) # Set in FreeRTOSConfig USER Defines.
lines['FREERTOS.IPParameters']=','.join(k.split('.',1)[1] for k in lines if k.startswith('FREERTOS.') and k!='FREERTOS.IPParameters')
lines['Dma.Request0']='USART1_TX'
lines['Dma.RequestsNb']='1'
opts={'Instance':'DMA1_Stream0','Direction':'DMA_MEMORY_TO_PERIPH',
      'PeriphInc':'DMA_PINC_DISABLE','MemInc':'DMA_MINC_ENABLE',
      'PeriphDataAlignment':'DMA_PDATAALIGN_BYTE','MemDataAlignment':'DMA_MDATAALIGN_BYTE',
      'Mode':'DMA_NORMAL','Priority':'DMA_PRIORITY_MEDIUM','FIFOMode':'DMA_FIFOMODE_DISABLE'}
for k,v in opts.items(): lines[f'Dma.USART1_TX.0.{k}']=v
lines['Dma.USART1_TX.0.RequestParameters']=','.join(opts)
lines['NVIC.DMA1_Stream0_IRQn']='true\\:5\\:0\\:false\\:false\\:true\\:true\\:true\\:true'
lines['NVIC.TIM7_IRQn']='true\\:4\\:0\\:false\\:false\\:true\\:true\\:true\\:true'
lines['NVIC.TimeBase']='TIM7_IRQn'
lines['NVIC.TimeBaseIP']='TIM7'
lines['NVIC.SysTick_IRQn']='true\\:15\\:0\\:false\\:false\\:false\\:true\\:false\\:true\\:false'
lines['NVIC.SVCall_IRQn']='true\\:0\\:0\\:false\\:false\\:false\\:false\\:false\\:false\\:false'
lines['NVIC.PendSV_IRQn']='true\\:15\\:0\\:false\\:false\\:false\\:true\\:false\\:false\\:false'
# Java properties treats backslashes as escapes; forward slashes are valid on Windows.
lines['ProjectManager.UAScriptAfterPath']=(p.parent / 'tools' / 'post_generate_rtos_dma.cmd').as_posix()
p.write_text('#MicroXplorer Configuration settings - do not modify\n'+
             '\n'.join(f'{k}={v}' for k,v in sorted(lines.items()))+'\n',encoding='utf-8')
if 'USART3' in ips:
    subprocess.run([sys.executable, str(p.parent/'tools/configure_rpi_uart.py'), str(p)], check=True)
