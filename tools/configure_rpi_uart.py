"""IOC baseline: Pi USART1, debug USART2 PD5/6, MS901M USART3 PC10/11.
The firmware header imu_uart_config.h also supports PB10/11 without changing IOC.
"""
from pathlib import Path
import re
import sys

p=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1]/'TB6612.ioc'
d=dict(line.split('=',1) for line in p.read_text(encoding='utf-8-sig').splitlines() if '=' in line)
ips=[v for k,v in d.items() if re.fullmatch(r'Mcu.IP\d+',k)]
pins=[d[k] for k in sorted((k for k in d if re.fullmatch(r'Mcu.Pin\d+',k)),
                          key=lambda k:int(k[len('Mcu.Pin'):]))]
for item in ['USART2','USART3']:
    if item not in ips: ips.append(item)
# Release the former IMU pair only when it still belongs to USART3.
# A later GPIO/peripheral assignment must never be silently removed.
for old_pin,role in [('PB10','TX'),('PB11','RX')]:
    if d.get(old_pin+'.Signal') == 'USART3_'+role:
        pins=[pin for pin in pins if pin != old_pin]
        for key in list(d):
            if key.startswith(old_pin+'.'): del d[key]
for pin,role in [('PC10','TX'),('PC11','RX'),('PD5','TX'),('PD6','RX')]:
    expected=('USART3_' if pin.startswith('PC') else 'USART2_')+role
    if d.get(pin+'.Signal',expected) != expected:
        raise SystemExit(f'{pin} already assigned to {d[pin+".Signal"]}; refusing UART conflict')
for item in ['PC10','PC11','PD5','PD6']:
    if item not in pins: pins.append(item)
for k in list(d):
    if re.fullmatch(r'Mcu.IP\d+|Mcu.Pin\d+',k): del d[k]
for i,v in enumerate(sorted(ips)): d[f'Mcu.IP{i}']=v
for i,v in enumerate(pins): d[f'Mcu.Pin{i}']=v
d['Mcu.IPNb']=str(len(ips)); d['Mcu.PinsNb']=str(len(pins))
for index,baud in [(1,921600),(2,115200),(3,115200)]:
    d[f'USART{index}.BaudRate']=str(baud)
    d[f'USART{index}.VirtualMode-Asynchronous']='VM_ASYNC'
    d[f'USART{index}.IPParameters']='VirtualMode-Asynchronous,BaudRate'
for pin,role,index,label in [('PC10','TX',3,'IMU'),('PC11','RX',3,'IMU'),('PD5','TX',2,'DEBUG'),('PD6','RX',2,'DEBUG')]:
    d[pin+'.Mode']='Asynchronous'
    d[pin+'.Signal']=f'USART{index}_'+role
    d[pin+'.GPIOParameters']='GPIO_PuPd,GPIO_Label'
    d[pin+'.GPIO_Label']=label+'_'+role
    d[pin+'.GPIO_PuPd']='GPIO_PULLUP'
    d[pin+'.Locked']='true'
d['NVIC.USART3_IRQn']=d['NVIC.USART1_IRQn']
d['NVIC.USART2_IRQn']=d['NVIC.USART1_IRQn']
d['NVIC.DMA1_Stream1_IRQn']=d['NVIC.DMA1_Stream0_IRQn']
d['Dma.Request1']='USART2_TX'; d['Dma.RequestsNb']='2'
for k in list(d):
    if k.startswith('Dma.USART3_TX.'): del d[k]
for k,v in list(d.items()):
    if k.startswith('Dma.USART1_TX.'):
        d[k.replace('USART1_TX.0','USART2_TX.1')]=v.replace('DMA1_Stream0','DMA1_Stream1')
sort=d['ProjectManager.functionlistsort']
if 'MX_USART3_UART_Init' not in sort:
    d['ProjectManager.functionlistsort']=sort.replace(',0-MX_CORTEX',',14-MX_USART3_UART_Init-USART3-false-HAL-true,0-MX_CORTEX')
sort=d['ProjectManager.functionlistsort']
if 'MX_USART2_UART_Init' not in sort:
    d['ProjectManager.functionlistsort']=sort.replace(',0-MX_CORTEX',',15-MX_USART2_UART_Init-USART2-false-HAL-true,0-MX_CORTEX')
p.write_text('#MicroXplorer Configuration settings - do not modify\n'+'\n'.join(f'{k}={v}' for k,v in sorted(d.items()))+'\n',encoding='utf-8')
