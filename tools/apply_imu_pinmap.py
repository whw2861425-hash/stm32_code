"""Restore selectable USART3 pins after CubeMX generation (IOC baseline: PC10/11)."""
from pathlib import Path
import re
import sys

def apply(root):
    root=Path(root)
    path=root/'Core/Inc/main.h'
    text=path.read_text(encoding='utf-8-sig')
    body='''/* MS901M PINMAP BEGIN */
#include "imu_uart_config.h"
#undef IMU_TX_Pin
#undef IMU_RX_Pin
#undef IMU_TX_GPIO_Port
#undef IMU_RX_GPIO_Port
#define IMU_TX_Pin IMU_UART_TX_PIN
#define IMU_RX_Pin IMU_UART_RX_PIN
#define IMU_TX_GPIO_Port IMU_UART_GPIO_PORT
#define IMU_RX_GPIO_Port IMU_UART_GPIO_PORT
/* MS901M PINMAP END */'''
    if '/* MS901M PINMAP BEGIN */' in text:
        text,count=re.subn(r'/\* MS901M PINMAP BEGIN \*/.*?/\* MS901M PINMAP END \*/',lambda m:body,text,flags=re.S)
    else:
        text,count=re.subn(r'(/\* USER CODE BEGIN Private defines \*/)',lambda m:m[0]+'\n'+body,text)
    if count!=1:raise ValueError('Expected one main.h user pinmap block')
    updates={path:text}
    path=root/'Core/Src/usart.c'
    text=path.read_text(encoding='utf-8-sig')
    for suffix in ('Init','DeInit'):
        pattern=rf'(else if\(uartHandle->Instance==USART3\).*?/\* USER CODE END USART3_Msp{suffix} 1 \*/)'
        def replace(match):
            part=match[0]
            if suffix=='Init':
                part,n=re.subn(r'(?:__HAL_RCC_GPIO[BC]_CLK_ENABLE|IMU_UART_GPIO_CLK_ENABLE)\(\)', 'IMU_UART_GPIO_CLK_ENABLE()',part)
                if n!=1:raise ValueError('Expected one USART3 GPIO clock')
            part,n=re.subn(rf'HAL_GPIO_{suffix}\((?:GPIO[BC]|IMU_TX_GPIO_Port),',rf'HAL_GPIO_{suffix}(IMU_TX_GPIO_Port,',part)
            if n!=1:raise ValueError(f'Expected one USART3 GPIO {suffix}')
            return part
        # Restrict matching to the correct HAL MSP function.
        start=text.index('void HAL_UART_Msp'+suffix+'(')
        prefix,text_tail=text[:start],text[start:]
        text_tail,n=re.subn(pattern,replace,text_tail,count=1,flags=re.S)
        if n!=1:raise ValueError(f'Expected USART3 MSP {suffix} branch')
        text=prefix+text_tail
    text=re.sub(r'P[BC]10\s+------> USART3_TX', 'PC10 (default) / PB10 (alternate) --> USART3_TX',text)
    text=re.sub(r'P[BC]11\s+------> USART3_RX', 'PC11 (default) / PB11 (alternate) --> USART3_RX',text)
    updates[path]=text
    for path,text in updates.items():path.write_text(text,encoding='utf-8',newline='\n')

if __name__=='__main__':
    apply(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1])
