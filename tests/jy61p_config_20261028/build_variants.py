"""Validate both actual Keil pin variants, leaving the default PB firmware built."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys

evidence=Path(__file__).resolve().parent
root=evidence.parents[1]
config=root/'Core/Inc/imu_uart_config.h'
original=config.read_bytes()
default=b'#define JY61P_UART_PINMAP JY61P_UART_PB10_PB11'
assert original.count(default)==1
runner=Path.home()/'.codex/skills/stm32-autodebug/kit/run_autodebug.py'
results={}

def build(label):
    with (evidence/f'compile_{label}_variant.log').open('w',encoding='utf-8') as log:
        result=subprocess.run([sys.executable,str(runner),'--project',str(root/'MDK-ARM/TB6612.uvprojx'),'--no-flash'],cwd=root,stdout=log,stderr=subprocess.STDOUT)
    text=(root/'MDK-ARM/build_autodebug.log').read_text(encoding='utf-8-sig')
    (evidence/f'keil_{label}_variant.log').write_text(text,encoding='utf-8')
    if result.returncode or '0 Error(s), 0 Warning(s).' not in text:
        raise RuntimeError(f'{label} variant build failed: {result.returncode}')
    firmware=(root/'MDK-ARM/TB6612/TB6612.hex').read_bytes()
    (evidence/f'TB6612_{label}.hex').write_bytes(firmware)
    results[label]={'exit_code':result.returncode,'errors':0,'warnings':0,'hex_sha256':hashlib.sha256(firmware).hexdigest()}

try:
    config.write_bytes(original.replace(default,b'#define JY61P_UART_PINMAP JY61P_UART_PC10_PC11'))
    build('pc')
finally:
    config.write_bytes(original)
    build('pb')

bad=subprocess.run(['gcc','-std=c11','-DJY61P_UART_PINMAP=99','-DEXPECTED_PORT=1','-ICore/Inc','-c','tests/test_imu_pinmap.c','-o',str(evidence/'invalid_pinmap.o')],cwd=root,capture_output=True,text=True)
(evidence/'invalid_pinmap.log').write_text(bad.stderr,encoding='utf-8')
assert bad.returncode!=0 and 'Unsupported JY61P_UART_PINMAP' in bad.stderr
assert config.read_bytes()==original
results['unsupported_macro_rejected']=True
results['final_default']='PB10/PB11'
(evidence/'variants.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
print('Both actual Keil firmware variants passed; default PB firmware restored; invalid macro rejected')
