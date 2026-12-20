"""Generate tests/s288_20261128/MDK-ARM/s288.uvprojx from the production project's Keil settings."""
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
tpl = (ROOT / 'MDK-ARM/TB6612.uvprojx').read_text(encoding='utf-8')

HAL = '../../../Drivers/STM32H7xx_HAL_Driver/Src/'
hal_files = ['hal', 'hal_cortex', 'hal_dma', 'hal_dma_ex', 'hal_flash', 'hal_flash_ex', 'hal_gpio', 'hal_pwr',
             'hal_pwr_ex', 'hal_rcc', 'hal_rcc_ex', 'hal_uart', 'hal_uart_ex']


def group(name, files):
    body = ''.join(
        f'<File><FileName>{Path(p).name}</FileName><FileType>{2 if p.endswith(".s") else 1}</FileType>'
        f'<FilePath>{p}</FilePath></File>' for p in files)
    return f'<Group><GroupName>{name}</GroupName><Files>{body}</Files></Group>'


groups = ''.join([
    group('Startup', ['startup_stm32h743xx.s']),
    group('App', ['../firmware/main.c', '../firmware/s288_protocol.c', '../firmware/system_stm32h7xx.c']),
    group('HAL', [f'{HAL}stm32h7xx_{f}.c' for f in hal_files]),
])

out = re.sub(r'<Groups>.*</Groups>', lambda m: f'<Groups>{groups}</Groups>', tpl, flags=re.S)
out = out.replace('<TargetName>TB6612</TargetName>', '<TargetName>s288</TargetName>')
out = out.replace('<OutputDirectory>TB6612\\</OutputDirectory>', '<OutputDirectory>s288\\</OutputDirectory>')
out = out.replace('<OutputName>TB6612</OutputName>', '<OutputName>s288</OutputName>')
out = out.replace('<targetInfo name="TB6612"/>', '<targetInfo name="s288"/>').replace('<LayName>TB6612</LayName>', '<LayName>s288</LayName>')
out = out.replace('<ScatterFile>./rtos_memory.sct</ScatterFile>', '<ScatterFile>./s288.sct</ScatterFile>')
out = out.replace('<useFile>0</useFile>', '<useFile>0</useFile>')
inc = ('../firmware;../../../Drivers/STM32H7xx_HAL_Driver/Inc;../../../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy;'
       '../../../Drivers/CMSIS/Device/ST/STM32H7xx/Include;../../../Drivers/CMSIS/Include')
out = re.sub(r'(<Cads>.*?<IncludePath>)[^<]*(</IncludePath>)', lambda m: m.group(1) + inc + m.group(2), out, count=1, flags=re.S)
out = out.replace('<IncludePath>../Drivers/CMSIS/Include</IncludePath>', '<IncludePath>../../../Drivers/CMSIS/Include</IncludePath>')
out = out.replace('<RunUserProg2>1</RunUserProg2>', '<RunUserProg2>0</RunUserProg2>')
# the first Cads belongs to the target options; sanity-check what we changed
assert '../../../Drivers/STM32H7xx_HAL_Driver/Inc' in out and 's288.sct' in out
(HERE / 'MDK-ARM/s288.uvprojx').write_text(out, encoding='utf-8')
(HERE / 'MDK-ARM/s288.sct').write_text(
    'LR_IROM1 0x08000000 0x00200000 {\n'
    '  ER_IROM1 0x08000000 0x00200000 {\n'
    '    *.o (RESET, +First)\n    *(InRoot$$Sections)\n    .ANY (+RO)\n    .ANY (+XO)\n  }\n'
    '  RW_AXI 0x24000000 0x00080000 {\n    .ANY (+RW +ZI)\n  }\n}\n', encoding='utf-8')
print('generated')
