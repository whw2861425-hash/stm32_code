"""Scratch: inspect USART1 + DMA1_Stream2 state while the Pi is sending."""
from pathlib import Path
import json
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

USART1 = 0x40011000
DMA1_S2 = 0x40020040   # DMA1 base 0x40020000, stream2 at 0x10 + 2*0x18
DMAMUX1_C2 = 0x40020804

NAMES = {
    'dma_cr': DMA1_S2 + 0x00, 'dma_ndtr': DMA1_S2 + 0x04,
    'dma_par': DMA1_S2 + 0x08, 'dma_m0ar': DMA1_S2 + 0x0C,
    'dmamux_c2': DMAMUX1_C2,
    'usart_cr1': USART1 + 0x00, 'usart_cr3': USART1 + 0x14,
    'usart_isr': USART1 + 0x1C, 'usart_rdr': USART1 + 0x24,
}


def syms():
    with (ROOT / 'MDK-ARM/TB6612/TB6612.axf').open('rb') as fh:
        elf = ELFFile(fh)
        tab = elf.get_section_by_name('.symtab')
        return {s.name: s['st_value'] for s in tab.iter_symbols()
                if s['st_info']['type'] == 'STT_OBJECT'}


def main():
    s = syms()
    session = ConnectHelper.session_with_chosen_probe(
        unique_id='005300515000000556305941', target_override='stm32h743xx',
        options={'connect_mode': 'attach', 'frequency': 200000,
                 'resume_on_disconnect': False, 'cache.enable_memory': False})
    if session is None:
        raise SystemExit('no probe')
    with session:
        t = session.target
        t.write_memory_block8(s['g_motor_clear_request'], b'\x01\x00\x00\x00')
        t.flush()
        t.resume()
        time.sleep(0.3)
        def snap():
            d = {n: t.read32(a) for n, a in NAMES.items()}
            d['rx_bytes'] = t.read32(s['g_uart1_rx_bytes'])
            d['rx_errors'] = t.read32(s['g_uart1_rx_errors'])
            d['gap_epoch'] = t.read32(s['g_uart1_rx_gap_epoch'])
            d['last_error'] = t.read32(s['g_uart1_last_error'])
            d['buf16'] = bytes(t.read_memory_block8(0x24000040, 16)).hex(' ')
            return d
        a = snap()
        time.sleep(1.0)
        b = snap()
        t.resume()
    print('first :', json.dumps(a))
    print('second:', json.dumps(b))
    print('delta :', json.dumps({k: b[k] - a[k] for k in a if isinstance(a[k], int)}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
