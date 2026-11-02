"""Report whether the MCU is running: DHCSR, PC, and two live counters."""
from pathlib import Path
import json
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

DHCSR = 0xE000EDF0


def symbols():
    with (ROOT / 'MDK-ARM/TB6612/TB6612.axf').open('rb') as handle:
        table = ELFFile(handle).get_section_by_name('.symtab')
        return {item.name: item['st_value'] for item in table.iter_symbols()
                if item['st_info']['type'] == 'STT_OBJECT'}


def snapshot(t, s):
    dhcsr = t.read32(DHCSR)
    row = {
        'dhcsr': f'{dhcsr:08X}',
        'halted': bool(dhcsr & (1 << 17)),
        'reset_sticky': bool(dhcsr & (1 << 25)),
        'lockup': bool(dhcsr & (1 << 19)),
        'tx_frames': t.read32(s['g_rpi_tx_frames']),
        'rx_bytes': t.read32(s['g_uart1_rx_bytes']),
    }
    try:
        row['pc'] = f'{t.read_core_register("pc"):08X}'
    except Exception as exc:  # core running: PC is not readable
        row['pc'] = str(exc)
    return row


def main():
    session = ConnectHelper.session_with_chosen_probe(
        unique_id='005300515000000556305941', target_override='stm32h743xx',
        options={'connect_mode': 'attach', 'frequency': 200000,
                 'resume_on_disconnect': False, 'cache.enable_memory': False})
    if session is None:
        raise SystemExit('No probe')
    with session:
        t, s = session.target, symbols()
        first = snapshot(t, s)
        t.resume()
        time.sleep(1.0)
        after = snapshot(t, s)
        t.resume()
    print(json.dumps({'first': first, 'after_resume': after}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
