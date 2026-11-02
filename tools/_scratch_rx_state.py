"""Scratch: locate hdmarx in huart1 and dump the RX state machine fields (read-only)."""
from __future__ import annotations

import struct
import sys
from pathlib import Path

from pyocd.core.helpers import ConnectHelper
from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection

ROOT = Path(__file__).resolve().parent.parent
ELF = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
PROBE = '005300515000000556305941'


def symbols(path: Path) -> dict[str, int]:
    with path.open('rb') as handle:
        file = ELFFile(handle)
        for section in file.iter_sections():
            if isinstance(section, SymbolTableSection):
                return {s.name: s['st_value'] for s in section.iter_symbols()
                        if s['st_info']['type'] == 'STT_OBJECT' and s['st_value']}
    return {}


def main() -> int:
    syms = symbols(ELF)
    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=PROBE, target_override='stm32h743xx', frequency=200000)
    if session is None:
        print('no probe')
        return 2
    session.open()
    target = session.target

    def u32(addr: int) -> int:
        return struct.unpack('<I', bytes(target.read_memory_block8(addr, 4)))[0]

    huart1 = syms['huart1']
    print('huart1 @ %08x' % huart1)
    for offset in range(0, 128, 4):
        value = u32(huart1 + offset)
        if 0x20000000 <= value < 0x24000000:
            try:
                first = u32(value)
            except Exception:
                continue
            if first == 0x400200A0:
                print('  hdmarx at +%d -> %08x (Instance=DMA1_Stream2)' % (offset, value))
                for inner in range(0, 64, 4):
                    word = u32(value + inner)
                    if 1 <= word <= 8:
                        print('    dma +%d = %d' % (inner, word))
            elif first in (0x40020010, 0x40020028, 0x40011000, 0x40004400):
                print('  handle? +%d -> %08x first=%08x' % (offset, value, first))
        if 1 <= value <= 8:
            print('  small value at +%d = %d' % (offset, value))

    for name in ('rx_faulted', 'rx_head', 'rx_tail', 'rx_available', 'last_poll_ms',
                 'g_uart1_rx_bytes', 'g_uart1_rx_errors', 'g_uart1_rx_poll_gaps',
                 'g_uart1_rx_gap_epoch'):
        if name in syms:
            print('%s = %d' % (name, u32(syms[name])))
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
