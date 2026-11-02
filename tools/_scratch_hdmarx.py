"""Scratch: locate the RX DMA handle and the UART state fields by scanning RAM (read-only)."""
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

    raw = bytes(target.read_memory_block8(0x24000000, 0x2000))
    found = []
    for offset in range(0, len(raw) - 3, 4):
        value = struct.unpack_from('<I', raw, offset)[0]
        if value == 0x40020040:
            found.append(0x24000000 + offset)
    print('DMA1_Stream2 instance words at:', ['%08x' % a for a in found])

    huart1 = syms['huart1']
    for handle in found:
        for offset in range(0, 96, 4):
            if u32(huart1 + offset) == handle:
                print('huart1+%d = hdmarx %08x' % (offset, handle))
                print('  Lock=%d gState=%d RxState=%d ErrorCode=0x%x' % (
                    u32(huart1 + offset + 4), u32(huart1 + offset + 8),
                    u32(huart1 + offset + 12), u32(huart1 + offset + 16)))
                for inner in (40, 44):
                    print('  dma+%d = %d' % (inner, u32(handle + inner)))
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
