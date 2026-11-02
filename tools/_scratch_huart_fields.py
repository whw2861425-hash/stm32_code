"""Scratch: dump huart1 fields at the HAL v-struct offsets (read-only)."""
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

    base = syms['huart1']
    for offset in range(124, 152, 4):
        value = u32(base + offset)
        print('huart1+%3d = %08x (%d)' % (offset, value, value))
    faulted = struct.unpack('<B', bytes(target.read_memory_block8(syms['rx_faulted'], 1)))[0]
    print('rx_faulted = %d' % faulted)
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
