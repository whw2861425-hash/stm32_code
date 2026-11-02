"""Scratch: read AppRTOSStats fields over SWD (twice, to see which loops advance)."""
from __future__ import annotations

import struct
import sys
import time
from pathlib import Path

from pyocd.core.helpers import ConnectHelper
from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection

ROOT = Path(__file__).resolve().parent.parent
ELF = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
PROBE = '005300515000000556305941'

FIELDS = ['sample_seq', 'completed_seq', 'overruns', 'control_cycles', 'control_max_cycles',
          'latency_max_cycles', 'control_stack_words', 'communication_stack_words',
          'service_stack_words', 'core_clock_hz', 'stack_sample_ms', 'stack_samples',
          'service_cycles', 'service_max_cycles', 'service_runs', 'background_cycles',
          'background_max_cycles', 'background_runs']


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

    base = syms['g_rtos_stats']
    target.resume()
    time.sleep(0.3)
    first = {name: u32(base + 4 * index) for index, name in enumerate(FIELDS)}
    time.sleep(1.0)
    second = {name: u32(base + 4 * index) for index, name in enumerate(FIELDS)}
    target.resume()
    for name in FIELDS:
        print('%-24s %10d -> %10d  (+%d)' % (name, first[name], second[name],
                                             second[name] - first[name]))
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
