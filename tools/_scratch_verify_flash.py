"""Scratch: compare the flash image against the ELF loadable segments (read-only)."""
from __future__ import annotations

import sys
from pathlib import Path

from pyocd.core.helpers import ConnectHelper
from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parent.parent
ELF = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
PROBE = '005300515000000556305941'


def main() -> int:
    with ELF.open('rb') as handle:
        file = ELFFile(handle)
        segments = []
        for program in file.iter_segments():
            if program['p_type'] != 'PT_LOAD':
                continue
            address = program['p_paddr']
            if not 0x08000000 <= address < 0x08200000:
                continue
            segments.append((address, bytes(program.data())))
    print('flash segments: %d, %d bytes' % (len(segments), sum(len(d) for _, d in segments)))

    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=PROBE, target_override='stm32h743xx', frequency=200000)
    if session is None:
        print('no probe')
        return 2
    session.open()
    target = session.target
    mismatched = 0
    for address, expected in segments:
        actual = bytes(target.read_memory_block8(address, len(expected)))
        if actual != expected:
            mismatched += 1
            for index, (want, got) in enumerate(zip(expected, actual)):
                if want != got:
                    print('MISMATCH at %08x: elf=%02x flash=%02x' % (address + index, want, got))
                    break
    print('segments mismatched: %d' % mismatched)
    target.resume()
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
