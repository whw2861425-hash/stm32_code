"""Scratch: raw USART1 + DMA1 register snapshot (read-only, for the RX diagnosis)."""
from __future__ import annotations

import struct
import sys

from pyocd.core.helpers import ConnectHelper

PROBE = '005300515000000556305941'


def main() -> int:
    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=PROBE, target_override='stm32h743xx', frequency=200000)
    if session is None:
        print('no probe')
        return 2
    session.open()
    target = session.target

    def u32(addr: int) -> int:
        return struct.unpack('<I', bytes(target.read_memory_block8(addr, 4)))[0]

    def snap(label: str) -> None:
        usart = 0x40011000
        print(label)
        print('  USART1 CR1=%08x CR3=%08x ISR=%08x ICR=%08x RDR=%02x' % (
            u32(usart + 0x00), u32(usart + 0x08), u32(usart + 0x1C),
            u32(usart + 0x20), bytes(target.read_memory_block8(usart + 0x24, 1))[0]))
        print('  DMA1 LISR=%08x HISR=%08x' % (u32(0x40020000), u32(0x40020004)))
        for stream in range(3):
            base = 0x40020010 + 0x18 * stream
            print('  S%d CR=%08x NDTR=%d PAR=%08x M0AR=%08x' % (
                stream, u32(base), u32(base + 4), u32(base + 8), u32(base + 12)))

    snap('first')
    import time
    time.sleep(0.5)
    snap('second')
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
