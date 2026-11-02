"""Scratch: listen on the VCP at several baud rates and report frame evidence."""
from __future__ import annotations

import sys
import time

import serial

PORT = 'COM3'


def probe(baud: int, seconds: float) -> tuple[int, int, str]:
    with serial.Serial(PORT, baud, timeout=0) as ser:
        ser.dtr = False
        ser.rts = False
        time.sleep(0.1)
        deadline = time.time() + seconds
        data = bytearray()
        while time.time() < deadline:
            chunk = ser.read(4096)
            if chunk:
                data.extend(chunk)
    frames = data.count(b'\xaa\x55')
    sample = data[:24].hex(' ')
    return len(data), frames, sample


def main() -> int:
    for baud in (921600, 1843200, 460800, 230400, 115200):
        count, frames, sample = probe(baud, 1.2)
        print('baud %7d: %5d bytes, %3d AA55 markers, head=[%s]' % (baud, count, frames, sample))
    return 0


if __name__ == '__main__':
    sys.exit(main())
