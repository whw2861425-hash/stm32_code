"""Offline checks against the user's v2.0 literal wire vectors; no serial I/O."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from rpi_link_drive import StateParser, crc16, motion_frame, stop_frame, travel

MOTION = bytes.fromhex('AA 55 10 0A 01 01 64 00 EC FF CE FF 01 01 13 9B')
STATE = bytes.fromhex('AA 55 11 17 02 01 96 00 00 00 22 0B 00 00 6C EE FF FF 64 00 EC FF CE FF 03 E0 2E 4E 9D')


class ProtocolV2Tests(unittest.TestCase):
    def test_official_motion_vector(self):
        self.assertEqual(motion_frame(1, 1, 100, -20, -50, 1, 1), MOTION)
        self.assertEqual(crc16(b'123456789'), 0x4B37)

    def test_official_state_vector(self):
        s, = StateParser().feed(STATE, 1.25)
        self.assertEqual((s.seq, s.mode, s.x_mm, s.y_mm, s.yaw_cdeg), (2, 1, 150, 2850, -4500))
        self.assertEqual((s.v_y_mm_s, s.v_x_mm_s, s.omega_mrad_s, s.flags, s.voltage_mv), (100, -20, -50, 3, 12000))
        self.assertFalse(hasattr(s, 'current_ma'))

    def test_every_split_and_coalescing(self):
        for at in range(len(STATE)+1):
            p = StateParser()
            out = p.feed(STATE[:at], 0) + p.feed(STATE[at:]+STATE, 1)
            self.assertEqual(len(out), 2)
        p = StateParser()
        self.assertEqual(sum(len(p.feed(bytes([b]), 0)) for b in STATE), 1)

    def test_bad_unknown_header_drops_one_byte(self):
        # A CRC-bad unknown envelope must not swallow an embedded valid state.
        outer = b'\xaa\x55\x99\x20\x00' + STATE + b'\x00'*4
        p = StateParser()
        out = p.feed(outer, 0)
        self.assertEqual(len(out), 1)
        self.assertGreater(p.crc_errors, 0)

    def test_unknown_valid_and_oversize(self):
        body = b'\x99\x03abc'
        unknown = b'\xaa\x55' + body + struct.pack('<H', crc16(body))
        p = StateParser()
        self.assertEqual(len(p.feed(b'\x00\xaa\xaa\x55\x11\x41'+unknown+STATE, 0)), 1)
        self.assertEqual(p.length_errors, 1)

    def test_signed_axes_and_stop(self):
        raw = motion_frame(256, 3, -30000, 30000, -30000, 2, 2)
        self.assertEqual(struct.unpack('<BBhhhBB', raw[4:-2]), (0, 3, -30000, 30000, -30000, 2, 2))
        self.assertEqual(struct.unpack('<BBhhhBB', stop_frame(255)[4:-2]), (255, 0, 0, 0, 0, 0, 0))

    def test_travel_uses_v2_forward_field(self):
        a, = StateParser().feed(STATE, 0)
        b, = StateParser().feed(STATE, 1)
        b.x_mm += 100
        result = travel([a, b])
        self.assertEqual((result['dx_mm'], result['dy_mm'], result['mean_v_y_mm_s']), (100, 0, 100))


if __name__ == '__main__':
    unittest.main()
