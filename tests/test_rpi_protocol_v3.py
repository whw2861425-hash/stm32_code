"""Offline checks against the v3.0 literal wire vectors."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from rpi_link_drive import SERVO_CDEG_UNKNOWN, StateParser, crc16, motion_frame, stop_frame, travel

MOTION = bytes.fromhex('AA 55 10 0C 01 01 64 00 EC FF CE FF 01 02 96 00 DA FD')
STATE = bytes.fromhex('AA 55 11 15 02 96 00 00 00 22 0B 00 00 6C EE FF FF 64 00 EC FF CE FF E0 2E 2A F5')
V2_STATE = bytes.fromhex('AA 55 11 17 02 01 96 00 00 00 22 0B 00 00 6C EE FF FF 64 00 EC FF CE FF 03 E0 2E 4E 9D')


def make_v4_state(seq=2, x=150, y=2850, yaw=-4500, vy=100, vx=-20, w=-50, mv=12000, stamp=123456, servo=9000):
    payload = struct.pack('<BiiihhhHIh', seq, x, y, yaw, vy, vx, w, mv, stamp, servo)
    body = bytes([0x11, len(payload)]) + payload
    return b'\xAA\x55' + body + struct.pack('<H', crc16(body))


STATE_V4 = make_v4_state()


class ProtocolV3Tests(unittest.TestCase):
    def test_start_interleaved(self):
        a = bytes.fromhex("AA 55 14 03 01 01 05 84 14")
        b = bytes.fromhex("AA 55 14 03 02 02 0A 34 E0")
        for cut in range(10):
            got = []
            parser = StateParser(on_start=lambda *fields: got.append(fields))
            states = parser.feed(a[:cut], 0) + parser.feed(a[cut:] + STATE_V4 + a + b + a[:-1] + b"0", 1)
            self.assertEqual(got, [(1, 1, 5), (1, 1, 5), (2, 2, 10)])
            self.assertEqual(len(states), 1)
            self.assertEqual(parser.crc_errors, 1)

    def test_official_motion_vector(self):
        self.assertEqual(motion_frame(1, 1, 100, -20, -50, 1, 2), MOTION)
        self.assertEqual(crc16(b'123456789'), 0x4B37)

    def test_official_state_vector(self):
        s, = StateParser().feed(STATE, 1.25)
        self.assertEqual((s.seq, s.x_mm, s.y_mm, s.yaw_cdeg), (2, 150, 2850, -4500))
        self.assertEqual((s.v_y_mm_s, s.v_x_mm_s, s.omega_mrad_s, s.voltage_mv), (100, -20, -50, 12000))
        self.assertEqual((s.stamp_ms, s.servo_cdeg), (0, SERVO_CDEG_UNKNOWN))
        for removed in ('mode', 'flags', 'gimbal_deg'):
            self.assertFalse(hasattr(s, removed))

    def test_v4_state_vector_and_unknown_servo(self):
        self.assertEqual(len(STATE_V4), 33)
        s, = StateParser().feed(STATE_V4, 2.5)
        self.assertEqual((s.seq, s.x_mm, s.y_mm, s.yaw_cdeg), (2, 150, 2850, -4500))
        self.assertEqual((s.v_y_mm_s, s.v_x_mm_s, s.omega_mrad_s, s.voltage_mv), (100, -20, -50, 12000))
        self.assertEqual((s.stamp_ms, s.servo_cdeg), (123456, 9000))
        home, = StateParser().feed(make_v4_state(servo=0), 2.55)
        self.assertEqual(home.servo_cdeg, 0)
        lo, = StateParser().feed(make_v4_state(servo=-15000), 2.56)
        self.assertEqual(lo.servo_cdeg, -15000)
        hi, = StateParser().feed(make_v4_state(servo=15000), 2.57)
        self.assertEqual(hi.servo_cdeg, 15000)
        u, = StateParser().feed(make_v4_state(stamp=999, servo=SERVO_CDEG_UNKNOWN), 2.6)
        self.assertEqual((u.stamp_ms, u.servo_cdeg), (999, 0x7FFF))

    def test_every_split_and_coalescing(self):
        for at in range(len(STATE)+1):
            p = StateParser()
            out = p.feed(STATE[:at], 0) + p.feed(STATE[at:]+STATE, 1)
            self.assertEqual(len(out), 2)
        p = StateParser()
        self.assertEqual(sum(len(p.feed(bytes([b]), 0)) for b in STATE), 1)

    def test_bad_unknown_header_drops_one_byte(self):
        # A CRC-bad unknown envelope must not swallow an embedded valid state.
        outer = b'\xaa\x55\x99\x20\x00' + STATE + b'\x00'*6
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

    def test_rejects_v2_state_and_recovers(self):
        p = StateParser()
        self.assertEqual(len(p.feed(V2_STATE + STATE, 0)), 1)
        self.assertEqual(p.length_errors, 1)

    def test_signed_axes_and_stop(self):
        for mode in (-1, 2, 3, 255):
            with self.assertRaises(ValueError):
                motion_frame(0, mode, 100, 0, 0)
        raw = motion_frame(256, 1, -30000, 30000, -30000, 2, 2)
        self.assertEqual(struct.unpack('<BBhhhBBh', raw[4:-2]), (0, 1, -30000, 30000, -30000, 2, 2, 150))
        self.assertEqual(struct.unpack('<BBhhhBBh', stop_frame(255)[4:-2]), (255, 0, 0, 0, 0, 0, 0, 150))
        self.assertEqual(motion_frame(255, 0, 32767, -32768, 100), stop_frame(255))
        with self.assertRaises(ValueError):
            motion_frame(0, 1, 30001, 0, 0)
        self.assertEqual(struct.unpack_from('<h', motion_frame(0, 0, 0, 0, 0, gimbal_deg=-1), 14)[0], 0)
        self.assertEqual(struct.unpack_from('<h', motion_frame(0, 0, 0, 0, 0, gimbal_deg=301), 14)[0], 300)

    def test_travel_uses_v3_forward_field(self):
        a, = StateParser().feed(STATE, 0)
        b, = StateParser().feed(STATE, 1)
        b.x_mm += 100
        result = travel([a, b])
        self.assertEqual((result['dx_mm'], result['dy_mm'], result['mean_v_y_mm_s']), (100, 0, 100))


if __name__ == '__main__':
    unittest.main()
