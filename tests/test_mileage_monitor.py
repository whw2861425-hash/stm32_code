import binascii
from collections import deque
import csv
import io
from pathlib import Path
import queue
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from mileage_monitor import MileageMonitor, MileageReader, MileageSample, MileageStream
from motion_command import frame
from record_mileage import FIELDS


def wire(payload=b'ODOM,1234,0.15,2.85,-0.785398,3.25,-0.8,10,1,1'):
    return payload + f'*{binascii.crc_hqx(payload, 0xffff):04X}\r\n'.encode()


class MonitorTests(unittest.TestCase):
    def test_coordinates_match_firmware_csv_axes(self):
        sample = MileageStream().feed(wire())[0]
        self.assertEqual((sample.forward, sample.left), (2.85, -.15))
        self.assertAlmostEqual(sample.yaw, -.785398)
        self.assertEqual(sample.tick, 1234)

    def test_fragments_binary_prefix_and_header(self):
        parser = MileageStream()
        data = b'\x00\x80\xff\n#ODOM,time_ms,header\r\n' + wire()
        records = []
        for byte in data:
            records.extend(parser.feed(bytes([byte])))
        self.assertEqual(len(records), 1)
        self.assertEqual(parser.errors, 0)

    def test_integer_equivalent_values_supported_by_existing_decoder(self):
        sample = MileageStream().feed(wire(
            b'ODOM,1e3,0.15,2.85,0,0,0,1e1,1.0,1.0'))[0]
        self.assertEqual(sample.tick, 1000)
        self.assertEqual(sample.flags, 1)
        self.assertTrue(sample.valid)

    def test_crc_error_resynchronizes_and_buffer_is_bounded(self):
        parser = MileageStream()
        damaged = wire().replace(b'0.15', b'0.16')
        records = parser.feed(damaged + b'junk' + wire())
        self.assertEqual(len(records), 1)
        self.assertEqual(parser.errors, 1)
        parser.feed(b'x' * 100000)
        self.assertLessEqual(len(parser.buffer), 256)
        self.assertEqual(len(parser.feed(wire())), 1)

    def test_reader_only_sends_logging_commands_and_deasserts_reset_lines(self):
        reader = MileageReader('selected-device', queue.Queue(), queue.Queue())

        class FakePort:
            is_open = False
            in_waiting = len(wire())

            def __init__(self, **kwargs):
                self.writes = []
                self.closed = False

            def open(self):
                self.assert_reset = self.dtr is False and self.rts is False
                self.is_open = True

            def read(self, size):
                reader.stop_requested.set()
                return wire()

            def write(self, data):
                self.writes.append(data)
                return len(data)

            def close(self):
                self.closed = True
                self.is_open = False

        port = FakePort()
        with patch('serial.Serial', return_value=port):
            reader.read_serial()
        self.assertTrue(port.assert_reset)
        self.assertEqual(port.port, 'selected-device')
        self.assertEqual(port.writes, [frame('LOG,1'), frame('LOG,0')])
        self.assertTrue(port.closed)
        self.assertEqual(reader.samples.qsize(), 1)

    def test_reader_reports_unplug_and_finishes(self):
        reader = MileageReader('disconnected-device', queue.Queue(), queue.Queue())
        with patch('serial.Serial', side_effect=OSError('test unplug')):
            reader.run()
        self.assertEqual(reader.events.get(), ('error', 'test unplug'))
        self.assertEqual(reader.events.get()[0], 'done')

    def test_replay_checks_crc_without_opening_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'wire.bin'
            path.write_bytes(wire())
            reader = MileageReader(None, queue.Queue(), queue.Queue(), path)
            reader.run()
        self.assertEqual(reader.samples.qsize(), 1)
        self.assertEqual(reader.events.get()[0], 'connected')
        self.assertEqual(reader.events.get(), ('done', '回放结束'))

    def test_csv_keeps_wire_fields_and_restart_breaks_trajectory(self):
        monitor = object.__new__(MileageMonitor)
        monitor.last_sample = None
        monitor.track = deque(maxlen=100)
        monitor.arrivals = deque()
        monitor.total = 0
        monitor.recorded = 0
        monitor.csv_file = io.StringIO()
        monitor.csv_writer = csv.writer(monitor.csv_file)
        monitor.csv_writer.writerow(('host_utc',) + FIELDS)
        first = MileageStream().feed(wire())[0]
        monitor.accept(1, first, 0)
        restarted = MileageSample(('10', '0', '0', '0', '0', '0', '4294967295', '2', '1'))
        monitor.accept(2, restarted, 0)
        rows = list(csv.reader(io.StringIO(monitor.csv_file.getvalue())))
        self.assertEqual(rows[1][1:], list(first.values))
        self.assertEqual(monitor.recorded, 2)
        self.assertIn(None, monitor.track)
        self.assertEqual(monitor.track[-1], (0, 0, 0))


if __name__ == '__main__':
    unittest.main()
