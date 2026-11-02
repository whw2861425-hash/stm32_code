"""Offline validation of metrics and safety exits; not physical PI evidence."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from pid_bench_metrics import PERIMETER_M, count_speed, phase_metrics, settling_time


def constant_rows(rpm=150):
    return [{'time_s': i*.02, 'distance_m': [rpm/60*PERIMETER_M*i*.02]*4,
             'filtered_rpm': [rpm]*4, 'pwm': [rpm]*4} for i in range(301)]


class MetricsTests(unittest.TestCase):
    def test_forward_and_reverse_count_means(self):
        for rpm in (12, -12, 30, -30, 150, -150, 300, -300, 390, -390):
            with self.subTest(rpm=rpm):
                metrics = phase_metrics(constant_rows(rpm), rpm)
                self.assertTrue(metrics['quality_ok'])
                for wheel in metrics['wheels']:
                    self.assertAlmostEqual(wheel['mean_rpm_count_delta'], rpm, places=8)
                    self.assertEqual(wheel['filtered_overshoot_percent'], 0)

    def test_count_speed_detects_ripple_hidden_by_display_filter(self):
        rows = constant_rows(30)
        for row in rows:
            t = row['time_s']
            # True speed 30 + 10*cos(2*pi*2*t); displayed speed remains 30.
            distance = PERIMETER_M/60*(30*t + 10/(4*math.pi)*math.sin(4*math.pi*t))
            row['distance_m'] = [distance]*4
        metrics = phase_metrics(rows, 30)
        self.assertFalse(metrics['quality_ok'])
        self.assertTrue(metrics['wheels'][0]['mean_tracking_ok'])
        self.assertFalse(metrics['wheels'][0]['ripple_ok'])

    def test_final_crossing_is_not_settled(self):
        rows = constant_rows()
        for row in rows[:-5]:
            row['filtered_rpm'] = [100]*4
        self.assertIsNone(settling_time(rows, 0, 150, 7.5))
        self.assertFalse(phase_metrics(rows, 150)['quality_ok'])

    def test_rejects_nonincreasing_or_short_intervals(self):
        rows = constant_rows()
        with self.assertRaises(ValueError):
            count_speed(rows[0], rows[0], 0)
        with self.assertRaises(ValueError):
            phase_metrics(rows[:20], 150)


class SafetyTests(unittest.TestCase):
    def test_fresh_uart_fault_or_overspeed_aborts_collection(self):
        from autodebug_pid_test import PIDBench
        from types import SimpleNamespace
        import threading
        import time
        for fault, speed in ((1, 30), (0, 521)):
            with self.subTest(fault=fault, speed=speed):
                frame = [0.] * 41
                frame[25], frame[3] = fault, speed
                bench = PIDBench.__new__(PIDBench)
                bench.monitor = SimpleNamespace(_lock=threading.Lock(), frames=[frame])
                bench.cursor, bench.rows, bench.configurations = 0, [], []
                bench.last_receive = time.monotonic()
                with self.assertRaises(AssertionError):
                    bench.collect('unsafe')

    def test_missing_uart_telemetry_aborts_collection(self):
        from autodebug_pid_test import PIDBench
        from types import SimpleNamespace
        import threading
        import time
        bench = PIDBench.__new__(PIDBench)
        bench.monitor = SimpleNamespace(_lock=threading.Lock(), frames=[])
        bench.cursor, bench.rows, bench.configurations = 0, [], []
        bench.last_receive = time.monotonic() - 1
        with self.assertRaisesRegex(AssertionError, 'stale'):
            bench.collect('missing')

    def test_invalid_phase_is_rejected_before_uart(self):
        from autodebug_pid_test import PIDBench
        bench = PIDBench.__new__(PIDBench)
        bench.collect = lambda label: self.fail('must validate before collection or UART')
        for rpm, seconds in ((391, 6), (30, 0), (30, 9), (30.0, 6)):
            with self.assertRaises(ValueError):
                bench.phase('invalid', rpm, seconds)

    def test_early_failure_still_sends_stop_and_records_failure(self):
        from autodebug_pid_test import PIDBench
        from motion_command import encode
        import json
        from types import SimpleNamespace
        bench = PIDBench.__new__(PIDBench)
        bench.configurations, bench.rows, bench.phases = [], [], []
        bench.checks, bench.transmissions = [], []
        bench.s = {'control': 0}
        saved = []
        bench.output = SimpleNamespace(write_text=lambda value, **kwargs: saved.append(value))
        bench.wait = lambda *args: None
        def broken_read(*args):
            raise OSError('probe disconnected')
        bench.t = SimpleNamespace(read_memory_block8=broken_read)
        writes = []
        bench.send = writes.append
        def final_phase(label, rpm, seconds):
            self.assertEqual((label, rpm), ('final_STOP', 0))
            bench.rows.append({'mode': 0, 'pwm': [0]*4})
        bench.phase = final_phase
        with self.assertRaisesRegex(OSError, 'probe disconnected'):
            bench.run()
        self.assertEqual(writes, [encode(stop=True)])
        result = json.loads(saved[0])
        self.assertFalse(result['completed'])
        self.assertFalse(result['quality_ok'])
        self.assertIn('probe disconnected', result['error'])


if __name__ == '__main__':
    unittest.main()
