"""Offline ground-test motion limits and encoder-envelope checks."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from autodebug_ground_test import (body_delta, check_travel, validate_phase, wheel_targets,
                                   GroundSpeedGuard, GroundDirectionGuard, PERIMETER_M, faster_plan, short_plan,
                                   verify_stop_receive)


class GroundChecks(unittest.TestCase):
    def test_stop_preflight_requires_a_new_accepted_command(self):
        from types import SimpleNamespace
        from unittest.mock import Mock,patch
        import autodebug_ground_test as module
        bench=SimpleNamespace(u32=Mock(side_effect=[10,11]),send=Mock())
        with patch.object(module.time,'sleep',return_value=None):verify_stop_receive(bench)
        self.assertEqual(bench.send.call_args.args[0],b'$STOP*AF2E\r\n')
        bench=SimpleNamespace(u32=Mock(return_value=10),send=Mock())
        with patch.object(module.time,'sleep',return_value=None),patch.object(module.time,'monotonic',side_effect=[0,0,.2,1.1]):
            with self.assertRaisesRegex(RuntimeError,'STOP not acknowledged'):verify_stop_receive(bench)
        self.assertTrue(all(c.args[0]==b'$STOP*AF2E\r\n' for c in bench.send.call_args_list))
    def test_direction_guard_rejects_sustained_real_reverse(self):
        guard=GroundDirectionGuard([15]*4)
        with self.assertRaisesRegex(AssertionError,'Sustained opposite'):
            for i in range(30):
                t=i*.02;guard.observe({'time_s':t,'filtered_rpm':[-10]*4,
                    'distance_m':[-10/60*PERIMETER_M*t]*4})

    def test_direction_guard_ignores_one_short_reverse_spike(self):
        guard=GroundDirectionGuard([15]*4)
        for i in range(40):
            t=i*.02
            guard.observe({'time_s':t,'filtered_rpm':[-8 if 10<=i<=12 else 0]*4,
                'distance_m':[-.001 if i>=10 else 0]*4})

    def test_short_sequence_has_only_two_bounded_straight_legs(self):
        plan=short_plan();self.assertEqual(len(plan),2)
        self.assertEqual([p[1] for p in plan],[50,-50])
        for label,vx,vy,yaw,seconds in plan:
            self.assertEqual((vy,yaw,seconds),(0,0,2.))
            self.assertAlmostEqual(abs(vx)*seconds,100)
            self.assertTrue(validate_phase(vx,vy,yaw,seconds).startswith(b'$V,'))
    def test_single_raw_spike_does_not_stop_normal_count_speed(self):
        guard=GroundSpeedGuard()
        for i in range(30):
            t=i*.02
            row={'time_s':t,'phase':'test','raw_rpm':[106 if i==10 else 30]*4,
                 'filtered_rpm':[30]*4,'distance_m':[30/60*PERIMETER_M*t]*4}
            guard.observe(row)
        self.assertEqual(len(guard.raw_peaks),1)

    def test_sustained_fast_encoder_speed_still_stops(self):
        guard=GroundSpeedGuard()
        with self.assertRaisesRegex(AssertionError,'sustained'):
            for i in range(30):
                t=i*.02
                guard.observe({'time_s':t,'phase':'test','raw_rpm':[200]*4,
                    'filtered_rpm':[200]*4,'distance_m':[200/60*PERIMETER_M*t]*4})

    def test_translation_and_rotation_wheel_mapping(self):
        forward=wheel_targets(100,0,0)
        self.assertTrue(all(abs(v-forward[0])<1e-8 for v in forward))
        self.assertAlmostEqual(forward[0],29.38245,places=3)
        self.assertEqual([1 if v>0 else -1 for v in wheel_targets(0,60,0)],[-1,1,-1,1])
        self.assertEqual([1 if v>0 else -1 for v in wheel_targets(0,0,200)],[-1,-1,1,1])

    def test_new_layout_combined(self):
        delta = body_delta({'distance_m':[0]*4}, {'distance_m':[.10692,.02692,.17308,.09308]})
        self.assertAlmostEqual(delta['body_dx_m'], .1)
        self.assertAlmostEqual(delta['body_dy_m'], -.04)
        self.assertAlmostEqual(delta['yaw_rad'], .2)

    def test_unbounded_requests_rejected_before_motion(self):
        for values in ((151,0,0,2),(0,0,501,1),(30,0,0,7),(100,0,0,4),
                       (0,0,200,4),(30,0,100,2),(30.,0,0,2)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                validate_phase(*values)

    def test_faster_sequence_fits_uart_and_travel_limits(self):
        plan=faster_plan()
        self.assertEqual(len(plan),12)
        for label,vx,vy,yaw,seconds in plan:
            with self.subTest(label=label):
                wire=validate_phase(vx,vy,yaw,seconds)
                self.assertTrue(wire.startswith(b'$V,'))
                self.assertLessEqual(max(map(abs,wheel_targets(vx,vy,yaw))),45)
        self.assertEqual(max(abs(p[1]) for p in plan),150)
        self.assertEqual(max(abs(p[2]) for p in plan),150)
        self.assertEqual(max(abs(p[3]) for p in plan),500)

    def test_encoder_limits_include_wrong_axis_motion(self):
        origin={'distance_m':[0]*4}
        good={'distance_m':[.03]*4}
        self.assertAlmostEqual(body_delta(origin,good)['body_dx_m'],.03)
        check_travel(origin,good,30,0,0,1.5)
        with self.assertRaisesRegex(AssertionError,'translation'):
            check_travel(origin,{'distance_m':[.2,-.2,.2,-.2]},30,0,0,1.5)
        with self.assertRaisesRegex(AssertionError,'yaw'):
            check_travel(origin,{'distance_m':[-.1,-.1,.1,.1]},30,0,0,1.5)

    def test_probe_failure_still_stops_and_saves_raw_evidence(self):
        import json
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        import autodebug_ground_test as module
        tests_root=Path(__file__).resolve().parent
        with tempfile.TemporaryDirectory(dir=tests_root) as directory:
            folder=Path(directory).resolve()
            self.assertTrue(folder.is_relative_to(tests_root))
            output=folder/'failed.json'
            monitor=Mock(raw=bytearray(),frames=[])
            monitor.open.return_value=True
            probe=Mock()
            probe.open.return_value=False
            cfg=SimpleNamespace(serial=SimpleNamespace(port=None),debugger=SimpleNamespace())
            selected=SimpleNamespace(device='selected-device',description='mock USB',hwid='mock')
            argv=['ground','--ground-ready','--output',str(output)]
            with patch.object(sys,'argv',argv), \
                 patch.object(module.AutoDebugConfig,'load',return_value=cfg), \
                 patch.object(module,'select_serial_port',return_value=selected), \
                 patch.object(module,'BinaryMonitor',return_value=monitor), \
                 patch.object(module,'HardwareProbe',return_value=probe):
                with self.assertRaisesRegex(RuntimeError,'attach failed'):
                    module.main()
            self.assertGreaterEqual(monitor._ser.write.call_count,2)
            for call in monitor._ser.write.call_args_list:
                self.assertEqual(call.args[0],b'$STOP*AF2E\r\n')
            self.assertTrue(output.with_suffix('.bin').exists())
            self.assertIn('I40',output.with_suffix('.csv').read_text(encoding='utf-8'))
            hashes=json.loads(output.with_suffix('.sha256.json').read_text(encoding='utf-8'))
            self.assertIn('failed.bin',hashes)


if __name__ == '__main__':
    unittest.main()
