"""Independent known-motion checks for encoder-only report calculations."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from ground_dynamics_metrics import body_delta, intervals, pulse_metrics, steady_metrics


class GroundDynamicsMetricChecks(unittest.TestCase):
    def test_reoriented_capture_changes_yaw_without_reinterpreting_legacy_records(self):
        speeds = [.1076, -.1076, -.1076, .1076]
        rows = [{'time_s': i / 50,
                 'distance_m': [v * i / 50 for v in speeds]} for i in range(51)]
        self.assertAlmostEqual(body_delta(rows[0], rows[-1], yaw_sign=-1)['yaw_rad'], .5)
        self.assertAlmostEqual(body_delta(rows[0], rows[-1])['yaw_rad'], -.5)
        for item in intervals(rows, yaw_sign=-1):
            self.assertAlmostEqual(item['yaw_rad_s'], .5)

    def test_body_translation_and_rotation_from_known_wheel_travel(self):
        zero = {'distance_m': [0.] * 4}
        for wheel_speeds, vx, vy, yaw in (
                ([.15] * 4, 150., 0., 0.),
                ([-.15] * 4, -150., 0., 0.),
                ([.1, -.1, .1, -.1], 0., 100., 0.),
                ([-.1076, .1076, .1076, -.1076], 0., 0., .5)):
            rows = [{'time_s': i / 50,
                     'distance_m': [v * i / 50 for v in wheel_speeds]}
                    for i in range(51)]
            for b in intervals(rows):
                self.assertAlmostEqual(b['vx_mm_s'], vx)
                self.assertAlmostEqual(b['vy_mm_s'], vy)
                self.assertAlmostEqual(b['yaw_rad_s'], yaw)
            delta = body_delta(zero, rows[-1])
            self.assertAlmostEqual(delta['body_dx_m'] * 1000, vx)
            self.assertAlmostEqual(delta['body_dy_m'] * 1000, vy)
            self.assertAlmostEqual(delta['yaw_rad'], yaw)

    def test_steady_window_excludes_slow_startup_in_both_directions(self):
        for sign in (1, -1):
            rows = [{'frame_index': i, 'time_s': i / 50,
                     'distance_m': [sign * (.05 * min(i / 50, 3) +
                                           .15 * max(i / 50 - 3, 0))] * 4,
                     'pwm': [sign * 100] * 4} for i in range(601)]
            phase = {'label': 'known', 'vx_mm_s': sign * 150,
                     'expected_rpm': [sign * .15 / (math.pi * .065) * 60] * 4,
                     'first_frame_index': 0, 'last_frame_index': 600,
                     'encoder_motion_after_STOP': body_delta(rows[0], rows[-1])}
            result = steady_metrics({'samples': rows, 'phases': [phase]})[0]
            self.assertAlmostEqual(result['steady_mean_encoder_mm_s'], sign * 150)
            self.assertAlmostEqual(result['body_100ms_std_mm_s'], 0)
            self.assertAlmostEqual(result['steady_window_s'], 9)
            self.assertEqual(result['steady_pwm_cap_samples'], 0)

    def test_pulse_repeatability_and_coast_are_direction_normalized(self):
        capture = {'samples': [], 'phases': []}
        for sign in (1, -1):
            for repeat, travel_mm in enumerate((20, 22, 24)):
                index = len(capture['samples'])
                label = f'{sign}_{repeat}'
                for dt, distance, mode, target in (
                        (0., 0., 1, sign * 44.),
                        (.4, sign * (travel_mm - 6) / 1000, 1, sign * 44.),
                        (.5, sign * (travel_mm - 4) / 1000, 0, 0.),
                        (1.7, sign * travel_mm / 1000, 0, 0.)):
                    capture['samples'].append({'frame_index': len(capture['samples']),
                        'time_s': index + dt, 'distance_m': [distance] * 4,
                        'mode': mode, 'target': [target] * 4})
                capture['phases'].extend([
                    {'label': label, 'vx_mm_s': sign * 150, 'requested_seconds': .5,
                     'expected_rpm': [sign * 44.] * 4,
                     'first_frame_index': index, 'last_frame_index': index + 1,
                     'encoder_motion_after_STOP': {'body_dx_m': sign * travel_mm / 1000,
                                                  'body_dy_m': 0., 'yaw_rad': 0.}},
                    {'label': label + '_STOP', 'first_frame_index': index + 2,
                     'last_frame_index': index + 3}])
        result = pulse_metrics(capture)
        for group in result['groups']:
            self.assertEqual(group['repeats'], 3)
            self.assertAlmostEqual(group['mean_encoder_progress_mm'], 22)
            self.assertAlmostEqual(group['sample_std_encoder_progress_mm'], 2)
            self.assertAlmostEqual(group['mean_encoder_shortfall_mm'], 53)
            self.assertAlmostEqual(group['mean_net_encoder_coast_mm'], 4)
            self.assertAlmostEqual(group['min_active_target_s'], .5)
            self.assertAlmostEqual(group['max_active_target_s'], .5)


if __name__ == '__main__':
    unittest.main()
