"""Encoder-based metrics for the bounded four-wheel PI bench (no hardware I/O)."""
import math
import statistics

PERIMETER_M = math.pi * .065
WHEELS = ('A_left_rear', 'B_right_rear', 'C_right_front', 'D_left_front')


def count_speed(first, last, channel):
    dt = last['time_s'] - first['time_s']
    if dt <= 0:
        raise ValueError('Encoder interval must have increasing board timestamps')
    return ((last['distance_m'][channel] - first['distance_m'][channel]) /
            PERIMETER_M * 60 / dt)


def settling_time(rows, channel, target, band, minimum_remaining=1.0):
    """Display-filter settling; a brief final crossing is not a settled response."""
    outside = [i for i, row in enumerate(rows)
               if abs(row['filtered_rpm'][channel] - target) > band]
    index = outside[-1] + 1 if outside else 0
    if index >= len(rows) or rows[-1]['time_s'] - rows[index]['time_s'] < minimum_remaining:
        return None
    return rows[index]['time_s'] - rows[0]['time_s']


def phase_metrics(rows, target, tail_seconds=2.0):
    if len(rows) < 50 or rows[-1]['time_s'] - rows[0]['time_s'] < 3:
        raise ValueError('Insufficient board telemetry for PI quality metrics')
    tail = [r for r in rows if r['time_s'] >= rows[-1]['time_s'] - tail_seconds]
    if tail[-1]['time_s'] - tail[0]['time_s'] < tail_seconds - .1:
        raise ValueError('Insufficient steady-state interval')
    result = []
    for ch, wheel in enumerate(WHEELS):
        mean = count_speed(tail[0], tail[-1], ch)
        # Non-overlapping >=100ms count intervals avoid relying on 1ms raw RPM
        # samples decimated to 50Hz. Use target-side timestamps throughout.
        bins, first = [], tail[0]
        for row in tail[1:]:
            if row['time_s'] - first['time_s'] >= .099:
                bins.append(count_speed(first, row, ch))
                first = row
        if len(bins) < 10:
            raise ValueError('Insufficient 100ms encoder intervals')
        ripple = statistics.pstdev(bins)
        tolerance = max(1., abs(target) * .02)
        ripple_limit = max(1.5, abs(target) * .03)
        # This is relative to the commanded step including the configured ramp.
        # Display filtering and 50Hz sampling can hide faster peaks.
        signed = [math.copysign(1, target) * r['filtered_rpm'][ch] for r in rows]
        peak = max(signed)
        settling = settling_time(rows, ch, target, max(1., abs(target) * .05))
        pwm = [r['pwm'][ch] for r in tail]
        result.append({
            'wheel': wheel, 'mean_rpm_count_delta': mean,
            'mean_error_rpm': mean - target,
            'mean_error_percent': (mean - target) / abs(target) * 100,
            'speed_100ms_std_rpm': ripple,
            'speed_100ms_peak_to_peak_rpm': max(bins) - min(bins),
            'filtered_peak_signed_rpm': peak,
            'filtered_overshoot_percent': max(0., peak - abs(target)) / abs(target) * 100,
            'filtered_settle_5pct_or_1rpm_s': settling,
            'tail_filtered_min_rpm': min(r['filtered_rpm'][ch] for r in tail),
            'tail_filtered_max_rpm': max(r['filtered_rpm'][ch] for r in tail),
            'tail_mean_pwm_permille': statistics.mean(pwm),
            'tail_pwm_peak_abs_permille': max(map(abs, pwm)),
            'tail_saturation_fraction': sum(abs(v) >= 999 for v in pwm) / len(pwm),
            'mean_error_limit_rpm': tolerance, 'ripple_std_limit_rpm': ripple_limit,
            'mean_tracking_ok': abs(mean - target) <= tolerance,
            'ripple_ok': ripple <= ripple_limit,
            'settled_with_1s_observation': settling is not None,
        })
    means = [r['mean_rpm_count_delta'] for r in result]
    return {'target_rpm': target, 'board_span_s': rows[-1]['time_s'] - rows[0]['time_s'],
            'samples': len(rows), 'tail_span_s': tail[-1]['time_s'] - tail[0]['time_s'],
            'four_wheel_mean_spread_rpm': max(means) - min(means),
            'wheels': result,
            'quality_ok': all(r['mean_tracking_ok'] and r['ripple_ok'] and
                              r['settled_with_1s_observation'] for r in result)}
