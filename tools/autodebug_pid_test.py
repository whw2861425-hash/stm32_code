"""Bounded low/mid/high four-wheel PI bench, ONLY with wheels lifted and fixed.

AutoDebug owns build -> flash/halt -> open UART -> resume. All motion/STOP/CLEAR
uses actual UART frames. SWD sets telemetry units, reads configuration/parked
diagnostics and requests the final firmware idle token; it never commands motion.
The current PI gains, ramp and output limits are retained. Quality criteria are
reported separately from transport, safety and firmware-health acceptance.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import struct
import sys
import time
import traceback

from autodebug_motor_test import (ROOT, BinaryMonitor, MotorBench,
    AutoDebugConfig, AutoDebugEngine, SerialTestResult)
from motion_command import encode, encode_clear, encode_rpm
from pid_bench_metrics import phase_metrics


class PIDBench(MotorBench):
    def __init__(self, probe, monitor, output, repeats=2):
        super().__init__(probe, monitor, output)
        self.repeats = repeats
        self.cursor = 0
        self.last_receive = time.monotonic()
        self.transmissions, self.phases, self.configurations = [], [], []
        self.phase_rows = []

    def send(self, wire):
        if self.monitor._ser.write(wire) != len(wire):
            raise IOError('Short UART write')
        self.monitor._ser.flush()
        self.transmissions.append({'host_monotonic': time.monotonic(),
                                   'wire': wire.decode('ascii')})

    def collect(self, label):
        with self.monitor._lock:
            end = len(self.monitor.frames)
            frames = list(enumerate(self.monitor.frames[self.cursor:end], self.cursor))
        self.cursor = end
        now = time.monotonic()
        if frames:
            self.last_receive = now
        if now - self.last_receive > .4:
            raise AssertionError('UART telemetry stale for >400ms; stopping')
        rows = []
        for index, f in frames:
            row = {'phase': label, 'frame_index': index, 'time_s': f[0],
                   'target': [f[1+6*i] for i in range(4)],
                   'ramp': [f[2+6*i] for i in range(4)],
                   'raw_rpm': [f[3+6*i] for i in range(4)],
                   'filtered_rpm': [f[4+6*i] for i in range(4)],
                   'pwm': [f[5+6*i] for i in range(4)],
                   'integral': [f[6+6*i] for i in range(4)],
                   'faults': int(f[25]), 'mode': int(f[27]),
                   'voltage_v': f[28], 'voltage_valid': int(f[29]),
                   'distance_m': list(f[32:36])}
            self.rows.append(row)
            if row['faults']:
                raise AssertionError(f"Firmware fault {row['faults']} at {label}")
            if max(map(abs, row['raw_rpm'])) > 520:
                raise AssertionError(f'Encoder speed >520RPM at {label}')
            for ch, config in enumerate(self.configurations):
                if abs(row['pwm'][ch]) > config['output_limit_permille']:
                    raise AssertionError('Configured PWM limit exceeded')
            rows.append(row)
        return rows

    def phase(self, label, rpm, seconds):
        if not 0 < seconds <= 8 or type(rpm) is not int or abs(rpm) > 390:
            raise ValueError('Invalid bounded phase')
        self.collect('before_' + label)
        wire = encode_rpm(4, rpm) if rpm else encode(stop=True)
        rows, start, next_send = [], time.monotonic(), 0.
        first_match = None
        while time.monotonic() - start < seconds:
            now = time.monotonic()
            if now >= next_send:
                self.send(wire)
                next_send = now + .05
            for row in self.collect(label):
                if all(abs(v-rpm) < .002 for v in row['target']):
                    first_match = row['time_s'] if first_match is None else first_match
                    rows.append(row)
                elif now - start > .25:
                    raise AssertionError(f'{label}: target mismatch {row["target"]}')
            if now - start > .3 and first_match is None:
                raise AssertionError(f'{label}: no target acknowledgement in telemetry')
            time.sleep(.005)
        if len(rows) < max(10, seconds * 40):
            raise AssertionError(f'{label}: insufficient telemetry {len(rows)}')
        if rpm:
            tail = [r for r in rows if r['time_s'] >= rows[-1]['time_s'] - 1.]
            for ch in range(4):
                mean = statistics.mean(r['filtered_rpm'][ch] for r in tail)
                if mean * rpm <= 0 or abs(mean) < abs(rpm) * .4:
                    raise AssertionError(f'{label}: gross tracking failure, wheel {ch}: {mean}')
        else:
            last = rows[-1]
            if (last['mode'] != 0 or any(last['pwm']) or
                    max(map(abs, last['filtered_rpm'])) > 3):
                raise AssertionError(f'{label}: did not park: {last}')
        phase = {'label': label, 'rpm': rpm, 'requested_seconds': seconds,
                 'first_frame_index': rows[0]['frame_index'],
                 'last_frame_index': rows[-1]['frame_index'],
                 'board_start_s': rows[0]['time_s'], 'board_end_s': rows[-1]['time_s']}
        if rpm:
            phase['metrics'] = phase_metrics(rows, rpm)
        self.phases.append(phase)
        print(json.dumps({'phase': label, 'rpm': rpm, 'samples': len(rows),
            **({'mean_rpm': [round(w['mean_rpm_count_delta'], 3)
                             for w in phase['metrics']['wheels']],
                'quality_ok': phase['metrics']['quality_ok']} if rpm else {'parked': True})}),
            flush=True)
        return phase

    def run(self):
        passed, error, cleanup_error, parked = False, None, None, None
        try:
            # Wait for this boot, rather than reading uninitialized control
            # state or mistaking USB-UART pre-reset residue for fresh frames.
            self.wait(lambda: len(self.monitor.frames) >= 5 and
                      .08 <= self.monitor.frames[-1][0] <= 3., 4.)
            for ch in range(4):
                data = bytes(self.t.read_memory_block8(self.s['control'] + 16*ch, 16))
                kp, ki, slew, limit, sign = struct.unpack('<fffhb', data[:15])
                if (kp, ki, slew, limit) != (700., 370., 780., 1000):
                    raise AssertionError(f'Unexpected live configuration on wheel {ch}')
                self.configurations.append({'channel': ch, 'kp': kp, 'ki_per_10ms': ki,
                    'slew_rpm_s': slew, 'output_limit_permille': limit, 'encoder_sign': sign})
            self.put('g_telemetry_units', 0, '<B')
            self.put('g_telemetry_enabled', 1, '<B')
            self.put('g_telemetry_motion_enabled', 1, '<B')
            self.put('g_telemetry_pose_enabled', 1, '<B')
            # Drain startup/pre-reset frames before interpreting RPM units.
            self.send(encode(stop=True))
            time.sleep(.3)
            with self.monitor._lock:
                self.cursor = len(self.monitor.frames)
            self.last_receive = time.monotonic()
            self.phase('initial_STOP', 0, 1.2)
            self.send(encode_clear())
            self.phase('initial_CLEAR_parked', 0, .6)
            for repeat in range(1, self.repeats+1):
                for speed in (12, 30, 150, 300, 390):
                    for sign in (1, -1):
                        label = f'rep{repeat}_{sign*speed:+d}RPM'
                        self.phase(label, sign*speed, 6.)
                        self.phase(label + '_STOP', 0, 1.2)
            # Exercise the normal live-update path, including deceleration and
            # sign reversal without resetting the controller via STOP.
            for index, rpm in enumerate((30, 150, 300, 150, 30, -150, 150), 1):
                self.phase(f'continuous_{index}_{rpm:+d}RPM', rpm, 4.)
            self.phase('continuous_STOP', 0, 1.2)
            overruns = self.t.read32(self.s['g_rtos_stats']+8)
            if overruns:
                raise AssertionError(f'RTOS overruns={overruns}')
            self.record('RTOS_no_control_overrun', overruns=overruns)
            passed = True
        except BaseException as exc:
            error = str(exc)
            raise
        finally:
            try:
                self.send(encode(stop=True))
                self.phase('final_STOP', 0, 1.2)
                parked = self.rows[-1]
            except BaseException as exc:
                cleanup_error = str(exc)
            payload = {'completed': passed and cleanup_error is None,
                'error': error, 'cleanup_error': cleanup_error,
                'conditions': 'Four wheels lifted and fixed; user confirmed this session',
                'transport': 'USART2 PD5/PD6 115200 8N1; command period 50ms',
                'controller': 'Incremental PI; no derivative term; no firmware/gain changes',
                'configurations': self.configurations,
                'quality_criteria': 'Tail 2s count mean error <=max(1RPM,2%); '
                    '100ms count-speed std <=max(1.5RPM,3%); '
                    'display speed settles in max(1RPM,5%) with >=1s remaining',
                'limitations': 'Encoder-derived speeds; no external tachometer; 50Hz telemetry '
                    'does not resolve 1kHz control ripple; display filter attenuates peaks; '
                    'continuous deceleration peak includes previous operating speed; '
                    'bench quality criteria are engineering criteria, not a supplied specification; '
                    'no ground/load/trajectory acceptance',
                'quality_ok': passed and cleanup_error is None and
                    any('metrics' in p for p in self.phases) and all(p['metrics']['quality_ok']
                    for p in self.phases if 'metrics' in p),
                'checks': self.checks, 'phases': self.phases, 'final_parked': parked,
                'transmissions': self.transmissions, 'samples': self.rows}
            self.output.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
            if cleanup_error:
                raise RuntimeError('Final STOP/park verification failed: ' + cleanup_error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wheels-lifted', action='store_true', required=True)
    parser.add_argument('--repeats', type=int, choices=(1, 2), default=2)
    parser.add_argument('--output', default='tests/pid_bench_board_20261018.json')
    args = parser.parse_args()
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json':
        parser.error('Output must be a .json file within this project')
    if any(output.with_suffix(ext).exists() for ext in ('.json', '.csv', '.bin')):
        parser.error('Output exists; use a new name to preserve evidence')
    output.parent.mkdir(parents=True, exist_ok=True)
    config = AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    monitor = BinaryMonitor(config.serial)
    engine = AutoDebugEngine(config)
    engine.serial_mon = monitor
    original_wait = monitor.wait_for_result

    def wait_after_pid_checks(**kwargs):
        bench = PIDBench(engine.probe, monitor, output, args.repeats)
        try:
            bench.run()
        except BaseException as exc:
            traceback.print_exc()
            tb = traceback.extract_tb(exc.__traceback__)[-1]
            return SerialTestResult(False, False, f'[TEST FAILED] PI bench: {exc}',
                port=monitor.port, matched_keyword='[TEST FAILED]', assertion_error=str(exc),
                assert_file=tb.filename, assert_line=tb.lineno)
        bench.put('g_telemetry_enabled', 0, '<B')
        seq = (bench.u32('g_autodebug_report_request_seq') + 1) & 0xffffffff
        bench.put('g_autodebug_report_request_seq', seq)
        try:
            result = original_wait(**kwargs)
            if result.passed:
                assert bench.u32('g_autodebug_report_ack_seq') == seq
                assert bench.u32('g_autodebug_report_result') == 0
            return result
        finally:
            bench.put('g_telemetry_enabled', 1, '<B')

    monitor.wait_for_result = wait_after_pid_checks
    previous_report = ROOT/'MDK-ARM/diagnostic_report.json'
    if previous_report.exists():
        shutil.copyfile(previous_report, output.with_suffix('.previous_diagnostic.json'))
    try:
        result = engine.run_closed_loop(str(ROOT/'MDK-ARM/TB6612.uvprojx'))
        if result.report_path:
            shutil.copyfile(result.report_path, output.with_suffix('.diagnostic.json'))
        print(json.dumps({'status': result.final_status, 'exit_code': result.exit_code,
            'report_path': result.report_path, 'evidence': str(output)}, ensure_ascii=False))
        return result.exit_code
    finally:
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with monitor._lock:
            frames = list(monitor.frames)
        with output.with_suffix('.csv').open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(frames)
        hashes = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                  for path in (output, output.with_suffix('.csv'), output.with_suffix('.bin'),
                      ROOT/'MDK-ARM/TB6612/TB6612.hex', ROOT/'tools/autodebug_pid_test.py',
                      ROOT/'tools/pid_bench_metrics.py') if path.exists()}
        output.with_suffix('.sha256.json').write_text(json.dumps(hashes, indent=2), encoding='utf-8')


if __name__ == '__main__':
    sys.exit(main())
