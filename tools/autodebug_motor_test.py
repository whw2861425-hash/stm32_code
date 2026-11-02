"""Bounded bench acceptance using the installed STM32 AutoDebug engine.

The engine owns build/flash/halt/listen/resume. SWD requests use the production
mailboxes while the CPU runs; no core halt is used during motion. Default boot
still has zero targets. Run only with the four wheels lifted, as agreed.
"""
import argparse
import binascii
import json
import math
from pathlib import Path
import statistics
import struct
import sys
import time

KIT = Path.home()/'.codex/skills/stm32-autodebug/kit'
sys.path.insert(0, str(KIT))
from autodebug.config import AutoDebugConfig
from autodebug.engine import AutoDebugEngine, EXIT_CODES
from autodebug.hardware_probe import HardwareProbe
from autodebug.serial_monitor import SerialMonitor
from autodebug.serial_monitor import SerialTestResult
from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]


def symbols():
    with (ROOT/'MDK-ARM/TB6612/TB6612.axf').open('rb') as f:
        elf = ELFFile(f)
        # Keep odd byte-object addresses. Only function symbols use Thumb bit 0.
        return {s.name: int(s['st_value']) for s in
                elf.get_section_by_name('.symtab').iter_symbols() if s.name}


class BinaryMonitor(SerialMonitor):
    """Keep the original token parser, with lossless JustFloat capture alongside."""
    def __init__(self, config):
        super().__init__(config)
        self.raw = bytearray()
        self.frames = []
        self.frame_pending = bytearray()

    def _flush_partial(self):
        # Binary frame tails are saved losslessly in .bin, not put in text reports.
        with self._lock:
            self._pending = b''

    def _read_loop(self):
        while not self._stop.is_set() and self._ser is not None:
            try:
                chunk = self._ser.read(4096)
            except Exception:
                break
            if not chunk:
                continue
            with self._lock:
                self.raw.extend(chunk)
                self.frame_pending.extend(chunk)
                while True:
                    end = self.frame_pending.find(b'\x00\x00\x80\x7f')
                    if end < 0:
                        break
                    if end >= 164:
                        frame = struct.unpack('<41f', self.frame_pending[end-164:end])
                        if (all(math.isfinite(v) for v in frame) and
                                frame[27] in (0, 1, 2) and 0 <= frame[25] <= 7):
                            self.frames.append(frame)
                    del self.frame_pending[:end+4]
                self._pending += chunk
                complete = self._pending.split(b'\n')
                self._pending = complete.pop()
                for raw in complete:
                    # Binary VOFA samples are evidence, not printable log lines.
                    if b'[' in raw and any(word in raw for word in
                            (b'TEST', b'PASS', b'AUTODEBUG', b'ASSERT', b'CFSR')):
                        self._lines.append(raw.decode('ascii', errors='replace').strip())


class MotorBench:
    def __init__(self, probe, monitor, output):
        self.probe, self.monitor, self.output = probe, monitor, output
        self.t = probe.target
        self.s = symbols()
        self.rows, self.checks = [], []
        self.saved = []

    def u32(self, name):
        return self.t.read32(self.s[name])

    def put(self, name, value, fmt='<I'):
        self.t.write_memory_block8(self.s[name], struct.pack(fmt, value))
        self.t.flush()

    def wait(self, condition, seconds=1):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(.02)
        raise AssertionError('mailbox acknowledgement/postcondition timed out')

    def sample(self, label):
        # Firmware builds each UART frame from a coherent snapshot. Polling
        # many individual SWD words during motion adds USB/SWD load and can
        # combine values from different 1ms control ticks.
        with self.monitor._lock:
            frame = self.monitor.frames[-1] if self.monitor.frames else None
        if frame is None:
            raise AssertionError('no complete 41-channel UART frame')
        row = {'label': label, 'time_ms': round(frame[0]*1000),
               'faults': int(frame[25]), 'mode': int(frame[27]),
               'test_state': int(frame[30]),
               'target': [frame[1+6*i] for i in range(4)],
               'rpm': [frame[3+6*i] for i in range(4)],
               'pwm': [frame[5+6*i] for i in range(4)],
               'distance_m': list(frame[32:36])}
        self.rows.append(row)
        assert not row['faults'], f"motor fault: {row}"
        assert max(map(abs, row['pwm'])) <= 200, f"bench PWM cap violated: {row}"
        assert max(map(abs, row['rpm'])) <= 180, f"excessive feedback speed: {row}"
        return row

    def observe(self, label, seconds, channel=None, target=None):
        start = time.monotonic()
        rows = []
        while time.monotonic()-start < seconds:
            row = self.sample(label)
            if target is not None:
                expected = [target if channel == 4 or i == channel else 0 for i in range(4)]
                if row['target'] != expected and time.monotonic()-start < .2:
                    time.sleep(.02)
                    continue
                assert row['target'] == expected, f"target did not update: {row}"
            rows.append(row)
            time.sleep(.04)
        return rows

    def stop(self):
        try:
            self.put('g_motor_stop_request', 1)
            base = self.s['g_motor_feedback']
            self.wait(lambda: self.t.read8(base+396) == 0)
        except Exception:
            # Serial STOP is independent of SWD. Preserve its evidence rather
            # than leave a motor active when a debug-port transaction fails.
            self.monitor._ser.write(b'$STOP*AF2E\r\n')
            self.monitor._ser.flush()
            self.wait(lambda: self.sample('serial_stop')['mode'] == 0)
        time.sleep(.08)

    def configure(self, channel, data):
        self.t.write_memory_block8(self.s['g_motor_config_request'], data)
        self.put('g_motor_config_channel', channel)
        seq = (self.u32('g_motor_config_seq')+1) & 0xffffffff
        self.put('g_motor_config_seq', seq)
        self.wait(lambda: self.u32('g_motor_config_ack') == seq)
        assert self.t.read8(self.s['g_motor_last_result']) == 0

    def request(self, channel, rpm):
        self.put('g_tuning_mode', 0)
        self.put('g_tuning_channel', channel)
        self.put('g_tuning_rpm', rpm, '<f')
        seq = (self.u32('g_tuning_request_seq')+1) & 0xffffffff
        self.put('g_tuning_request_seq', seq)
        self.wait(lambda: self.u32('g_tuning_ack_seq') == seq)
        result = self.t.read8(self.s['g_tuning_result'])
        assert result == 0, f'RPM request rejected result={result}'
        accepted = struct.unpack('<f', struct.pack('<I', self.u32('g_tuning_applied_rpm')))[0]
        assert accepted == rpm, f'applied RPM mismatch: {accepted} != {rpm}'

    def record(self, name, **data):
        item = {'name': name, **data}
        self.checks.append(item)
        print(json.dumps(item, ensure_ascii=False), flush=True)

    def run(self, diagnostic_only=False):
        passed, error = False, None
        try:
            self.stop()
            self.put('g_motor_clear_request', 1)
            self.wait(lambda: self.t.read32(self.s['g_motor_feedback']+388) == 0)
            self.put('g_telemetry_units', 0, '<B')
            self.put('g_telemetry_enabled', 1, '<B')
            self.put('g_telemetry_motion_enabled', 1, '<B')
            self.put('g_telemetry_pose_enabled', 1, '<B')
            for i in range(4):
                data = bytes(self.t.read_memory_block8(self.s['control']+16*i, 16))
                self.saved.append(data)
                limited = bytearray(data)
                struct.pack_into('<h', limited, 12, 200)
                self.configure(i, limited)
            time.sleep(.15)  # Drain frames captured before the units request.
            self.observe('idle', .3)
            self.record('idle_zero_outputs')
            self.put('g_test_request', 1)
            deadline = time.monotonic()+13
            self.wait(lambda: 1 <= self.sample('open_loop_start')['test_state'] <= 3)
            while True:
                assert time.monotonic() < deadline, 'open-loop sequence timeout'
                row = self.sample('open_loop')
                if row['test_state'] == 4:
                    break
                assert sum(p != 0 for p in row['pwm']) <= 1, 'multiple diagnostic motors active'
                # Give each phase 200ms to cross its reversal transient.
                time.sleep(.04)
            forward = struct.unpack('<4q', bytes(self.t.read_memory_block8(self.s['g_test_forward_ticks'], 32)))
            reverse = struct.unpack('<4q', bytes(self.t.read_memory_block8(self.s['g_test_reverse_ticks'], 32)))
            self.record('open_loop_directions', forward=forward, reverse=reverse,
                        result_mask=self.u32('g_test_result_mask'))
            assert all(v > 0 for v in forward) and all(v < 0 for v in reverse), 'encoder direction/missing pulses'
            assert self.u32('g_test_result_mask') == 0
            if diagnostic_only:
                passed = True
                return
            time.sleep(.5)
            for channel in range(4):
                self.request(channel, 30)
                high = self.observe(f'{channel}_30', 1.6, channel, 30)
                self.request(channel, 12)
                low = self.observe(f'{channel}_12', 1.0, channel, 12)
                self.request(channel, -30)
                reverse_rows = self.observe(f'{channel}_minus30', 1.4, channel, -30)
                self.request(channel, 0)
                self.observe(f'{channel}_zero', .6, channel, 0)
                # Accumulated encoder travel avoids 50Hz sampling alias when
                # assessing a short steady-speed segment.
                def mean_rpm(segment):
                    tail = [r for r in segment if r['time_ms'] >= segment[-1]['time_ms']-400]
                    first, last = tail[0], tail[-1]
                    return ((last['distance_m'][channel]-first['distance_m'][channel]) /
                            (math.pi*.065) * 60000/(last['time_ms']-first['time_ms']))
                means = [mean_rpm(segment) for segment in (high, low, reverse_rows)]
                self.record('live_rpm_update', channel=channel, targets=[30,12,-30], measured_tail_means=means)
                assert 15 < means[0] < 50, '30 RPM tracking failed'
                assert 2 < means[1] < 25 and means[1] < means[0]-3, '12 RPM did not reduce speed'
                assert -50 < means[2] < -15, 'reverse 30 RPM tracking failed'
            self.request(0, 30)
            begin = self.t.read32(self.s['g_motor_feedback']+384)
            self.observe('deadline_running', 4.7, 0, 30)
            self.wait(lambda: self.u32('g_tuning_state') == 2, seconds=1)
            after = self.t.read32(self.s['g_motor_feedback']+384)
            self.observe('deadline_stopped', .6, 0, 0)
            self.record('five_second_stop', observed_elapsed_ms=after-begin)
            # Verify PC TX -> MCU RX with a valid, harmless STOP frame.
            before = self.u32('g_chassis_accepted')
            payload = b'STOP'
            frame = b'$STOP*'+f'{binascii.crc_hqx(payload, 0xffff):04X}'.encode()+b'\r\n'
            self.monitor._ser.write(frame)
            self.monitor._ser.flush()
            self.wait(lambda: self.u32('g_chassis_accepted') > before)
            self.record('DEBUG_UART_STOP_RX_CRC')
            assert self.t.read32(self.s['g_rtos_stats']+8) == 0, 'RTOS control overrun'
            passed = True
        except Exception as exc:
            error = str(exc)
            raise
        finally:
            cleanup_error = None
            try:
                self.stop()
                for i, data in enumerate(self.saved):
                    self.configure(i, data)
            except Exception as exc:
                cleanup_error = str(exc)
            self.output.parent.mkdir(exist_ok=True)
            self.output.write_text(json.dumps({'passed': passed, 'error': error,
                                  'cleanup_error': cleanup_error,
                                  'checks': self.checks, 'samples': self.rows},
                                  ensure_ascii=False, indent=2), encoding='utf-8')
            if cleanup_error:
                raise RuntimeError(f'park/configuration restore failed: {cleanup_error}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--attach', action='store_true')
    parser.add_argument('--diagnostic-only', action='store_true')
    parser.add_argument('--serial', help='explicit application UART port (e.g. COM5)')
    parser.add_argument('--output', default='tests/autodebug_motor_board_20261018.json')
    args = parser.parse_args()
    config = AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    if args.serial:
        # Two USB serial devices are usually present (ST-Link VCP and the
        # DAPLink CDC); picking the wrong one silently yields no telemetry.
        config.serial.port = args.serial
    monitor = BinaryMonitor(config.serial)
    output = ROOT/args.output
    if args.attach:
        config.debugger.connect_mode = 'attach'
        probe = HardwareProbe(config.debugger)
        try:
            assert probe.open() and monitor.open()
            assert probe.resume()
            MotorBench(probe, monitor, output).run(args.diagnostic_only)
        finally:
            monitor.close()
            probe.close()
            output.with_suffix('.bin').write_bytes(monitor.raw)
        return 0
    engine = AutoDebugEngine(config)
    engine.serial_mon = monitor
    original_wait = monitor.wait_for_result

    def wait_after_motor_checks(**kwargs):
        bench = MotorBench(engine.probe, monitor, output)
        try:
            bench.run()
        except Exception as exc:
            import traceback
            traceback.print_exc()
            # No pass request can be emitted after a failed host assertion.
            return SerialTestResult(passed=False, timed_out=False,
                raw_output=f'[TEST FAILED] host motor suite: {exc}',
                port=monitor.port, matched_keyword='[TEST FAILED]')
        bench.put('g_telemetry_enabled', 0, '<B')
        seq = (bench.u32('g_autodebug_report_request_seq')+1) & 0xffffffff
        bench.put('g_autodebug_report_request_seq', seq)
        try:
            result = original_wait(**kwargs)
            if result.passed:
                assert bench.u32('g_autodebug_report_ack_seq') == seq
                assert bench.u32('g_autodebug_report_result') == 0
            return result
        finally:
            # Finish parked, with the ordinary 41-channel VOFA stream restored.
            bench.put('g_telemetry_enabled', 1, '<B')

    monitor.wait_for_result = wait_after_motor_checks
    try:
        result = engine.run_closed_loop(str(ROOT/'MDK-ARM/TB6612.uvprojx'))
        code = result.exit_code
        print(json.dumps({'status':result.final_status, 'exit_code':code,
                          'report_path':result.report_path}, ensure_ascii=False))
        return code
    finally:
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with monitor._lock:
            frames = list(monitor.frames)
        import csv
        with output.with_suffix('.csv').open('w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(frames)


if __name__ == '__main__':
    sys.exit(main())
