"""Build/flash with AutoDebug, then exercise USART2 debug control using actual UART TX.

SWD is used only for a temporary 200-permille output cap, telemetry setup,
parked diagnostics and the final idle-report request. Every motion, STOP and
fault-clear command below is sent over UART. Run with all four wheels lifted.
"""
import argparse
import csv
import json
import math
import struct
import sys
import time
import traceback

from autodebug_motor_test import (ROOT, BinaryMonitor, MotorBench,
    AutoDebugConfig, AutoDebugEngine, SerialTestResult)
from motion_command import encode, encode_clear, encode_rpm


class SerialBench(MotorBench):
    def __init__(self, probe, monitor, output):
        super().__init__(probe, monitor, output)
        self.transmissions = []
        self.last_frame_count = 0
        self.last_receive = time.monotonic()

    def send(self, wire):
        count = self.monitor._ser.write(wire)
        self.monitor._ser.flush()
        assert count == len(wire), 'short UART command write'
        self.transmissions.append({'host_monotonic': time.monotonic(),
                                   'wire': wire.decode('ascii')})

    def latest(self, label, expected_fault=0):
        with self.monitor._lock:
            count = len(self.monitor.frames)
            frame = self.monitor.frames[-1] if count else None
        if count != self.last_frame_count:
            self.last_receive = time.monotonic()
            self.last_frame_count = count
        assert time.monotonic()-self.last_receive < .8, 'stale/missing UART telemetry'
        if frame is None:
            return None
        row = {'label': label, 'time_ms': round(frame[0]*1000),
               'faults': int(frame[25]), 'mode': int(frame[27]),
               'target': [frame[1+6*i] for i in range(4)],
               'rpm': [frame[3+6*i] for i in range(4)],
               'filtered_rpm': [frame[4+6*i] for i in range(4)],
               'pwm': [frame[5+6*i] for i in range(4)],
               'distance_m': list(frame[32:36])}
        self.rows.append(row)
        if expected_fault is not None:
            assert row['faults'] == expected_fault, f'unexpected fault: {row}'
        assert max(map(abs, row['pwm'])) <= 200, f'output cap: {row}'
        assert max(map(abs, row['rpm'])) <= 180, f'excessive speed: {row}'
        return row

    def phase(self, label, wire, seconds, targets=None, fault=0, repeat=True):
        start = time.monotonic()
        next_send = start
        rows = []
        last_board_time = -1
        while time.monotonic()-start < seconds:
            now = time.monotonic()
            if wire and now >= next_send:
                self.send(wire)
                next_send = now+.05 if repeat else float('inf')
            row = self.latest(label, fault if now-start > .25 else None)
            if row and row['time_ms'] != last_board_time:
                last_board_time = row['time_ms']
                # Ignore queued telemetry from before this transition, then
                # require exact coherent targets for every remaining sample.
                if now-start > .25:
                    if targets is not None:
                        assert all(abs(a-b) < .002 for a,b in zip(row['target'], targets)), \
                            f'{label}: wrong target vector {row}'
                    rows.append(row)
            time.sleep(.01)
        assert len(rows) >= 3, f'{label}: insufficient fresh UART samples'
        return rows

    def stop(self, fault=0, coast=.65):
        self.phase('UART_STOP', encode(stop=True), coast, [0]*4, fault)

    @staticmethod
    def mean_rpm(rows, channel):
        tail = [r for r in rows if r['time_ms'] >= rows[-1]['time_ms']-400]
        first, last = tail[0], tail[-1]
        assert last['time_ms'] > first['time_ms'], 'stale encoder interval'
        return ((last['distance_m'][channel]-first['distance_m'][channel]) /
                (math.pi*.065)*60000/(last['time_ms']-first['time_ms']))

    def clear(self):
        self.send(encode_clear())
        self.phase('UART_CLEAR_stopped', None, .6, [0]*4)
        assert self.rows[-1]['mode'] == 0, 'CLEAR restarted motors'

    def run(self):
        passed, error, cleanup_error = False, None, None
        try:
            self.put('g_telemetry_units', 0, '<B')
            self.put('g_telemetry_enabled', 1, '<B')
            self.put('g_telemetry_motion_enabled', 1, '<B')
            self.put('g_telemetry_pose_enabled', 1, '<B')
            # Only configure a stopped, freshly flashed controller.
            self.wait(lambda: len(self.monitor.frames) >= 5, 2)
            self.stop()
            for channel in range(4):
                data = bytes(self.t.read_memory_block8(self.s['control']+16*channel, 16))
                self.saved.append(data)
                limited = bytearray(data)
                struct.pack_into('<h', limited, 12, 200)
                self.configure(channel, limited)
            self.clear()
            self.record('UART_boot_STOP_CLEAR', port=self.monitor.port)

            for channel in range(4):
                segments = []
                for rpm, duration in ((30, 1.6), (12, 1.1), (-30, 1.5)):
                    target = [rpm if i == channel else 0 for i in range(4)]
                    segments.append(self.phase(f'R{channel}_{rpm}', encode_rpm(channel,rpm),
                                               duration, target))
                self.phase('R_zero_stops_all', encode_rpm(channel,0), .65, [0]*4)
                means = [self.mean_rpm(rows, channel) for rows in segments]
                self.record('UART_single_wheel_RPM', channel=channel, targets=[30,12,-30],
                            measured_tail_means=means)
                assert 15 < means[0] < 50, f'channel {channel}: 30 RPM tracking'
                assert 2 < means[1] < 25 and means[1] < means[0]-3, \
                    f'channel {channel}: 12 RPM speed reduction'
                assert -50 < means[2] < -15, f'channel {channel}: reverse tracking'
            all_rows = self.phase('R_all30', encode_rpm(4,30), 1.5, [30]*4)
            means = [self.mean_rpm(all_rows,i) for i in range(4)]
            assert all(15 < v < 50 for v in means), f'all-wheel RPM tracking: {means}'
            self.stop()
            self.record('UART_all_wheel_RPM', measured_tail_means=means)

            before_updates = self.u32('g_chassis_target_updates')
            before_renewals = self.u32('g_chassis_renewals')
            for vx,vy,yaw in ((100,0,0),(-100,0,0),(0,100,0),(0,-100,0),
                              (0,0,200),(0,0,-200)):
                turn = .2152*yaw
                expected = [v/(math.pi*65/60) for v in
                            (vx+vy-turn,vx-vy+turn,vx+vy+turn,vx-vy-turn)]
                duration = 6.0 if (vx,vy,yaw) == (100,0,0) else 1.5
                rows = self.phase(f'V_{vx}_{vy}_{yaw}', encode(vx,vy,yaw), duration, expected)
                means = [self.mean_rpm(rows,i) for i in range(4)]
                assert all(a*b > 0 and abs(a) > 2 for a,b in zip(means,expected)), \
                    f'body wheel direction: {means} vs {expected}'
                board_span = rows[-1]['time_ms']-rows[0]['time_ms']
                self.stop()
                self.record('UART_body_velocity', vx=vx, vy=vy, yaw=yaw,
                            measured_tail_means=means, sampled_board_span_ms=board_span)
                if duration == 6:
                    assert board_span > 5500, 'serial run unexpectedly stopped at five seconds'
                    updates = self.u32('g_chassis_target_updates')-before_updates
                    renewals = self.u32('g_chassis_renewals')-before_renewals
                    assert updates == 1 and renewals >= 90, 'duplicate commands resubmitted targets'
                    self.record('UART_duplicate_renewal_6_seconds', updates=updates, renewals=renewals)

            # A CRC-invalid stream must NOT renew a previously valid command.
            self.phase('watchdog_armed', encode(100,0,0), .45, [100/(math.pi*65/60)]*4)
            self.send(b'$V,100,0,0*0000\r\n')
            start = time.monotonic()
            timeout_rows = []
            next_send = start
            while time.monotonic()-start < .85:
                if time.monotonic() >= next_send:
                    self.send(b'$V,100,0,0*0000\r\n')
                    next_send = time.monotonic()+.05
                with self.monitor._lock:
                    fault = int(self.monitor.frames[-1][25])
                assert fault in (0,1), f'unexpected watchdog fault {fault}'
                row = self.latest('invalid_CRC_watchdog', fault)
                timeout_rows.append(row)
                time.sleep(.01)
            assert timeout_rows[-1]['faults'] == 1, 'invalid CRC renewed watchdog'
            assert timeout_rows[-1]['target'] == [0]*4 and timeout_rows[-1]['pwm'] == [0]*4
            self.phase('fault_blocks_valid_move', encode_rpm(4,30), .6, [0]*4, 1)
            self.stop(fault=1)
            assert self.rows[-1]['faults'] == 1, 'STOP unexpectedly cleared fault'
            self.clear()
            self.phase('explicit_restart_after_CLEAR', encode_rpm(4,12), 1.1, [12]*4)
            self.stop()
            self.record('UART_CRC_watchdog_latch_CLEAR_restart', timeout_fault=1)

            # Same-buffer STOP/CLEAR priority is covered by the C/service tests.
            # UART is a byte stream: one host write can span several 2ms polls,
            # so it is not evidence that two frames shared a firmware batch.
            assert self.t.read32(self.s['g_rtos_stats']+8) == 0, 'RTOS control overrun'
            self.record('RTOS_no_control_overrun', overruns=0)
            passed = True
        except BaseException as exc:
            error = str(exc)
            raise
        finally:
            try:
                # UART STOP works even if SWD diagnostics fail; no SWD move/stop/clear.
                self.send(encode(stop=True))
                time.sleep(.8)
                with self.monitor._lock:
                    last = self.monitor.frames[-1] if self.monitor.frames else None
                assert last is not None and last[27] == 0
                assert all(last[1+6*i] == 0 and last[5+6*i] == 0 for i in range(4))
                for channel, data in enumerate(self.saved):
                    self.configure(channel,data)
            except BaseException as exc:
                cleanup_error = str(exc)
            self.output.parent.mkdir(exist_ok=True)
            self.output.write_text(json.dumps({'passed':passed and not cleanup_error,
                'error':error,'cleanup_error':cleanup_error,'transport':'USART2 PD5/PD6 115200 8N1',
                'temporary_output_limit_permille':200,'checks':self.checks,
                'transmissions':self.transmissions,'samples':self.rows},
                ensure_ascii=False,indent=2),encoding='utf-8')
            if cleanup_error:
                raise RuntimeError('UART park/config restore failed: '+cleanup_error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='tests/serial_control_board_20261018.json')
    args = parser.parse_args()
    config = AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    monitor = BinaryMonitor(config.serial)
    engine = AutoDebugEngine(config)
    engine.serial_mon = monitor
    output = ROOT/args.output
    original_wait = monitor.wait_for_result

    def wait_after_serial_checks(**kwargs):
        bench = SerialBench(engine.probe,monitor,output)
        try:
            bench.run()
        except BaseException as exc:
            traceback.print_exc()
            tb = traceback.extract_tb(exc.__traceback__)[-1]
            return SerialTestResult(False,False,f'[TEST FAILED] host UART suite: {exc}',
                port=monitor.port,matched_keyword='[TEST FAILED]',
                assertion_error=str(exc),assert_file=tb.filename,assert_line=tb.lineno)
        bench.put('g_telemetry_enabled',0,'<B')
        seq = (bench.u32('g_autodebug_report_request_seq')+1) & 0xffffffff
        bench.put('g_autodebug_report_request_seq',seq)
        try:
            result = original_wait(**kwargs)
            if result.passed:
                assert bench.u32('g_autodebug_report_ack_seq') == seq
                assert bench.u32('g_autodebug_report_result') == 0
            return result
        finally:
            bench.put('g_telemetry_enabled',1,'<B')

    monitor.wait_for_result = wait_after_serial_checks
    try:
        result = engine.run_closed_loop(str(ROOT/'MDK-ARM/TB6612.uvprojx'))
        print(json.dumps({'status':result.final_status,'exit_code':result.exit_code,
                          'report_path':result.report_path},ensure_ascii=False))
        return result.exit_code
    finally:
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with monitor._lock:
            frames = list(monitor.frames)
        with output.with_suffix('.csv').open('w',newline='',encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(frames)


if __name__ == '__main__':
    sys.exit(main())
