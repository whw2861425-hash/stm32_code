"""Short ground tests on the current known firmware, with UART motion only.

Requires an attended clear floor. Reuses the AutoDebug attach/monitor/mailbox
tools; no firmware build/flash/reset or CPU halt. Temporary PWM cap defaults to
300/1000 and is restored only after confirmed STOP. Motion is refused when the
measured motor supply is below --min-vm, because a flat pack looks exactly like
a control fault. A debugger attach can latch the sticky timing fault, so the
bench clears it through the firmware mailbox before asserting. Encoder
estimates are not external ground truth. Pilot and matrix are separate runs so
physical direction can be checked.
"""
import argparse
from collections import deque
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time

from autodebug_motor_test import ROOT, AutoDebugConfig, BinaryMonitor, HardwareProbe
from autodebug_pid_test import PIDBench
from motion_command import encode, encode_clear
from pid_bench_metrics import PERIMETER_M, count_speed
from autodebug_servo_test import select_serial_port

LEVER_M = .2152


class GroundSpeedGuard:
    """Record 1ms peaks; stop for >120RPM sustained over >=150ms.

    Speed is checked using >=100ms encoder intervals and display feedback.
    The inherited 520RPM emergency raw bound remains independent.
    """
    def __init__(self):
        self.window = deque()
        self.fast_since = [None]*4
        self.raw_peaks = []

    def observe(self, row):
        now = row['time_s']
        if max(map(abs,row['raw_rpm'])) > 90:
            self.raw_peaks.append({'time_s':now,'phase':row['phase'],
                                   'raw_rpm':row['raw_rpm']})
        self.window.append(row)
        while len(self.window)>2 and now-self.window[1]['time_s']>=.099:
            self.window.popleft()
        if now-self.window[0]['time_s']<.099:
            return
        for ch in range(4):
            rpm=count_speed(self.window[0],row,ch)
            fast=max(abs(rpm),abs(row['filtered_rpm'][ch]))>120
            if not fast:
                self.fast_since[ch]=None
            elif self.fast_since[ch] is None:
                self.fast_since[ch]=now
            elif now-self.fast_since[ch]>=.149:
                raise AssertionError(f'Ground sustained encoder speed >120RPM, wheel {ch}')


class GroundDirectionGuard:
    """Require both >=100ms count speed and filtered reverse speed for 150ms."""
    def __init__(self,expected):
        self.expected=expected
        self.window=deque()
        self.reverse_since=[None]*4

    def observe(self,row):
        now=row['time_s'];self.window.append(row)
        while len(self.window)>2 and now-self.window[1]['time_s']>=.099:
            self.window.popleft()
        if now-self.window[0]['time_s']<.099:return
        for ch,target in enumerate(self.expected):
            rpm=count_speed(self.window[0],row,ch)
            reverse=(target!=0 and rpm*target < -3*abs(target) and
                     row['filtered_rpm'][ch]*target < -3*abs(target))
            if not reverse:self.reverse_since[ch]=None
            elif self.reverse_since[ch] is None:self.reverse_since[ch]=now
            elif now-self.reverse_since[ch]>=.149:
                raise AssertionError(f'Sustained opposite encoder direction, wheel {ch}')


def wheel_targets(vx, vy, yaw):
    turn = LEVER_M*yaw
    return [v/(PERIMETER_M*1000/60) for v in
            (vx+vy-turn, vx-vy+turn, vx+vy+turn, vx-vy-turn)]


def body_delta(first, last):
    d = [b-a for a, b in zip(first['distance_m'], last['distance_m'])]
    return {'body_dx_m': sum(d)/4, 'body_dy_m': (d[0]-d[1]+d[2]-d[3])/4,
            'yaw_rad': (-d[0]+d[1]+d[2]-d[3])/(4*LEVER_M)}


def validate_phase(vx, vy, yaw, seconds):
    if any(type(v) is not int for v in (vx, vy, yaw)):
        raise ValueError('Velocity fields must be integers')
    if (not 0 < seconds <= 6 or math.hypot(vx, vy) > 150 or abs(yaw) > 500 or
            math.hypot(vx,vy)*seconds > 300 or abs(yaw)*seconds > 600):
        raise ValueError('Ground phase exceeds bounded time/velocity')
    if yaw and (vx or vy):
        raise ValueError('This floor test separates translation and rotation')
    return encode(vx, vy, yaw)


def faster_plan():
    """Firmware velocity endpoints, within the existing 30cm/0.6rad envelope."""
    return [('fast_forward_125',125,0,0,2.4),('fast_reverse_125',-125,0,0,2.4),
        ('fast_forward_150',150,0,0,2.),('fast_reverse_150',-150,0,0,2.),
        ('fast_left_100',0,100,0,2.5),('fast_right_100',0,-100,0,2.5),
        ('fast_left_150',0,150,0,2.),('fast_right_150',0,-150,0,2.),
        ('fast_ccw_300',0,0,300,2.),('fast_cw_300',0,0,-300,2.),
        ('fast_ccw_500',0,0,500,1.2),('fast_cw_500',0,0,-500,1.2)]


def short_plan():
    """Low-speed straight pilot: each leg nominally 100mm, followed by STOP."""
    return [('short_forward_50',50,0,0,2.),('short_reverse_50',-50,0,0,2.)]


def rotate_plan():
    """In-place rotation only, escalating yaw rate; every leg ends with STOP.

    Wheel targets stay in the 12-22 RPM band that the 8V short test already
    established, so a failed leg points at yaw mapping or friction, not at the
    low-speed breakaway limit.
    """
    return [('rotate_ccw_200',0,0,200,2.),('rotate_cw_200',0,0,-200,2.),
            ('rotate_ccw_350',0,0,350,1.5),('rotate_cw_350',0,0,-350,1.5)]


def verify_stop_receive(bench,timeout=1.0):
    """Require a newly parsed harmless STOP before any motor-test setup."""
    before=bench.u32('g_chassis_accepted');deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        bench.send(encode(stop=True))
        time.sleep(.05)
        if bench.u32('g_chassis_accepted')!=before:return
    raise RuntimeError('STOP not acknowledged: PC TX to USART2 PD6 receive path is not working')


def check_travel(origin, current, vx, vy, yaw, seconds):
    delta = body_delta(origin, current)
    limit_m = math.hypot(vx, vy)/1000*seconds*1.6 + .035
    limit_rad = abs(yaw)/1000*seconds*1.6 + .12
    if math.hypot(delta['body_dx_m'], delta['body_dy_m']) > limit_m:
        raise AssertionError('Encoder translation exceeded bounded phase envelope')
    if abs(delta['yaw_rad']) > limit_rad:
        raise AssertionError('Encoder yaw exceeded bounded phase envelope')
    return delta


class GroundBench(PIDBench):
    def __init__(self, probe, monitor, output, stage, limit=300, min_vm=8.0):
        super().__init__(probe, monitor, output)
        self.stage, self.saved, self.overruns_before = stage, [], None
        self.limit, self.min_vm = limit, min_vm
        self.vm = None
        self.speed_guard = GroundSpeedGuard()
        self.execution = 'Attach to current firmware; no build/flash/reset/halt; UART motion and STOP'
        self.health_scope = 'Ground script exit status only; not a new AutoDebug full-build result'
        self.conditions = 'User confirmed ground, attended clear floor >=~1m'
        self.phase_validator = validate_phase
        self.plan_override = None

    def collect(self, label):
        rows = super().collect(label)
        for row in rows:
            self.speed_guard.observe(row)
            with self.monitor._lock:
                frame = self.monitor.frames[row['frame_index']]
            row['pose'] = {'x_m': frame[36], 'y_m': frame[37], 'yaw_rad': frame[38],
                           'time_s': frame[39], 'valid': int(frame[40])}
        return rows

    def move(self, label, vx, vy, yaw, seconds):
        wire = self.phase_validator(vx, vy, yaw, seconds)
        expected = wheel_targets(vx, vy, yaw)
        self.collect('before_'+label)
        origin = self.rows[-1]
        rows, start, next_send = [], time.monotonic(), 0.
        direction_guard=GroundDirectionGuard(expected)
        next_progress = start+5
        while time.monotonic()-start < seconds:
            now = time.monotonic()
            if now >= next_send:
                self.send(wire)
                next_send = now+.05
            for row in self.collect(label):
                check_travel(origin, row, vx, vy, yaw, seconds)
                if all(abs(a-b) < .003 for a,b in zip(row['target'], expected)):
                    rows.append(row)
                elif now-start > .25:
                    raise AssertionError(f'{label}: wheel target mismatch')
                if now-start > .7:
                    direction_guard.observe(row)
            if now-start > .3 and not rows:
                raise AssertionError(f'{label}: target not acknowledged')
            if now >= next_progress:
                print(json.dumps({'phase':label,'elapsed_host_s':round(now-start,1),
                    'latest_board_s':rows[-1]['time_s'] if rows else None}),flush=True)
                next_progress = now+5
            time.sleep(.005)
        if len(rows) < seconds*40:
            raise AssertionError(f'{label}: missing telemetry')
        tail = [r for r in rows if r['time_s'] >= rows[-1]['time_s']-.8]
        means = [count_speed(tail[0], tail[-1], i) for i in range(4)]
        if self.stage=='short' and any(mean*target<=0 or abs(mean)<abs(target)*.2
                                      for mean,target in zip(means,expected) if target):
            raise AssertionError(f'{label}: wheel movement not established; measured tail RPM {means}')
        item = {'label': label, 'vx_mm_s': vx, 'vy_mm_s': vy, 'yaw_mrad_s': yaw,
            'requested_seconds': seconds, 'nominal_translation_m': math.hypot(vx,vy)*seconds/1000,
            'nominal_yaw_rad': yaw*seconds/1000, 'expected_rpm': expected,
            'tail_count_mean_rpm': means,
            'tail_mean_errors_rpm': [a-b for a,b in zip(means,expected)],
            'tail_pwm_peak_abs_permille': [max(abs(r['pwm'][ch]) for r in tail) for ch in range(4)],
            'tail_filtered_peak_to_peak_rpm': [max(r['filtered_rpm'][ch] for r in tail)-
                min(r['filtered_rpm'][ch] for r in tail) for ch in range(4)],
            'first_frame_index': rows[0]['frame_index'], 'last_frame_index': rows[-1]['frame_index'],
            'board_start_s': rows[0]['time_s'], 'board_end_s': rows[-1]['time_s'],
            'encoder_motion_before_STOP': body_delta(origin, rows[-1]),
            'encoder_origin': origin}
        self.phases.append(item)
        # STOP is part of each movement, including coasting in the measured delta.
        super().phase(label+'_STOP', 0, 1.2)
        item['encoder_motion_after_STOP'] = body_delta(origin, self.rows[-1])
        item['pose_after_STOP'] = self.rows[-1]['pose']
        print(json.dumps({'movement': label, 'mean_rpm': [round(v,3) for v in means],
                          'encoder_motion_after_STOP': item['encoder_motion_after_STOP']}), flush=True)

    def run_ground(self):
        completed, error, cleanup_error, restored = False, None, None, False
        try:
            self.send(encode(stop=True))
            self.put('g_telemetry_units', 0, '<B')
            for name in ('g_telemetry_enabled', 'g_telemetry_motion_enabled', 'g_telemetry_pose_enabled'):
                self.put(name, 1, '<B')
            time.sleep(.3)
            # A debugger attach halts the core long enough for the 1 kHz
            # control ISR to latch MOTOR_FAULT_TIMING (4). Clear that sticky
            # fault through the firmware mailbox before any assertion runs;
            # a real timing fault re-latches within a few milliseconds.
            self.put('g_motor_clear_request', 1, '<I')
            time.sleep(.25)
            with self.monitor._lock:
                self.cursor = len(self.monitor.frames)
            self.last_receive = time.monotonic()
            super().phase('initial_STOP', 0, 1.2)
            with self.monitor._lock:
                recent = list(self.monitor.frames)[-10:]
            self.vm = max((f[28] for f in recent if f[29]), default=0.0)
            self.record('vm_preflight', voltage_v=round(self.vm, 3),
                        minimum_v=self.min_vm)
            if self.vm < self.min_vm:
                raise AssertionError(
                    f'Motor supply VM {self.vm:.2f}V is below {self.min_vm:.1f}V; '
                    'charge or replace the pack, or pass a lower --min-vm for a '
                    'known source. A flat pack looks exactly like a control fault.')
            self.overruns_before = self.t.read32(self.s['g_rtos_stats']+8)
            for ch in range(4):
                data = bytes(self.t.read_memory_block8(self.s['control']+16*ch, 16))
                kp, ki, slew, limit, sign = struct.unpack('<fffhb', data[:15])
                if ((kp,ki,slew,limit) != (700.,370.,780.,1000) or
                        sign != (-1,1,1,-1)[ch]):
                    raise AssertionError(f'Unexpected firmware configuration, channel {ch}')
                self.saved.append(data)
                limited = bytearray(data)
                struct.pack_into('<h', limited, 12, self.limit)
                self.configure(ch, limited)
                self.configurations.append({'channel':ch,'kp':kp,'ki_per_10ms':ki,
                    'slew_rpm_s':slew,'output_limit_permille':self.limit,
                    'original_limit_permille':limit,
                    'encoder_sign':sign})
            super().phase('configured_parked', 0, .4)
            if self.plan_override is not None:
                plan = list(self.plan_override)
            elif self.stage == 'short':
                plan = short_plan()
            elif self.stage == 'faster':
                plan = faster_plan()
            elif self.stage == 'forward':
                plan = [('verify_forward_50_long',50,0,0,5.)]
            elif self.stage == 'reverse':
                plan = [('verify_reverse_50_long',-50,0,0,5.)]
            elif self.stage == 'pilot':
                plan = [('pilot_forward_30',30,0,0,1.5), ('pilot_reverse_30',-30,0,0,1.5)]
            elif self.stage == 'rotate':
                plan = rotate_plan()
            else:
                plan = [('forward_60',60,0,0,2.5),('reverse_60',-60,0,0,2.5),
                    ('forward_100',100,0,0,2.5),('reverse_100',-100,0,0,2.5),
                    ('left_30',0,30,0,2.5),('right_30',0,-30,0,2.5),
                    ('left_60',0,60,0,2.5),('right_60',0,-60,0,2.5),
                    ('ccw_100',0,0,100,2.5),('cw_100',0,0,-100,2.5),
                    ('ccw_200',0,0,200,2.5),('cw_200',0,0,-200,2.5)]
            # Validate the entire sequence before the first motion frame.
            for _,vx,vy,yaw,seconds in plan:
                self.phase_validator(vx,vy,yaw,seconds)
            for phase in plan:
                self.move(*phase)
            overruns_after = self.t.read32(self.s['g_rtos_stats']+8)
            self.record('control_overruns', before=self.overruns_before, after=overruns_after)
            if overruns_after != self.overruns_before:
                raise AssertionError('New RTOS control overruns')
            completed = True
        except BaseException as exc:
            error = str(exc)
            raise
        finally:
            try:
                self.send(encode(stop=True))
                super().phase('final_STOP', 0, 1.2)
                for ch, data in enumerate(self.saved):
                    self.configure(ch, data)
                restored = True
            except BaseException as exc:
                cleanup_error = str(exc)
            payload = {'completed': completed and cleanup_error is None, 'stage':self.stage,
                'error':error, 'cleanup_error':cleanup_error,
                'conditions':self.conditions,
                'execution':self.execution,
                'firmware_health_scope':self.health_scope,
                'temporary_output_limit_permille':self.limit,
                'vm_preflight_v':self.vm,
                'original_config_restored':restored,
                'speed_guard':'Raw >90RPM recorded; stop if >=100ms count/display speed '
                    '>120RPM for >=150ms; inherited raw emergency 520RPM retained',
                'direction_guard':'After startup: >=100ms count speed and filtered speed opposite >3RPM for >=150ms',
                'raw_peak_observations':self.speed_guard.raw_peaks,
                'configurations':self.configurations, 'checks':self.checks,
                'phases':self.phases,'transmissions':self.transmissions,'samples':self.rows,
                'final_parked':self.rows[-1] if self.rows else None,
                'limitations':'Encoder-only estimates; physical direction/displacement/slip require '
                    'external observation or measurement. Short segments do not establish steady PI accuracy.'}
            self.output.write_text(json.dumps(payload,ensure_ascii=False,indent=2),encoding='utf-8')
            if cleanup_error:
                raise RuntimeError('Ground STOP/config restore failed: '+cleanup_error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-ready', action='store_true',required=True)
    parser.add_argument('--stage',choices=('short','forward','reverse','pilot','rotate','matrix','faster'),default='pilot')
    parser.add_argument('--limit',type=int,default=300,
                        help='Temporary per-wheel output cap, permille (default 300)')
    parser.add_argument('--min-vm',type=float,default=8.0,
                        help='Refuse motion below this measured motor-supply voltage (default 8.0)')
    parser.add_argument('--allow-vcp',action='store_true',help='Only with previously approved VCP/wiring')
    parser.add_argument('--vcp-serial',help='Approved VCP serial identity; not a fixed COM number')
    parser.add_argument('--output',required=True)
    args = parser.parse_args()
    if not 1 <= args.limit <= 1000:
        parser.error('--limit must be 1..1000 permille')
    output = (ROOT/args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json':
        parser.error('Output must be project-local JSON')
    if any(output.with_suffix(ext).exists() for ext in ('.json','.csv','.bin')):
        parser.error('Evidence already exists; choose a fresh name')
    cfg = AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    from serial.tools import list_ports
    try:
        selected=select_serial_port(list_ports.comports(),cfg.serial,args.allow_vcp,
                                   args.vcp_serial or getattr(cfg.debugger,'probe_id',None))
    except ValueError as exc:parser.error(str(exc))
    cfg.serial.port=selected.device
    output.parent.mkdir(parents=True,exist_ok=True)
    print(json.dumps({'serial_description':selected.description,'runtime_port':selected.device,
                      'hwid':selected.hwid},ensure_ascii=False),flush=True)
    cfg.debugger.connect_mode = 'attach'
    monitor, probe = BinaryMonitor(cfg.serial), HardwareProbe(cfg.debugger)
    try:
        if not monitor.open():
            raise RuntimeError(monitor.open_error)
        monitor._ser.write(encode(stop=True))
        monitor._ser.flush()
        if not probe.open():
            raise RuntimeError('ST-Link attach failed; UART STOP sent, no motion')
        if probe.target.is_halted():
            raise RuntimeError('Target was halted; do not start floor test')
        bench=GroundBench(probe,monitor,output,args.stage,args.limit,args.min_vm)
        if probe.target.read8(bench.s['g_rpi_online']):
            raise RuntimeError('Pi control lease is active; debug motion is blocked')
        for name in ('g_servo_request_us','g_servo_applied_us'):
            if any(probe.target.read_memory_block8(bench.s[name],6)):
                raise RuntimeError('Servo output is active; no chassis motion permitted')
        verify_stop_receive(bench)
        if args.stage=='short':
            bench.conditions='User confirmed grounded, >=0.5m free space in front and behind, cable slack and attended stop access'
        elif args.stage=='rotate':
            bench.conditions='User confirmed grounded, in-place pivot area clear >=0.6m swept radius, cable slack and attended stop access'
        bench.run_ground()
        print(json.dumps({'status':'GROUND_UART_COMPLETED','exit_code':0,'output':str(output)}),flush=True)
        return 0
    finally:
        # This also covers failures before GroundBench was constructed.
        if monitor._ser is not None:
            try:
                monitor._ser.write(encode(stop=True))
                monitor._ser.flush()
            except Exception:
                pass
        monitor.close()
        probe.close()
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with output.with_suffix('.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.writer(f)
            writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(monitor.frames)
        paths=[output,output.with_suffix('.csv'),output.with_suffix('.bin'),Path(__file__),
               ROOT/'MDK-ARM/TB6612/TB6612.hex']
        output.with_suffix('.sha256.json').write_text(json.dumps({p.name:
            hashlib.sha256(p.read_bytes()).hexdigest() for p in paths if p.exists()},indent=2),encoding='utf-8')


if __name__ == '__main__':
    sys.exit(main())
