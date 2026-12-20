"""Attended ground test of protocol v3 on the current firmware."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
import serial
from serial.tools.list_ports import comports

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from rpi_link_drive import PROTO_NAV, PROTO_STOP, StateParser, motion_frame
from rpi_servo_test import EXPECTED_MECH, EXPECTED_SERVO, sample as servo_snapshot

ARTIFACTS = ROOT / 'MDK-ARM' / 'TB6612'
MM_S_PER_RPM = math.pi * 65 / 60
LEVER_MM = 215.2
COUNTS_PER_REV = 22569
TRIM_CAP_RAD_S = 0.90
TRIM_WHEEL_FRACTION = 0.75
ODOM_IMU_USED = 1
ODOM_IMU_REJECTED = 4
ODOM_REANCHORED = 16
PLAN = (
    ('right', 60, 0, 0, 1.15, (-1, 1, -1, 1)),
    ('left', -60, 0, 0, 1.15, (1, -1, 1, -1)),
    ('forward', 0, 60, 0, 0.85, (1, 1, 1, 1)),
    ('ccw', 0, 0, 280, 0.85, (1, -1, -1, 1)),
)
REPEAT_PLAN = (
    ('right', 60, 0, 0, 1.15, (-1, 1, -1, 1)),
    ('left', -60, 0, 0, 1.15, (1, -1, 1, -1)),
    ('right_100', 100, 0, 0, 1.35, (-1, 1, -1, 1)),
    ('left_100', -100, 0, 0, 1.35, (1, -1, 1, -1)),
)
REPAIR_PLAN = REPEAT_PLAN + (
    ('forward', 0, 60, 0, 0.85, (1, 1, 1, 1)),
    ('reverse', 0, -60, 0, 0.85, (-1, -1, -1, -1)),
    ('ccw', 0, 0, 280, 0.85, (1, -1, -1, 1)),
    ('cw', 0, 0, -280, 0.85, (-1, 1, 1, -1)),
)


def image_info():
    path = ARTIFACTS / 'TB6612.axf'
    with path.open('rb') as handle:
        elf = ELFFile(handle)
        objects = {
            sym.name: (sym['st_value'], sym['st_size'])
            for sym in elf.get_section_by_name('.symtab').iter_symbols()
            if sym['st_info']['type'] == 'STT_OBJECT'
        }
        segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
                    if s['p_type'] == 'PT_LOAD' and s['p_filesz']
                    and 0x08000000 <= s['p_paddr'] < 0x08200000]
    if not segments:
        raise RuntimeError('No flash load segments in the AXF')
    return path, objects, segments


def read_block(target, addr, size):
    return bytes(target.read_memory_block8(addr, size))


def projected_heading(row):
    """Project sensor Y for the installed IMU (+X up)."""
    pitch = math.radians(row['imu_pitch_deg'])
    roll = math.radians(row['imu_roll_deg'])
    return row['imu_yaw_deg'] + math.degrees(math.atan2(
        math.cos(roll), math.sin(pitch) * math.sin(roll)))


def fresh_imu_heading(row):
    flags = row['odom_flags']
    return (flags & ODOM_IMU_USED and not flags & (ODOM_IMU_REJECTED | ODOM_REANCHORED)
            and row['imu_age_ms'] <= 50)


class Bench:
    def __init__(self, port, target, objects, report, output):
        self.port = port
        self.target = target
        self.objects = objects
        self.report = report
        self.parser = StateParser()
        self.seq = 0
        self.start = time.monotonic()
        self.raw = (output / 'vcp_rx.bin').open('wb')
        self.states = report['states']
        self.samples = report['samples']
        self.commands = report['commands']

    def seconds(self):
        return time.monotonic() - self.start

    def pump(self, label):
        data = self.port.read(self.port.in_waiting)
        self.raw.write(data)
        for state in self.parser.feed(data, self.seconds()):
            self.states.append({'phase': label, **vars(state)})

    def read_object(self, name, size):
        addr, actual = self.objects[name]
        if size != actual:
            raise RuntimeError(f'{name}: expected {size} bytes, AXF reports {actual}')
        return read_block(self.target, addr, size)

    def u32(self, name):
        return struct.unpack('<I', self.read_object(name, 4))[0]

    def rtos_stats(self):
        fields = struct.unpack('<18I', self.read_object('g_rtos_stats', 72))
        return dict(zip(('sample_seq', 'completed_seq', 'overruns', 'control_cycles',
                         'control_max_cycles', 'latency_max_cycles'), fields),
                    core_clock_hz=fields[9])

    def board_counters(self):
        names = ('g_uart1_rx_bytes', 'g_uart1_rx_errors', 'g_uart1_rx_dropped',
                 'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_watchdog_trips',
                 'g_rpi_tx_frames', 'g_rpi_tx_dropped', 'g_imu_rx_bytes',
                 'g_imu_rx_errors', 'g_imu_rx_dropped', 'g_d24a_voltage_samples',
                 'g_d24a_voltage_errors')
        return {name: self.u32(name) for name in names}

    def read_board_io(self):
        gpioe = 0x58021000
        modes = self.target.read32(gpioe)
        pulls = self.target.read32(gpioe + 0x0c)
        input_bits = self.target.read32(gpioe + 0x10)
        output_bits = self.target.read32(gpioe + 0x14)
        return {f'PE{pin}': {'mode': (modes >> (2 * pin)) & 3,
                             'pull': (pulls >> (2 * pin)) & 3,
                             'input': (input_bits >> pin) & 1,
                             'output_latch': (output_bits >> pin) & 1}
                for pin in (8, 12, 13, 14, 15)}

    def check_servos(self):
        symbols = {name: address for name, (address, _) in self.objects.items()}
        before = servo_snapshot(self.target, symbols)
        self.report['servo_checks'] = {'before': before, 'steps': {}}
        for channel, state_name, label, mapping in (
            (1, 'gimbal_state', 'gimbal', EXPECTED_SERVO),
            (0, 'gripper_state', 'gripper', EXPECTED_MECH),
        ):
            initial = next((action for action, (_, state) in mapping.items()
                            if state == before[state_name]), None)
            if initial is None:
                raise RuntimeError(f'{label}: initial preset is unknown, cannot restore it')
            other = 3 - initial
            try:
                self.servo_step(symbols, channel, state_name, label + '_toggle', mapping, other)
            finally:
                self.servo_step(symbols, channel, state_name, label + '_restore', mapping, initial)

    def servo_step(self, symbols, channel, state_name, label, mapping, action):
        self.phase(label, 0.65, servo=action if channel else 0, mech=0 if channel else action)
        data = servo_snapshot(self.target, symbols)
        self.report['servo_checks']['steps'][label] = data
        pulse, state = mapping[action]
        if data['applied'][channel] != pulse or data[f'ccr{channel + 1}'] != pulse or data[state_name] != state:
            raise RuntimeError(f'{label}: servo state or timer compare did not follow the command')
        if any(any(row['pwm']) or row['motor_mode'] for row in self.samples if row['phase'] == label):
            raise RuntimeError(f'{label}: wheel output changed during servo-only STOP')

    def configs(self):
        address, size = self.objects['control']
        if size < 64:
            raise RuntimeError('Unexpected MotorControl layout')
        return struct.iter_unpack('<fffhbB', read_block(self.target, address, 64))

    def configure(self, configs):
        idle = self.sample('before_config')
        if idle['motor_mode'] or any(idle['pwm']):
            raise RuntimeError('Motor configuration requires STOP')
        for channel, config in enumerate(configs):
            seq = (self.u32('g_motor_config_seq') + 1) & 0xffffffff
            self.target.write_memory_block8(self.objects['g_motor_config_request'][0],
                                            struct.pack('<fffhbB', *config))
            self.target.write32(self.objects['g_motor_config_channel'][0], channel)
            self.target.write32(self.objects['g_motor_config_seq'][0], seq)
            self.target.flush()
            deadline = time.monotonic() + 0.3
            while self.u32('g_motor_config_ack') != seq:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Configuration acknowledgement timeout for wheel {channel}')
                time.sleep(0.005)
            if self.read_object('g_motor_last_result', 1)[0]:
                raise RuntimeError(f'Configuration rejected for wheel {channel}')
        actual = list(self.configs())
        if any(a[:5] != b[:5] for a, b in zip(actual, configs)):
            raise RuntimeError('Active configuration differs from request')

    def sample(self, label):
        # Feedback is published at 1 kHz. Record the read interval because
        # the running core can publish again during a debug-port read.
        start = self.seconds()
        raw = self.read_object('g_motor_feedback', 400)
        end = self.seconds()
        odom = self.read_object('g_odometry_feedback', 80)
        imu = self.read_object('g_imu_sample', 104)
        wheel = [96 * index for index in range(4)]
        tick, faults, channels, mode = struct.unpack_from('<IIII', raw, 384)
        row = {
            'phase': label, 't': start, 'motor_read_s': end - start,
            'motor_ms': tick, 'faults': faults, 'fault_channels': channels, 'motor_mode': mode,
            'rpi_mode': self.read_object('g_rpi_mode', 1)[0],
            'counts': [struct.unpack_from('<q', raw, i + 8)[0] for i in wheel],
            'target_rpm': [struct.unpack_from('<f', raw, i + 16)[0] for i in wheel],
            'ramp_rpm': [struct.unpack_from('<f', raw, i + 20)[0] for i in wheel],
            'control_rpm': [struct.unpack_from('<f', raw, i + 36)[0] for i in wheel],
            'pwm': [struct.unpack_from('<h', raw, i + 88)[0] for i in wheel],
            'odom_flags': struct.unpack_from('<I', odom, 68)[0],
            'imu_age_ms': struct.unpack_from('<I', odom, 64)[0],
            'fused_yaw_deg': math.degrees(struct.unpack_from('<d', odom, 16)[0]),
            'wheel_yaw_deg': math.degrees(struct.unpack_from('<d', odom, 40)[0]),
            'imu_mask': imu[96],
            'imu_accel_g': struct.unpack_from('<3d', imu),
            'imu_gyro_deg_s': [math.degrees(x) for x in struct.unpack_from('<3d', imu, 24)],
            'imu_yaw_deg': math.degrees(struct.unpack_from('<d', imu, 64)[0]),
            'imu_roll_deg': math.degrees(struct.unpack_from('<d', imu, 48)[0]),
            'imu_pitch_deg': math.degrees(struct.unpack_from('<d', imu, 56)[0]),
            'imu_gyro_z_deg_s': math.degrees(struct.unpack_from('<d', imu, 40)[0]),
            'imu_angle_seq': struct.unpack_from('<I', imu, 88)[0],
            'imu_epoch': struct.unpack_from('<I', imu, 92)[0],
        }
        self.samples.append(row)
        return row

    def stable_targets(self):
        address, _ = self.objects['g_motor_feedback']
        previous = None
        for _ in range(5):
            current = tuple(self.target.read32(address + 96 * i + 16) for i in range(4))
            if current == previous:
                return struct.unpack('<4f', struct.pack('<4I', *current))
            previous = current
        raise RuntimeError('Target update crossed all SWD reads')

    def recent_stop(self, label, count, minimum_mv=0):
        states = self.states[-count:]
        return (len(states) == count and self.seconds() - states[-1]['t'] <= 0.15
                and self.samples[-1]['rpi_mode'] == PROTO_STOP
                and all(s['phase'] == label
                        and s['voltage_mv'] >= minimum_mv for s in states))

    def verify_stationary(self, require_imu=False):
        label = 'stationary_imu'
        self.phase(label, 1.0)
        recent = self.samples[-10:]
        if (len(recent) != 10 or not self.recent_stop(label, 10, minimum_mv=8000)
                or not all(row['phase'] == label and not row['faults']
                           and not row['motor_mode'] and not any(row['pwm']) for row in recent)):
            raise RuntimeError('Preflight requires fault-free zero-PWM STOP')
        reference = recent[0]
        if not all(all(abs(a - b) <= 8 for a, b in zip(row['counts'], reference['counts']))
                   for row in recent):
            raise RuntimeError('Preflight: chassis moved during STOP')
        if require_imu:
            if (len({row['imu_angle_seq'] for row in recent}) != 10 or
                not all(fresh_imu_heading(row) for row in recent)):
                raise RuntimeError('Preflight requires fresh fused IMU heading')
            heading_start = projected_heading(reference)
            if not all(math.hypot(*row['imu_gyro_deg_s']) <= 3
                       and abs(math.remainder(projected_heading(row) - heading_start, 360)) <= 1
                       for row in recent):
                raise RuntimeError('Preflight: IMU moved during STOP')

    def phase(self, label, seconds, vx=0, vy=0, omega=0, expected=None, *, servo=0, mech=0,
              send=True, heading_hold=False, strafe_test=False):
        begin = self.seconds()
        deadline = begin + seconds
        next_tx = next_sample = begin
        mode = PROTO_NAV if expected is not None else PROTO_STOP
        saw_nav = False
        speed_window = []
        trim_limit = min(TRIM_CAP_RAD_S, TRIM_WHEEL_FRACTION * abs(vx) / LEVER_MM)
        if strafe_test:
            if heading_hold:
                heading_start = projected_heading(self.samples[-1])
            max_target = (abs(vx) + LEVER_MM * trim_limit) / MM_S_PER_RPM
            count_limit = max(100, 1.25 * max_target)
            window_limit = max(180, 1.5 * max_target)
        else:
            count_limit, window_limit = 100, 180
        while self.seconds() < deadline:
            now = self.seconds()
            if send and now >= next_tx:
                frame = motion_frame(self.seq, mode, vy, vx, omega, servo=servo, mech=mech)
                self.port.write(frame)
                self.commands.append({'phase': label, 't': now, 'hex': frame.hex()})
                self.seq = (self.seq + 1) & 255
                next_tx = now + 0.020
            self.pump(label)
            if now >= next_sample:
                row = self.sample(label)
                next_sample = now + 0.050
                if expected is not None:
                    saw_nav |= row['rpi_mode'] == PROTO_NAV
                    if row['faults']:
                        raise RuntimeError(f'{label}: latched motor fault {row["faults"]}')
                    if max(map(abs, row['control_rpm'])) > window_limit:
                        raise RuntimeError(f'{label}: short-window encoder speed exceeded {window_limit:.1f} RPM')
                    if strafe_test:
                        if heading_hold:
                            yaw = math.remainder(projected_heading(row) - heading_start, 360)
                            row['projected_yaw_delta_deg'] = yaw
                            if not fresh_imu_heading(row):
                                raise RuntimeError(
                                    f'{label}: invalid IMU heading for fusion '
                                    f'(flags={row["odom_flags"]:#x}, age={row["imu_age_ms"]} ms)')
                            if not math.isfinite(yaw) or abs(yaw) > 10:
                                raise RuntimeError(f'{label}: IMU heading deviation exceeded 10 degrees')
                        if max(map(abs, row['pwm'])) >= 500:
                            raise RuntimeError(f'{label}: wheel PWM reached 500 permille')
                    speed_window.append(row)
                    while (len(speed_window) > 2 and
                           row['motor_ms'] - speed_window[1]['motor_ms'] >= 100):
                        speed_window.pop(0)
                    first = speed_window[0]
                    elapsed = row['motor_ms'] - first['motor_ms']
                    if elapsed >= 100 and any(
                        abs(b - a) * 60000 > count_limit * COUNTS_PER_REV * elapsed
                        for a, b in zip(first['counts'], row['counts'])
                    ):
                        raise RuntimeError(f'{label}: 100ms encoder speed exceeded {count_limit:.1f} RPM')
                    if now - begin > 0.24:
                        actual = row['target_rpm']
                        if heading_hold and vx and not vy and not omega:
                            actual = row['stable_target_rpm'] = self.stable_targets()
                            a, b, c, d = (rpm * MM_S_PER_RPM for rpm in actual)
                            trim = (a - b - c + d) / (4 * LEVER_MM)
                            if (not all(map(math.isfinite, actual)) or
                                abs((a + b + c + d) / 4) > 0.5 or
                                abs((-a + b - c + d) / 4 - vx) > 0.5 or
                                abs(trim) > trim_limit + 0.002 or
                                any(x * y <= 0 for x, y in zip(actual, expected))):
                                raise RuntimeError(f'{label}: heading trim violated lateral targets')
                        elif any(abs(x - y) > 0.1 for x, y in zip(actual, expected)):
                            raise RuntimeError(f'{label}: targets disagree with the transmitted motion frame')
            if self.states and self.states[-1]['phase'] == label:
                state = self.states[-1]
                if expected is not None and (
                    state['voltage_mv'] < 8000 or
                    (heading_hold and abs(state['omega_mrad_s']) > 1300)
                ):
                    raise RuntimeError(f'{label}: motor voltage or yaw rate outside test bounds')
            if expected is not None and now - begin > 0.30 and not saw_nav:
                raise RuntimeError(f'{label}: no NAV mode observed over SWD')
            if strafe_test and now - begin > 0.15 and (
                not self.states or now - self.states[-1]['t'] > 0.15 or
                self.states[-1]['phase'] != label or self.samples[-1]['rpi_mode'] != PROTO_NAV
            ):
                raise RuntimeError(f'{label}: stale state frames or inactive NAV mode')
            time.sleep(0.001)
        self.pump(label)
        if expected is not None and not saw_nav:
            raise RuntimeError(f'{label}: no NAV mode observed over SWD')

    def stop_only(self):
        for _ in range(12):
            self.port.write(motion_frame(self.seq, PROTO_STOP, 0, 0, 0))
            self.seq = (self.seq + 1) & 255
            self.pump('finally_stop')
            time.sleep(0.020)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-ready', action='store_true', required=True)
    parser.add_argument('--probe', required=True)
    parser.add_argument('--run', required=True)
    parser.add_argument('--repeat-lateral', action='store_true')
    parser.add_argument('--verify-repair', action='store_true')
    parser.add_argument('--board-check', action='store_true', help='check new-board I/O, IMU, servos and motion')
    parser.add_argument('--skip-servo', action='store_true', help='omit repeated servo movement during board checks')
    parser.add_argument('--heading-hold', action='store_true',
                        help='test heading-hold firmware and enable IMU motion checks')
    parser.add_argument('--clear-debug-timing', action='store_true',
                        help='clear a known SWD timing latch only while stopped')
    parser.add_argument('--trial-ki', type=int, nargs='+', choices=(370, 550, 740, 925))
    stages = parser.add_mutually_exclusive_group()
    stages.add_argument('--stop-only', action='store_true', help='verify firmware, STOP and IMU without NAV')
    stages.add_argument('--strafe-mm-s', type=int, help='single attended strafe: positive right, negative left')
    parser.add_argument('--strafe-seconds', type=float)
    parser.add_argument('--clearance-m', type=float, help='confirmed clear travel in the commanded direction')
    args = parser.parse_args()
    single_strafe = args.strafe_mm_s is not None
    if (single_strafe or args.stop_only) and (
        args.repeat_lateral or args.verify_repair or args.board_check or args.trial_ki
    ):
        parser.error('single strafe and STOP-only modes cannot be combined with legacy plans')
    if single_strafe:
        speed, duration, clearance = args.strafe_mm_s, args.strafe_seconds, args.clearance_m
        if not (100 <= abs(speed) <= 500 and duration is not None and 0.5 <= duration <= 8
                and clearance is not None and math.isfinite(clearance)
                and abs(speed) * (duration + 0.25) / 1000 + 0.5 <= clearance):
            parser.error('require 100-500 mm/s, 0.5-8 s, and clearance for pulse + 0.25 s + 0.5 m')
    elif args.strafe_seconds is not None or args.clearance_m is not None:
        parser.error('duration and clearance require --strafe-mm-s')
    output = Path(__file__).resolve().parent / args.run
    output.mkdir(exist_ok=False)
    plan = REPAIR_PLAN if args.verify_repair else (REPEAT_PLAN if args.repeat_lateral else PLAN)
    if args.board_check:
        plan = REPAIR_PLAN[4:] + REPEAT_PLAN
    if single_strafe:
        direction = 1 if speed > 0 else -1
        plan = (('right' if speed > 0 else 'left', speed, 0, 0, duration,
                 tuple(direction * sign for sign in (-1, 1, -1, 1))),)
    if args.stop_only:
        plan = ()
    report = {'plan': plan, 'imu_motion_guard': args.heading_hold,
              'wheel_order': ['FR', 'FL', 'RL', 'RR'], 'wheel_yaw_sign': -1,
              'states': [], 'samples': [], 'commands': []}
    if single_strafe:
        report['clearance_m'] = clearance
    bench = None
    try:
        ports = [port.device for port in comports()
                 if port.vid == 0x0483 and port.pid == 0x374B
                 and port.serial_number == args.probe]
        if len(ports) != 1:
            raise RuntimeError(f'Expected one matching ST-Link VCP, found {ports}')
        report['port'] = ports[0]
        report['baud'] = 921600
        path, objects, segments = image_info()
        report['axf_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        session = ConnectHelper.session_with_chosen_probe(
            blocking=False, unique_id=args.probe, target_override='stm32h743xx',
            options={'connect_mode': 'live', 'frequency': 2000000,
                     'resume_on_disconnect': False, 'cache.enable_memory': False})
        if session is None:
            raise RuntimeError('ST-Link probe missing')
        with serial.Serial(baudrate=921600, timeout=0, write_timeout=0.1) as port:
            port.dtr = False
            port.rts = False
            port.port = ports[0]
            port.open()
            port.write(motion_frame(0, PROTO_STOP, 0, 0, 0))
            with session:
                target = session.target
                bench = Bench(port, target, objects, report, output)
                original_configs = None
                try:
                    for address, expected in segments:
                        actual = read_block(target, address, len(expected))
                        if actual != expected:
                            offset = next(i for i, (a, b) in enumerate(zip(actual, expected)) if a != b)
                            raise RuntimeError(f'AXF does not match flash at {address + offset:#010x}')
                    report['verified_flash_bytes'] = sum(len(data) for _, data in segments)
                    attached = bench.sample('attached')
                    dhcsr = target.read32(0xE000EDF0)
                    report['dhcsr_on_attach'] = f'{dhcsr:08x}'
                    halted = bool(dhcsr & (1 << 17))
                    if halted:
                        target.resume()
                    if args.board_check:
                        report['board_before'] = bench.board_counters()
                        report['gpio_before'] = bench.read_board_io()
                    before = bench.u32('g_rpi_accepted')
                    bench.phase('preflight_stop', 0.75)
                    report['accepted_stop_frames'] = (bench.u32('g_rpi_accepted') - before) & 0xffffffff
                    if args.board_check:
                        report['board_preflight'] = bench.board_counters()
                    if report['accepted_stop_frames'] < 5 or len(bench.states) < 10:
                        raise RuntimeError('STOP handshake failed')
                    idle = bench.samples[-1]
                    report['preflight_faults'] = idle['faults']
                    known_debug_latch = args.clear_debug_timing or (halted and attached['faults'] == 0)
                    if (known_debug_latch and idle['faults'] == 4
                        and idle['motor_mode'] == 0 and not any(idle['pwm'])):
                        target.write32(objects['g_motor_clear_request'][0], 1)
                        target.flush()
                        bench.phase('after_debug_fault_clear', 0.50)
                        idle = bench.samples[-1]
                        report['cleared_attach_timing_fault'] = idle['faults'] == 0
                    if (idle['faults'] or idle['motor_mode'] != 0 or any(idle['pwm']) or
                        idle['rpi_mode'] != PROTO_STOP or
                        not all(s['voltage_mv'] >= 8000
                                for s in bench.states[-5:])):
                        raise RuntimeError('Preflight requires fault-free STOP and motor voltage >= 8V')
                    report['rtos_before'] = bench.rtos_stats()
                    if single_strafe or args.stop_only:
                        bench.verify_stationary(require_imu=args.heading_hold)
                    if args.board_check:
                        bench.phase('stationary_imu', 4.0)
                        report['board_after_idle'] = bench.board_counters()
                        if args.heading_hold and not all(
                            s['odom_flags'] & 1 for s in bench.samples[-10:]
                        ):
                            raise RuntimeError('Mounted IMU did not enter heading fusion at rest')
                        if not args.skip_servo:
                            bench.check_servos()
                    if args.trial_ki:
                        original_configs = list(bench.configs())
                        if [c[4] for c in original_configs] != [1, -1, -1, 1]:
                            raise RuntimeError('Unexpected active encoder calibration')
                        report['original_configs'] = original_configs
                    for ki in args.trial_ki or (None,):
                        if ki is not None:
                            bench.configure([(kp, ki, slew, min(limit, 250), sign, pad)
                                             for kp, _, slew, limit, sign, pad in original_configs])
                            bench.phase(f'ki{ki}_stop', 0.40)
                        for label, vx, vy, omega, seconds, signs in plan:
                            if ki is not None:
                                label = f'ki{ki}_{label}'
                            magnitude = (abs(vx or vy) or LEVER_MM * abs(omega) / 1000) / MM_S_PER_RPM
                            expected = [sign * magnitude for sign in signs]
                            try:
                                bench.phase(label, seconds, vx, vy, omega, expected,
                                            heading_hold=args.heading_hold, strafe_test=single_strafe)
                            except Exception:
                                if single_strafe:
                                    try:
                                        bench.phase(label + '_abort_stop', 0.80)
                                    except Exception as stop_error:
                                        report['abort_stop_error'] = str(stop_error)
                                raise
                            bench.phase(label + '_stop', 0.80)
                            tail = bench.samples[-1]
                            if tail['motor_mode'] != 0 or tail['faults'] or any(tail['pwm']):
                                raise RuntimeError(f'{label}: STOP did not return four wheels to idle')
                            if single_strafe and not bench.recent_stop(label + '_stop', 5):
                                raise RuntimeError(f'{label}: STOP or fresh UART telemetry missing')
                            print(f'{label}: targets and STOP verified', flush=True)
                    if args.board_check:
                        before = bench.u32('g_rpi_watchdog_trips')
                        rpm = 40 / MM_S_PER_RPM
                        if args.heading_hold:
                            bench.phase('watchdog_nav', 0.22, vx=40, expected=[-rpm, rpm, -rpm, rpm],
                                        heading_hold=True)
                        else:
                            bench.phase('watchdog_nav', 0.22, vy=40, expected=[rpm] * 4)
                        bench.phase('watchdog_silence', 0.48, send=False)
                        watchdog = bench.samples[-1]
                        trips = (bench.u32('g_rpi_watchdog_trips') - before) & 0xffffffff
                        report['watchdog_trips'] = trips
                        if trips != 1 or watchdog['motor_mode'] or watchdog['faults'] or any(watchdog['pwm']):
                            raise RuntimeError('Missing fault-free watchdog stop after UART silence')
                        report['board_after'] = bench.board_counters()
                        report['gpio_after'] = bench.read_board_io()
                    report['rtos_after'] = bench.rtos_stats()
                    if report['rtos_after']['overruns'] != report['rtos_before']['overruns']:
                        raise RuntimeError('Control task overrun during motion test')
                    report['completed'] = True
                finally:
                    try:
                        if target.read32(0xE000EDF0) & (1 << 17):
                            target.resume()
                    finally:
                        try:
                            bench.stop_only()
                            if original_configs is not None:
                                bench.configure(original_configs)
                                report['restored_configs'] = True
                        finally:
                            bench.raw.close()
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
    finally:
        if bench is not None:
            report['crc_errors'] = bench.parser.crc_errors
            report['length_errors'] = bench.parser.length_errors
        (output / 'capture.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print({k: v for k, v in report.items() if k not in ('states', 'samples', 'commands')})
    return 0 if report.get('completed') and not report.get('error') else 1


if __name__ == '__main__':
    sys.exit(main())
