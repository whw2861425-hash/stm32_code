"""Attended check of the newly built production image on the lifted chassis."""

import argparse
from collections import Counter
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
import struct
import sys
import time

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from serial import Serial
from serial.tools import list_ports

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
IMAGE = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
sys.path[:0] = [str(ROOT / 'tools')]
from autodebug_servo_test import AutoDebugConfig, select_serial_port
from autodebug.hardware_probe import HardwareProbe
from pi_sim import crc16, decode_state, encode_motion

GPIOE = 0x58021000
GPIOC = 0x58020800
WHEEL_CCR = 0x40000C34
SERVO_CCR = (0x40001834, 0x40001838, 0x40000040)
HEADER = (ROOT / 'Core/Inc/app_config.h').read_text(encoding='utf-8')


def config_value(name):
    return int(re.search(rf'^#define\s+{name}\s+(\d+)', HEADER, re.M)[1])


def check(condition, description):
    if not condition:
        raise RuntimeError(description)


def verify_flash(target, image):
    checked = 0
    for segment in image.iter_segments():
        base = segment['p_paddr']
        if segment['p_type'] != 'PT_LOAD' or not 0x08000000 <= base < 0x08200000:
            continue
        data = segment.data()
        for offset in range(0, len(data), 2048):
            block = data[offset:offset + 2048]
            actual = bytes(target.read_memory_block8(base + offset, len(block)))
            check(actual == block, f'Flash mismatch at 0x{base + offset:08X}')
        checked += len(data)
    check(checked > 100000, 'Expected full application flash image')
    return checked


class Bench:
    def __init__(self, target, uart, symbols):
        self.target, self.uart, self.symbols = target, uart, symbols
        self.sequence = 0
        self.buffer = bytearray()
        self.frames = Counter()
        self.last = {}
        self.bad_frames = 0

    def word(self, name):
        return self.target.read32(self.symbols[name])

    def byte(self, name):
        return self.target.read8(self.symbols[name])

    def send(self, mode=0, speeds=(0, 0, 0), servo=0, mech=0, angle=0, nav=None):
        packet = encode_motion(self.sequence, mode, *speeds, servo, mech, angle)
        if nav is not None:
            body = b'\x12\x18' + packet[4:-2] + struct.pack('<IIIB', *nav)
            packet = b'\xaa\x55' + body + struct.pack('<H', crc16(body))
        self.uart.write(packet)
        self.sequence = (self.sequence + 1) % 256

    def pump(self):
        self.buffer.extend(self.uart.read(8192))
        while len(self.buffer) >= 4:
            start = self.buffer.find(b'\xaa\x55')
            if start < 0:
                del self.buffer[:-1]
                return
            del self.buffer[:start]
            if len(self.buffer) < 4:
                return
            kind, length = self.buffer[2:4]
            if (kind, length) not in ((0x11, 21), (0x13, 43)):
                del self.buffer[:1]
                self.bad_frames += 1
                continue
            if len(self.buffer) < length + 6:
                return
            packet = bytes(self.buffer[:length + 6])
            if crc16(packet[2:-2]) != int.from_bytes(packet[-2:], 'little'):
                del self.buffer[:1]
                self.bad_frames += 1
                continue
            del self.buffer[:length + 6]
            if kind == 0x11:
                state = decode_state(packet)
            else:
                values = struct.unpack('<BiiihhhHIIIIIBB', packet[4:-2])
                keys = ('seq', 'x_mm', 'y_mm', 'yaw_cdeg', 'v_y', 'v_x', 'omega',
                        'voltage_mv', 'session', 'epoch', 'stamp', 'odom_flags',
                        'faults', 'status', 'mode')
                state = dict(zip(keys, values))
            self.frames[kind] += 1
            self.last[kind] = state

    def run(self, seconds, command=None, watch=None):
        start = time.monotonic()
        next_send = next_watch = start
        while (now := time.monotonic()) < start + seconds:
            if command is not None and now >= next_send:
                self.send(**command)
                next_send = now + .02
            self.pump()
            if watch is not None and now >= next_watch:
                watch(round(now - start, 4))
                next_watch = now + .065
            time.sleep(.002)
        self.pump()

    def wheels(self):
        # Four 96-byte MotorFeedback records followed by time, fault and mode.
        addr = self.symbols['g_motor_feedback']
        raw = bytes(self.target.read_memory_block8(addr, 400))
        offsets = [96 * index for index in range(4)]
        return {
            'ticks': [struct.unpack_from('<q', raw, offset + 8)[0] for offset in offsets],
            'rpm': [round(struct.unpack_from('<f', raw, offset + 36)[0], 2) for offset in offsets],
            'pwm': [struct.unpack_from('<h', raw, offset + 88)[0] for offset in offsets],
            'faults': struct.unpack_from('<I', raw, 388)[0],
            'motor_mode': struct.unpack_from('<I', raw, 396)[0],
            'link_mode': self.byte('g_rpi_mode'),
            'mcu_ms': self.word('uwTick'),
        }

    def stop_state(self, *, require_fault_free=True):
        state = self.wheels()
        state['ccr'] = [self.target.read32(WHEEL_CCR + index * 4) for index in range(4)]
        check(not any(state['pwm'] + state['ccr']), f'Nonzero wheel PWM: {state}')
        check(not (state['motor_mode'] or state['link_mode']), f'Unexpected stop state: {state}')
        if require_fault_free:
            check(not state['faults'], f'Latched motor fault while stopped: {state}')
        return state

    def servos(self):
        raw = bytes(self.target.read_memory_block8(self.symbols['g_servo_applied_us'], 6))
        return {'applied_us': list(struct.unpack('<3H', raw)),
                'ccr_us': [self.target.read32(offset) for offset in SERVO_CCR]}

    def driver_b(self):
        return {
            'ccr': self.target.read32(WHEEL_CCR + 4),
            'arr': self.target.read32(0x40000C2C),
            'pwm_mode': (self.target.read32(0x40000C18) >> 12) & 7,
            'pwm_enabled': (self.target.read32(0x40000C20) >> 4) & 1,
            'direction_pins': (self.target.read32(GPIOC + 0x10) >> 2) & 3,
        }

    def gpio(self):
        mode, pull, inputs, outputs = [self.target.read32(GPIOE + off) for off in (0, 12, 16, 20)]
        pins = (13, 12, 14, 15)
        return {'dip_modes': [(mode >> (2 * pin)) & 3 for pin in pins],
                'dip_pulls': [(pull >> (2 * pin)) & 3 for pin in pins],
                'dip_mask': sum(((inputs >> pin) & 1) << index for index, pin in enumerate(pins)),
                'pe8_mode': (mode >> 16) & 3, 'pe8_idr': (inputs >> 8) & 1, 'pe8_odr': (outputs >> 8) & 1}


def exercise(bench, report):
    close, opened = (config_value(name) for name in ('GRIPPER_CLOSE_US', 'GRIPPER_OPEN_US'))
    up, down = (config_value(name) for name in ('GIMBAL_UP_US', 'GIMBAL_DOWN_US'))
    bench.run(1.0)
    check(bench.frames[0x11] >= 25, 'No sustained v3 startup telemetry')
    report['boot'] = {'telemetry': bench.last[0x11], 'frames': bench.frames[0x11],
                      'stop': bench.stop_state(), 'servo': bench.servos(), 'gpio': bench.gpio()}
    check(list(report['boot']['servo'].values()) == [[close, up, 500]] * 2, 'Wrong boot servo values')
    gpio = report['boot']['gpio']
    check(gpio['dip_modes'] == [0] * 4 and gpio['dip_pulls'] == [2] * 4, f'Wrong DIP configuration: {gpio}')
    check((gpio['pe8_mode'], gpio['pe8_idr'], gpio['pe8_odr']) == (1, 0, 0), f'PE8 not low: {gpio}')
    report['imu'] = {name: bench.word('g_imu_' + name) for name in
                     ('rx_bytes', 'rx_errors', 'rx_dropped', 'sample_age_ms', 'detected_baud')}
    report['imu']['online'] = bench.byte('g_imu_online')
    report['imu']['accel_g'] = struct.unpack('<3d', bytes(bench.target.read_memory_block8(bench.symbols['g_imu_sample'], 24)))
    check(report['imu']['online'] and report['imu']['sample_age_ms'] < 100, 'IMU data stale or unavailable')
    print('Boot telemetry, IMU, GPIO and motor idle verified', flush=True)

    report['servo_steps'] = []
    for name, servo, mech, angle, expected in (
        ('PB14 open', 0, 2, 0, [opened, up, 500]), ('PB14 close', 0, 1, 0, [close, up, 500]),
        ('PB15 down', 2, 0, 0, [close, down, 500]), ('PB15 up', 1, 0, 0, [close, up, 500]),
        ('PB11 63 degrees', 0, 0, 63, [close, up, 1200]), ('PB11 117 degrees', 0, 0, 117, [close, up, 1800]),
        ('PB11 return', 0, 0, 0, [close, up, 500]),
    ):
        bench.run(1.0, dict(servo=servo, mech=mech, angle=angle))
        actual = bench.servos()
        report['servo_steps'].append(dict(name=name, expected=expected, **actual))
        check(list(actual.values()) == [expected] * 2, f'{name} servo mismatch: {actual}')
        bench.stop_state()
        print(name, actual, flush=True)


def exercise_wheels(bench, report, diagnostic=False):
    bench.run(.60, {})
    check(bench.last[0x11]['voltage_mv'] >= 8000, 'Motor supply below 8 V')
    report['wheel_trials'] = []
    failures = []
    for name, speeds, signs in (
        ('forward', (80, 0, 0), (1, 1, 1, 1)), ('reverse', (-80, 0, 0), (-1, -1, -1, -1)),
        ('right', (0, 80, 0), (-1, 1, -1, 1)), ('left', (0, -80, 0), (1, -1, 1, -1)),
        ('ccw', (0, 0, 300), (1, -1, -1, 1)), ('cw', (0, 0, -300), (-1, 1, 1, -1)),
    ):
        before = bench.stop_state()
        frames = bench.frames[0x11]
        samples = []
        trial = dict(name=name, speeds=speeds, expected_signs=signs, samples=samples)
        report['wheel_trials'].append(trial)

        def observe(elapsed):
            state = dict(elapsed=elapsed, **bench.wheels())
            if diagnostic:
                state['b_driver'] = bench.driver_b()
            samples.append(state)
            check(not state['faults'] and max(map(abs, state['rpm'])) <= 45, f'{name} wheel safety limit: {state}')
            check(not diagnostic or abs(state['pwm'][1]) <= 550, f'{name} B wheel exceeded retest duty bound: {state}')
            check(bench.last[0x11]['voltage_mv'] >= 7500, 'Motor supply below 7.5 V during motion')
            check(elapsed < .2 or bench.frames[0x11] > frames, 'UART telemetry stalled during motion')

        try:
            bench.run(1.45 if diagnostic else 1.2, dict(mode=1, speeds=speeds), observe)
            moving = bench.wheels()
        finally:
            bench.run(.65, {})
        trial['ticks'] = [after - start for after, start in zip(moving['ticks'], before['ticks'])]
        trial['stop'] = bench.stop_state()
        trial['pass'] = moving['link_mode'] == 1 and all(
            delta * sign > 300 for delta, sign in zip(trial['ticks'], signs))
        print(name, trial['ticks'], 'PASS' if trial['pass'] else 'FAIL', flush=True)
        if not trial['pass']:
            failures.append(f'{name}: unexpected encoder motion {trial["ticks"]}')
        if failures and (not diagnostic or name == 'reverse'):
            break
    check(not failures, ' / '.join(failures))


def observe_dips(bench, report):
    expected = [0, 1, 0, 2, 0, 4, 0, 8, 0]
    start = time.monotonic()
    last = None
    stable_from = start
    previous_stable = None
    record = []
    cursor = 0
    print('DIP CAPTURE READY: 0 -> 1 -> 0 -> 2 -> 0 -> 4 -> 0 -> 8 -> 0', flush=True)
    while (now := time.monotonic()) - start < 75 and cursor < len(expected):
        io = bench.gpio()
        mask = io['dip_mask']
        if mask != last:
            last, stable_from = mask, now
        if now - stable_from >= .13 and mask != previous_stable:
            previous_stable = mask
            record.append({'seconds': round(now - start, 3), 'mask': mask})
            if mask == expected[cursor]:
                cursor += 1
            print(f'DIP {mask:X}: {cursor}/{len(expected)} expected readings', flush=True)
        bench.pump()
        time.sleep(.013)
    report['dips'] = dict(expected=expected, observed=record, matched=cursor,
                          gpio=bench.gpio(), pass_=cursor == len(expected))


def observe_encoders(bench, report):
    original = bench.stop_state()['ticks']
    maximum = [0] * 4
    samples = []

    def observe(elapsed):
        state = bench.stop_state()
        delta = [ticks - start for ticks, start in zip(state['ticks'], original)]
        samples.append({'elapsed': elapsed, 'delta': delta})
        for index, count in enumerate(delta):
            maximum[index] = max(maximum[index], abs(count))

    print('PASSIVE ENCODER CAPTURE READY (all wheel PWM zero)', flush=True)
    bench.run(40, watch=observe)
    report['passive_encoders'] = {'baseline': original, 'samples': samples, 'max_abs_delta': maximum}
    print('Passive encoder peak counts A/B/C/D:', maximum, flush=True)


def exercise_static(bench, report):
    bench.run(.60, {})
    report['before_static'] = bench.stop_state()
    old_trips = bench.word('g_rpi_watchdog_trips')
    bench.run(.22, dict(mode=1))
    check(bench.byte('g_rpi_mode') == 1, 'Watchdog trial did not enter NAV')
    last_heartbeat = bench.word('heartbeat_ms')
    changes = []
    def check_watchdog(elapsed):
        if not changes and bench.byte('g_rpi_mode') == 0:
            changes.append(bench.word('uwTick') - last_heartbeat)
    bench.run(.40, watch=check_watchdog)
    report['watchdog'] = {'first_stop_observed_after_heartbeat_ms': changes,
                          'trip_delta': bench.word('g_rpi_watchdog_trips') - old_trips,
                          'stop': bench.stop_state()}
    check(report['watchdog']['trip_delta'] == 1 and changes and 200 <= changes[0] <= 290,
          f'Watchdog timing unexpected: {report["watchdog"]}')
    print('Watchdog exited zero-speed NAV', report['watchdog'], flush=True)

    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        bench.run(.10, dict(nav=(0, 0, 0, 0)))
        detail = bench.last.get(0x13)
        if detail and detail['status'] == 3 and not detail['faults']:
            session = 0x26112601
            bench.send(nav=(session, detail['epoch'], detail['stamp'], 1))
            bench.run(.07)
            if bench.last[0x13]['session'] == session:
                report['navigation_arm'] = bench.last[0x13]
                break
    bench.run(.12, dict(nav=(0, 0, 0, 0)))
    report['navigation_release'] = bench.last.get(0x13)
    check('navigation_arm' in report and report['navigation_release']['session'] == 0,
          f'Navigation stationary handshake failed: {report["navigation_release"]}')
    print('Navigation arm/release confirmed while stationary', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--lifted-and-vcp-confirmed', action='store_true')
    mode.add_argument('--static-followup', action='store_true')
    mode.add_argument('--encoder-passive', action='store_true')
    mode.add_argument('--powered-retest', action='store_true')
    args = parser.parse_args()
    cfg = AutoDebugConfig.load(str(ROOT / 'autodebug.config.yaml'))
    ports = list_ports.comports()
    probe_ids = {p.unique_id for p in ConnectHelper.get_all_connected_probes(blocking=False)}
    matched = [p for p in ports if p.serial_number in probe_ids and p.vid == 0x0483]
    check(len(matched) == 1, 'Could not identify one matching ST-Link and VCP')
    cfg.debugger.probe_id = matched[0].serial_number
    port = select_serial_port(ports, cfg.serial, True, cfg.debugger.probe_id)
    probe = HardwareProbe(cfg.debugger)
    report = {'time': datetime.now().astimezone().isoformat(), 'port': port.device,
              'baud': config_value('UART1_BAUDRATE'), 'device_identity': port.hwid,
              'hex_sha256': hashlib.sha256(IMAGE.with_suffix('.hex').read_bytes()).hexdigest()}
    bench = None
    with IMAGE.open('rb') as file:
        image = ELFFile(file)
        symbols = {entry.name: entry['st_value'] for entry in image.get_section_by_name('.symtab').iter_symbols()}
        try:
            check(probe.open(), 'Could not open SWD')
            if not args.lifted_and_vcp_confirmed:
                probe.target.reset_and_halt()
                report['reset_for_static_followup'] = True
            else:
                probe.clear_fault_registers()
                result = probe.flash(str(IMAGE), halt_after=True)
                report['flash'] = asdict(result)
                check(result.success and result.halted and probe.target.is_halted(), f'Flash failed: {result}')
                report['verified_flash_bytes'] = verify_flash(probe.target, image)
                print(f'Flash verified: {report["verified_flash_bytes"]} bytes', flush=True)
            with Serial(baudrate=report['baud'], timeout=0, write_timeout=.2) as uart:
                uart.dtr = uart.rts = False
                uart.port = port.device
                uart.open()
                report['halted_when_serial_opened'] = probe.target.is_halted()
                check(report['halted_when_serial_opened'] and probe.resume(), 'Halt/open/resume sequence failed')
                bench = Bench(probe.target, uart, symbols)
                try:
                    if args.static_followup:
                        bench.run(.60)
                        bench.stop_state()
                        observe_dips(bench, report)
                    elif args.encoder_passive:
                        bench.run(.60)
                        observe_encoders(bench, report)
                    elif args.powered_retest:
                        exercise_wheels(bench, report, diagnostic=True)
                    else:
                        exercise(bench, report)
                        exercise_wheels(bench, report)
                    if args.lifted_and_vcp_confirmed or args.static_followup:
                        exercise_static(bench, report)
                finally:
                    bench.run(.50, {})
                    report['final_stop'] = bench.stop_state(require_fault_free=False)
                    report['final_gpio'] = bench.gpio()
        except BaseException as exc:
            report['error'] = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            if report.get('flash', {}).get('success') or report.get('reset_for_static_followup'):
                probe.resume()
            probe.close()
            if bench is not None:
                report['frames_received'] = dict(bench.frames)
                report['invalid_frames'] = bench.bad_frames
            output = HERE / f'board_{datetime.now():%H%M%S_%f}.json'
            output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
            print(f'Results: {output}', flush=True)


if __name__ == '__main__':
    main()
