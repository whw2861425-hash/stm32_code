"""Build/flash and exercise the three production servo pulse mailboxes.

AutoDebug owns flash -> halt -> open the selected UART -> resume. Only the servo signal
outputs are exercised, at 1400/1500/1600us. Wheels remain idle. SWD reads
registers and GPIO pad levels without halting a running target. This is not
an external waveform measurement or evidence of physical shaft position.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import struct
import sys
import time
import traceback

from autodebug_motor_test import (ROOT, AutoDebugConfig, AutoDebugEngine,
                                  BinaryMonitor, MotorBench, SerialTestResult)
from motion_command import encode
from autodebug.serial_monitor import score_port

TIM12 = 0x40001800
TIM2 = 0x40000000
GPIOB = 0x58020400
FRAME_US = 20000
ACTIVE_PULSES = (1400, 1500, 1600)
# (timer base, CCR register offset, GPIOB pin, alternate function)
SERVO_OUTPUTS = ((TIM12, 0x34, 14, 2), (TIM2, 0x3c, 10, 1),
                 (TIM2, 0x40, 11, 1))
SERVO_COUNT = len(SERVO_OUTPUTS)


def select_serial_port(ports, config, allow_vcp=False, preferred_serial=None):
    """Prefer ordinary USB UARTs; VCP fallback requires prior user approval."""
    normal, virtual = [], []
    markers = ('stlink', 'st-link', 'st link', 'jlink', 'j-link',
               'daplink', 'dap-link', 'cmsis-dap', 'virtual com',
               'virtual serial', 'vcp')
    for port in ports:
        description, hwid = port.description or '', port.hwid or ''
        rank = score_port(description, hwid, config)
        if rank < 0:
            continue
        text = (description + ' ' + hwid).lower()
        # Some DAPLink CDC ports have the generic Windows "USB serial device"
        # description. Recognize the debugger VID/PID as well as its name.
        debugger_id=any(value in text for value in ('vid:pid=0d28:4001','vid:pid=0483:374b'))
        destination = virtual if debugger_id or any(word in text for word in markers) else normal
        destination.append((rank, port.device, port))
    if not normal and allow_vcp and preferred_serial:
        virtual=[item for item in virtual if getattr(item[2],'serial_number',None)==preferred_serial]
        if not virtual:raise ValueError('Approved debugger VCP identity is not connected')
    candidates = normal or (virtual if allow_vcp else [])
    if not candidates:
        if virtual:
            raise ValueError('Only debugger VCP is available; ask the user before --allow-vcp')
        raise ValueError('No eligible serial device is connected')
    return sorted(candidates, key=lambda item: (-item[0], item[1]))[0][2]


def stable_level(before, after, pulse, frame_us=FRAME_US):
    """Expected pad level if the two counter reads bracket no PWM edge."""
    if pulse == 0:
        return 0
    if not 0 <= before <= after < frame_us:
        return None
    if after < pulse:
        return 1
    if before >= pulse:
        return 0
    return None


class ServoBench(MotorBench):
    def __init__(self, probe, monitor, output, channels=(0,1,2)):
        super().__init__(probe, monitor, output)
        if not channels or len(set(channels))!=len(channels) or any(c not in range(SERVO_COUNT) for c in channels):
            raise ValueError('Select unique servo channels 0..2')
        self.channels=tuple(channels)
        self.final_state = None

    def pulses(self, name):
        return list(struct.unpack(f'<{SERVO_COUNT}H', bytes(
            self.t.read_memory_block8(self.s[name], 2 * SERVO_COUNT))))

    def request(self, channel, pulse):
        if channel not in range(SERVO_COUNT) or pulse not in (0, *ACTIVE_PULSES):
            raise ValueError('Bounded bench: channels 0..2, pulse 0/1400/1500/1600 only')
        if pulse and channel not in getattr(self,'channels',range(SERVO_COUNT)):
            raise ValueError('Cannot activate an unselected servo')
        self.t.write16(self.s['g_servo_request_us'] + 2 * channel, pulse)
        self.t.flush()

    def motor_idle(self):
        with self.monitor._lock:
            frame = self.monitor.frames[-1] if self.monitor.frames else None
        assert frame is not None, 'No UART telemetry'
        assert frame[25] == 0 and frame[27] == 0, 'Chassis fault or active mode'
        assert all(frame[1 + 6*i] == 0 and frame[5 + 6*i] == 0 for i in range(4)), \
            'Wheel target/output became nonzero'
        assert self.t.read32(self.s['g_rtos_stats'] + 8) == 0, 'RTOS overrun'

    def output_is(self, expected):
        return (len(expected) == SERVO_COUNT and
                self.pulses('g_servo_applied_us') == expected and
                self.pulses('g_servo_request_us') == expected and
                all(self.t.read32(timer + ccr) == expected[ch]
                    for ch, (timer, ccr, _, _) in enumerate(SERVO_OUTPUTS)))

    def observe(self, label, expected, seconds=.8):
        self.wait(lambda: self.output_is(expected))
        time.sleep(.05)  # Allow more than two preload-update frames.
        started = time.monotonic()
        levels = [{'high': 0, 'low': 0, 'stable_matches': 0,
                   'ambiguous': 0} for _ in range(SERVO_COUNT)]
        timers = sorted({item[0] for item in SERVO_OUTPUTS})
        with self.monitor._lock:
            initial_frame_count = len(self.monitor.frames)
        while time.monotonic() - started < seconds:
            self.motor_idle()
            before = {timer: self.t.read32(timer + 0x24) & 0xffff for timer in timers}
            pins = self.t.read32(GPIOB + 0x10)
            after = {timer: self.t.read32(timer + 0x24) & 0xffff for timer in timers}
            row = {'label': label, 'board_ms': self.u32('uwTick'),
                   'counter_before': before, 'counter_after': after,
                   'gpio_idr': pins, 'expected_us': expected[:]}
            self.rows.append(row)
            for ch, pulse in enumerate(expected):
                timer, _, pin, _ = SERVO_OUTPUTS[ch]
                actual = (pins >> pin) & 1
                levels[ch]['high' if actual else 'low'] += 1
                predicted = stable_level(before[timer], after[timer], pulse, 3003 if timer == TIM12 else FRAME_US)
                if predicted is None:
                    levels[ch]['ambiguous'] += 1
                else:
                    assert actual == predicted, f'{label} PB{pin}: GPIO/phase mismatch {row}'
                    levels[ch]['stable_matches'] += 1
        with self.monitor._lock:
            assert len(self.monitor.frames) > initial_frame_count + 5, 'UART telemetry stopped'
        for ch, pulse in enumerate(expected):
            pin = SERVO_OUTPUTS[ch][2]
            assert levels[ch]['low'] >= 3, f'PB{pin}: no low levels'
            assert levels[ch]['stable_matches'] >= 3, f'PB{pin}: insufficient stable observations'
            if pulse:
                assert levels[ch]['high'] >= 1, f'PB{pin}: no high level observed'
            else:
                assert levels[ch]['high'] == 0, f'PB{pin}: disabled output went high'
        assert self.output_is(expected), 'Output changed unexpectedly'
        self.record(label, commanded_us=expected, gpio_observations=levels)

    def validate_configuration(self):
        all_regs = {}
        for timer, mask, ccmr, shifts in ((TIM12, 0x1, 0x18, (0,)),
                                          (TIM2, 0x1100, 0x1c, (0, 8))):
            regs = {name: self.t.read32(timer + offset) for name, offset in
                    (('cr1', 0), ('ccmr', ccmr), ('ccer', 0x20),
                     ('psc', 0x28), ('arr', 0x2c))}
            assert regs['psc'] == 199 and regs['arr'] == (3003 if timer == TIM12 else FRAME_US) - 1
            assert regs['cr1'] & 1 and regs['ccer'] & mask == mask
            assert regs['ccer'] & (mask << 1) == 0  # Active high.
            for shift in shifts:
                assert (regs['ccmr'] >> shift) & 0x10073 == 0x60
                assert (regs['ccmr'] >> shift) & 8
            if timer == TIM12:
                assert regs['ccer'] & 0x10 == 0, 'PB15 must stay disabled'
            all_regs[hex(timer)] = regs
        moder = self.t.read32(GPIOB)
        afrh = self.t.read32(GPIOB + 0x24)
        for _, _, pin, af in SERVO_OUTPUTS:
            assert (moder >> (2 * pin)) & 3 == 2, 'Servo pin not in AF mode'
            assert (afrh >> (4 * (pin - 8))) & 15 == af, 'Wrong servo pin AF'
        assert not self.t.is_halted(), 'CPU halted during servo validation'
        self.record('timer_and_pin_configuration', registers=all_regs,
                    gpiob_moder=moder, gpiob_afrh=afrh)

    def park(self):
        for channel in range(SERVO_COUNT):
            self.request(channel, 0)
        self.wait(lambda: self.output_is([0] * SERVO_COUNT))
        time.sleep(.05)
        self.monitor._ser.write(encode(stop=True))
        self.monitor._ser.flush()
        time.sleep(.15)
        self.motor_idle()
        self.final_state = {
            'servo_us': self.pulses('g_servo_applied_us'),
            'ccr_us': [self.t.read32(timer + ccr) for timer, ccr, _, _ in SERVO_OUTPUTS],
            'gpio_levels': self.t.read32(GPIOB + 0x10) &
                           sum(1 << item[2] for item in SERVO_OUTPUTS),
            'rtos_overruns': self.t.read32(self.s['g_rtos_stats'] + 8),
            'cfsr': self.t.read32(0xe000ed28),
            'hfsr': self.t.read32(0xe000ed2c),
            'cpu_halted': self.t.is_halted()}
        assert not any(self.final_state[key] for key in
                       ('gpio_levels', 'rtos_overruns', 'cfsr', 'hfsr', 'cpu_halted'))

    def exercise_outputs(self):
        for channel in self.channels:
            for pulse in (1500, 1400, 1600, 1500):
                self.request(channel, pulse)
                expected = [0] * SERVO_COUNT
                expected[channel] = pulse
                self.observe(f'channel_{channel}_{pulse}', expected)
            self.request(channel, 0)
            self.observe(f'channel_{channel}_disabled', [0] * SERVO_COUNT, .3)

        current = [0] * SERVO_COUNT
        for channel in self.channels:
            current[channel]=ACTIVE_PULSES[channel]
            self.request(channel,current[channel])
        self.observe('selected_channels_independent', current)
        for channel in self.channels:
            self.request(channel, 0)
            current[channel] = 0
            self.observe(f'stop_channel_{channel}_preserves_others', current[:])
            self.request(channel, 1500)
            current[channel] = 1500
        self.wait(lambda: self.output_is(current))

        for channel in self.channels:
            for invalid in (1, 499, 2501, 65535):
                before = self.u32('g_servo_invalid_requests')
                self.t.write16(self.s['g_servo_request_us'] + 2 * channel, invalid)
                self.t.flush()
                self.wait(lambda: self.u32('g_servo_invalid_requests') == (before + 1) & 0xffffffff)
                assert self.output_is(current), 'Invalid request changed an output'
                self.motor_idle()
        self.record('invalid_mailboxes_rejected', cases=4 * len(self.channels),
                    invalid_requests=self.u32('g_servo_invalid_requests'))

    def run(self):
        passed, error, cleanup_error = False, None, None
        try:
            self.wait(lambda: len(self.monitor.frames) >= 5, 3)
            self.monitor._ser.write(encode(stop=True))
            self.monitor._ser.flush()
            self.put('g_telemetry_units', 0, '<B')
            time.sleep(.15)
            self.motor_idle()
            self.validate_configuration()
            self.observe('boot_no_pulses', [0] * SERVO_COUNT, .3)

            self.exercise_outputs()
            passed = True
        except BaseException as exc:
            error = str(exc)
            raise
        finally:
            try:
                self.park()
            except BaseException as exc:
                cleanup_error = str(exc)
            self.output.write_text(json.dumps({
                'passed': passed and not cleanup_error, 'error': error,
                'cleanup_error': cleanup_error,
                'execution': 'AutoDebug engine build/flash/halt/open UART/resume',
                'command_transport': 'SWD production servo mailboxes; UART wheel STOP only',
                'pulse_bounds_us': [1400, 1600], 'checks': self.checks,
                'selected_channels': list(self.channels),
                'samples': self.rows, 'final_state': self.final_state,
                'limitations': ['No external waveform or shaft-position measurement',
                    'Angle/timed-move APIs verified by existing host tests; board phase uses pulse mailbox',
                    'Disabling PWM does not switch servo power off']},
                indent=2, ensure_ascii=False), encoding='utf-8')
            if cleanup_error:
                raise RuntimeError('Servo/chassis park failed: ' + cleanup_error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='tests/servo3_board_20261026.json')
    parser.add_argument('--allow-vcp', action='store_true',
                        help='Use debugger VCP only after explicit user approval')
    parser.add_argument('--vcp-serial',help='Serial identity of an explicitly approved VCP; default is probe identity')
    parser.add_argument('--servo',choices=('all','analog','digital','third'),default='all')
    args = parser.parse_args()
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json':
        parser.error('Output must be project-local JSON')
    if any(output.with_suffix(ext).exists() for ext in ('.json', '.csv', '.bin')):
        parser.error('Do not overwrite existing evidence')
    output.parent.mkdir(parents=True, exist_ok=True)
    config = AutoDebugConfig.load(str(ROOT / 'autodebug.config.yaml'))
    from serial.tools import list_ports
    try:
        port = select_serial_port(list_ports.comports(), config.serial, args.allow_vcp,
                                  preferred_serial=args.vcp_serial or config.debugger.probe_id)
    except ValueError as exc:
        parser.error(str(exc))
    # Ignore historical port numbers. Bind the automatically identified device
    # for this run only; do not persist a fixed COM number to project settings.
    config.serial.port = port.device
    channels={'all':(0,1,2),'analog':(0,),'digital':(1,),'third':(2,)}[args.servo]
    print(json.dumps({'selected_serial_device': port.description,
                      'runtime_port': port.device, 'hwid': port.hwid},
                     ensure_ascii=False), flush=True)
    monitor = BinaryMonitor(config.serial)
    engine = AutoDebugEngine(config)
    engine.serial_mon = monitor
    original_wait = monitor.wait_for_result

    def after_servo_test(**kwargs):
        if monitor._ser is None:
            return original_wait(**kwargs)  # Preserve SERIAL_UNAVAILABLE verdict.
        bench = ServoBench(engine.probe, monitor, output, channels)
        try:
            bench.run()
        except BaseException as exc:
            traceback.print_exc()
            tb = traceback.extract_tb(exc.__traceback__)[-1]
            return SerialTestResult(False, False, f'[TEST FAILED] servo bench: {exc}',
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

    monitor.wait_for_result = after_servo_test
    report = ROOT / 'MDK-ARM/diagnostic_report.json'
    if report.exists():
        shutil.copyfile(report, output.with_suffix('.previous_diagnostic.json'))
    try:
        result = engine.run_closed_loop(str(ROOT / 'MDK-ARM/TB6612.uvprojx'))
        if result.report_path:
            shutil.copyfile(result.report_path, output.with_suffix('.diagnostic.json'))
        print(json.dumps({'status': result.final_status, 'exit_code': result.exit_code,
                          'report_path': result.report_path}, ensure_ascii=False), flush=True)
        return result.exit_code
    finally:
        monitor.close()
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with output.with_suffix('.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(monitor.frames)
        paths = [output, output.with_suffix('.csv'), output.with_suffix('.bin'),
                 output.with_suffix('.diagnostic.json'), Path(__file__),
                 ROOT / 'MDK-ARM/TB6612/TB6612.hex', ROOT / 'Core/Src/servo.c']
        output.with_suffix('.sha256.json').write_text(json.dumps({
            str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in paths if p.exists()}, indent=2), encoding='utf-8')


if __name__ == '__main__':
    sys.exit(main())
