"""Exercise the servo pulse mailboxes over SWD only, without a UART link.

Attaches to the running target, clears the timing fault that a debugger halt
latches, then drives ``g_servo_request_us`` and checks the applied pulse, the
TIM12/TIM2 compare registers and the GPIOB pad levels. Wheel outputs must
stay at zero duty for the whole run. This is a register/pad check, not an
external waveform or shaft-position measurement.
"""
from pathlib import Path
import argparse
import hashlib
import json
import random
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

TIM12, TIM2 = 0x40001800, 0x40000000
TIM5 = 0x40000C00
GPIOB = 0x58020400
CCR = (TIM12 + 0x34, TIM2 + 0x3c, TIM2 + 0x40)   # PB14, PB10, PB11
PIN = (14, 10, 11)
FRAME_US = 20000
PULSES = (1500, 1400, 1600)
INVALID = (1, 499, 2501, 65535)


def symbols():
    with (ROOT / 'MDK-ARM/TB6612/TB6612.axf').open('rb') as handle:
        elf = ELFFile(handle)
        section = elf.get_section_by_name('.symtab')
        if section is None:
            raise SystemExit('ELF has no symbol table')
        return {item.name: item['st_value'] for item in section.iter_symbols()
                if item['st_info']['type'] == 'STT_OBJECT'}


class Bench:
    def __init__(self, target, sym):
        self.t, self.sym = target, sym
        self.rows, self.checks, self.torn = [], [], 0

    def u16(self, name, index=0):
        return struct.unpack('<H', bytes(self.t.read_memory_block8(
            self.sym[name] + 2 * index, 2)))[0]

    def u32(self, name):
        return self.t.read32(self.sym[name])

    def put16(self, name, value, index=0, verify=True):
        # A 16-bit transfer is one SWD write: no read-modify-write that could
        # clobber the neighbour the firmware is updating at the same time.
        # Invalid values are reverted by Servo_Process within a tick, so they
        # must not be verified or retried: a retry would count as a second
        # rejection.
        address = self.sym[name] + 2 * index
        for _ in range(3):
            self.t.write_memory(address, value & 0xFFFF, transfer_size=16)
            self.t.flush()
            if not verify or self.u16(name, index) == value:
                return
            self.torn += 1
        raise AssertionError(f'{name}[{index}]: SWD write of {value} did not stick')

    def request(self, channel, pulse):
        self.put16('g_servo_request_us', pulse, channel)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if self.u16('g_servo_applied_us', channel) == pulse:
                return
            time.sleep(0.005)
        raise AssertionError(
            f'channel {channel}: request {pulse}us never applied '
            f'(applied={self.pulses()} request={self.pulses("g_servo_request_us")})')

    def pulses(self, name='g_servo_applied_us'):
        return [self.u16(name, i) for i in range(3)]

    def registers(self):
        return [self.t.read32(addr) for addr in CCR]

    def outputs_hold_pulses(self, label):
        """Re-read after a settle, so one torn SWD read cannot fail the check."""
        for _ in range(20):
            if self.pulses() == list(PULSES) and self.registers() == list(PULSES):
                return
            time.sleep(0.02)
        raise AssertionError(
            f'{label}: rejected request changed an output '
            f'(applied={self.pulses()} ccr={self.registers()})')

    def wheel_duty(self):
        return [self.t.read32(TIM5 + offset) for offset in (0x34, 0x38, 0x3C, 0x40)]

    def sample_pins(self, expected, samples=600):
        """Confirm each pad really toggles; pulse width is proven by the CCR check.

        One SWD read takes longer than a 1.5 ms pulse, so sampling cannot judge
        the phase; it only proves the timer drives the pad at all.
        """
        counts = [[0, 0, 0] for _ in range(3)]  # low, high, unexpected high
        for _ in range(samples):
            pins = self.t.read32(GPIOB + 0x10)
            for channel, pin in enumerate(PIN):
                actual = (pins >> pin) & 1
                if expected[channel]:
                    counts[channel][actual] += 1
                elif actual:
                    counts[channel][2] += 1
            time.sleep(random.uniform(0.0, 0.0015))
        for channel, pulse in enumerate(expected):
            low, high, unexpected = counts[channel]
            if pulse:
                assert high >= 1 and low >= 3, f'PB{PIN[channel]}: no pulse edges ({counts[channel]})'
            else:
                assert unexpected == 0, f'PB{PIN[channel]}: disabled output went high'
        return counts

    def observe(self, label, expected):
        applied = self.pulses()
        if applied != list(expected):
            time.sleep(0.05)  # One retry: a single SWD read can come back torn.
            applied = self.pulses()
        regs = self.registers()
        assert applied == list(expected), f'{label}: applied {applied} != {expected}'
        assert regs == list(expected), f'{label}: CCR {regs} != {expected}'
        counts = self.sample_pins(expected)
        self.rows.append({'label': label, 'expected_us': list(expected),
                          'applied_us': applied, 'ccr_us': regs,
                          'pin_high_low': counts, 'board_ms': self.u32('uwTick')})

    def record(self, name, **data):
        self.checks.append({'check': name, **data})

    def run(self, channels):
        counters = (TIM12 + 0x24, TIM2 + 0x24)
        before = [self.t.read32(c) & 0xFFFF for c in counters]
        time.sleep(0.02)
        after = [self.t.read32(c) & 0xFFFF for c in counters]
        assert before != after, 'Servo timers are not counting'
        self.record('timers_running', counter_before=before, counter_after=after)

        # Timers must run at 1us/tick (PSC=199, ARR=3002/19999) with active-high PWM.
        for timer, mask, ccmr, shifts in ((TIM12, 0x1, 0x18, (0,)),
                                          (TIM2, 0x1100, 0x1c, (0, 8))):
            regs = {name: self.t.read32(timer + offset) for name, offset in
                    (('cr1', 0), ('ccmr', ccmr), ('ccer', 0x20), ('psc', 0x28), ('arr', 0x2c))}
            assert regs['psc'] == 199 and regs['arr'] == (3003 if timer == TIM12 else FRAME_US) - 1, f'{timer:#x} timebase'
            assert regs['cr1'] & 1 and regs['ccer'] & mask == mask and not regs['ccer'] & (mask << 1)
            for shift in shifts:
                assert (regs['ccmr'] >> shift) & 0x10073 == 0x60
            if timer == TIM12:
                assert regs['ccer'] & 0x10 == 0, 'PB15 must stay disabled'
            self.record(f'timebase_{timer:#x}', **{k: v for k, v in regs.items()})
        moderator = self.t.read32(GPIOB)
        afrh = self.t.read32(GPIOB + 0x24)
        for pin, af in zip(PIN, (2, 1, 1)):
            assert (moderator >> (2 * pin)) & 3 == 2, f'PB{pin} not in AF mode'
            assert (afrh >> (4 * (pin - 8))) & 15 == af, f'PB{pin} wrong AF'
        self.record('pin_configuration', moder=moderator, afrh=afrh)

        # Start from a parked state: an earlier debugger session may have left a
        # pulse behind after a crash.
        for channel in range(3):
            self.request(channel, 0)
        self.observe('startup_parked', [0, 0, 0])
        assert self.wheel_duty() == [0, 0, 0, 0], 'Wheels must stay idle'

        for channel in channels:
            for pulse in PULSES:
                self.request(channel, pulse)
                expected = [0, 0, 0]
                expected[channel] = pulse
                self.observe(f'channel{channel}_{pulse}us', expected)
            self.request(channel, 0)
            self.observe(f'channel{channel}_disabled', [0, 0, 0])

        # Three independent channels at different pulses, then one by one off.
        for channel, pulse in enumerate(PULSES):
            self.request(channel, pulse)
        self.observe('three_channels_independent', list(PULSES))
        for channel in channels:
            self.request(channel, 0)
            expected = list(PULSES)
            expected[channel] = 0
            self.observe(f'stop_channel{channel}_keeps_others', expected)
            self.request(channel, PULSES[channel])

        # Invalid pulses must never reach an output. A torn SWD write can land a
        # half word first, so only the invalid value itself is forbidden, and the
        # channel is restored afterwards.
        rejected_before = self.u32('g_servo_invalid_requests')
        cases = 0
        deltas = []
        for channel in channels:
            for value in INVALID:
                start = self.u32('g_servo_invalid_requests')
                self.put16('g_servo_request_us', value, channel, verify=False)
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    if (self.u32('g_servo_invalid_requests') - start) & 0xFFFFFFFF:
                        break
                    time.sleep(0.005)
                else:
                    raise AssertionError(
                        f'invalid {value}us on channel {channel} not rejected '
                        f'(count={self.u32("g_servo_invalid_requests")} '
                        f'applied={self.pulses()} request={self.pulses("g_servo_request_us")})')
                deltas.append((channel, value,
                               (self.u32('g_servo_invalid_requests') - start) & 0xFFFFFFFF))
                applied, ccr = self.pulses(), self.registers()
                assert applied[channel] != value and ccr[channel] != value, (
                    f'invalid {value}us on channel {channel} reached the output '
                    f'(applied={applied} ccr={ccr})')
                self.request(channel, PULSES[channel])
                cases += 1
        rejected = (self.u32('g_servo_invalid_requests') - rejected_before) & 0xFFFFFFFF
        assert rejected == cases, f'{rejected} rejections for {cases} invalid requests: {deltas}'
        assert self.pulses() == list(PULSES), 'Outputs not restored after invalid cases'
        self.record('invalid_requests_rejected', cases=cases, rejections=rejected,
                    invalid_requests=self.u32('g_servo_invalid_requests'))

        for channel in range(3):
            self.request(channel, 0)
        self.observe('parked', [0, 0, 0])
        assert self.wheel_duty() == [0, 0, 0, 0], 'Wheel output changed during servo test'
        self.record('parked_clean', applied_us=self.pulses(), ccr_us=self.registers())
        self.record('swd_writes', torn_retries=self.torn)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='tests/servo_swd_20261030/summary.json')
    parser.add_argument('--servo', choices=('all', 'analog', 'digital', 'third'), default='all')
    args = parser.parse_args()
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json':
        parser.error('Output must be project-local JSON')
    if output.exists():
        parser.error('Do not overwrite existing evidence')
    channels = {'all': (0, 1, 2), 'analog': (0,), 'digital': (1,), 'third': (2,)}[args.servo]
    output.parent.mkdir(parents=True, exist_ok=True)

    session = ConnectHelper.session_with_chosen_probe(
        unique_id='005300515000000556305941', target_override='stm32h743xx',
        options={'connect_mode': 'attach', 'frequency': 200000,
                 'resume_on_disconnect': False, 'cache.enable_memory': False})
    if session is None:
        raise SystemExit('No probe')
    with session:
        target = session.target
        bench = Bench(target, symbols())
        target.write_memory_block8(bench.sym['g_motor_clear_request'], struct.pack('<I', 1))
        target.flush()
        target.resume()
        time.sleep(0.3)
        passed, error = False, None
        try:
            bench.run(channels)
            passed = True
        except BaseException as exc:
            error = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            try:
                for channel in range(3):
                    bench.put16('g_servo_request_us', 0, channel)
                time.sleep(0.25)
                final = {'applied_us': bench.pulses(), 'ccr_us': bench.registers(),
                         'wheel_duty': bench.wheel_duty(), 'cpu_halted': target.is_halted(),
                         'overruns': target.read32(bench.sym['g_rtos_stats'] + 8)}
            except BaseException as exc:
                final = {'error': str(exc)}
            output.write_text(json.dumps({
                'passed': passed, 'error': error,
                'execution': 'pyocd attach, clear debugger timing latch, SWD mailbox drive',
                'transport': 'SWD only; no UART and no flash in this run',
                'pulse_bounds_us': [[500, 2500], [500, 2500], [500, 2500]], 'validated_pulses_us': list(PULSES),
                'channels': list(channels), 'checks': bench.checks, 'samples': bench.rows,
                'final_state': final,
                'firmware': {
                    'hex_sha256': hashlib.sha256(
                        (ROOT / 'MDK-ARM/TB6612/TB6612.hex').read_bytes()).hexdigest(),
                    'elf_sha256': hashlib.sha256(
                        (ROOT / 'MDK-ARM/TB6612/TB6612.axf').read_bytes()).hexdigest()},
                'limitations': ['No external waveform or shaft-position measurement',
                                'Servo power and load are not switched or sensed by firmware']},
                indent=2, ensure_ascii=False), encoding='utf-8')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
