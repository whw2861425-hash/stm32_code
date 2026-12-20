"""Hold a servo channel at a sequence of pulses for a physical bench test.

The firmware applies ``g_servo_request_us`` within 10 ms and keeps the PWM
running, so the shaft stays where the last step left it. Each step is held for
a few seconds while an operator watches the horn, and the tool records the
applied pulse and the timer compare value for every step. This tool does not
touch the wheels, the UART link or the flash; it only needs SWD.
"""
from pathlib import Path
import argparse
import hashlib
import json
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

from servo_swd_test import CCR, TIM5

PIN_NAMES = ('PB14 (TIM12_CH1)', 'PB10 (TIM2_CH3)', 'PB11 (TIM2_CH4)')
CENTER_US = 1500
DEFAULT_STEPS = ((1500, 3.0), (1200, 3.0), (1500, 2.0), (1800, 3.0), (0, 2.0))


def symbols():
    with (ROOT / 'MDK-ARM/TB6612/TB6612.axf').open('rb') as handle:
        elf = ELFFile(handle)
        section = elf.get_section_by_name('.symtab')
        if section is None:
            raise SystemExit('ELF has no symbol table')
        return {item.name: item['st_value'] for item in section.iter_symbols()
                if item['st_info']['type'] == 'STT_OBJECT'}


class Hold:
    def __init__(self, target, sym, channel):
        self.t, self.sym, self.channel = target, sym, channel
        self.steps = []

    def u16(self, name, index=0):
        return struct.unpack('<H', bytes(self.t.read_memory_block8(
            self.sym[name] + 2 * index, 2)))[0]

    def ccr(self):
        return self.t.read32(CCR[self.channel])

    def wheel_duty(self):
        return [self.t.read32(TIM5 + 0x34 + 4 * i) for i in range(4)]

    def set_pulse(self, pulse):
        # One 16-bit transfer: no read-modify-write that could clobber the
        # neighbouring channel while the firmware reads the array.
        self.t.write_memory(self.sym['g_servo_request_us'] + 2 * self.channel,
                            pulse & 0xFFFF, transfer_size=16)
        self.t.flush()
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if self.u16('g_servo_applied_us', self.channel) == pulse:
                return
            time.sleep(0.005)
        raise AssertionError(
            f'channel {self.channel}: pulse {pulse}us never applied '
            f'(applied={self.u16("g_servo_applied_us", self.channel)}, '
            f'request={self.u16("g_servo_request_us", self.channel)})')

    def run(self, steps):
        print(f'channel {self.channel} = {PIN_NAMES[self.channel]}; '
              f'wheels duty={self.wheel_duty()} (must stay 0)')
        for pulse, hold in steps:
            self.set_pulse(pulse)
            applied, ccr = self.u16('g_servo_applied_us', self.channel), self.ccr()
            if ccr != pulse:
                raise AssertionError(f'CCR {ccr} != requested {pulse}')
            print(f'  pulse {pulse:4d}us  applied {applied:4d}us  CCR {ccr:4d}  '
                  f'hold {hold:.1f}s  -> watch the horn now', flush=True)
            time.sleep(hold)
            self.steps.append({'pulse_us': pulse, 'hold_s': hold,
                               'applied_us': applied, 'ccr': ccr})


def parse_steps(text):
    steps = []
    for item in text.split(','):
        pulse, _, hold = item.partition(':')
        pulse, hold = int(pulse), float(hold or 2.0)
        if pulse and not 500 <= pulse <= 2500:
            raise SystemExit(f'pulse {pulse} outside 500..2500us')
        steps.append((pulse, hold))
    return steps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', type=int, choices=(0, 1, 2), required=True)
    parser.add_argument('--steps', default=None,
                        help='comma list pulse[:hold_s], default is a +-50us gripper or +-300us other sweep')
    parser.add_argument('--output', default='tests/servo_hold_20261030/summary.json')
    args = parser.parse_args()
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json':
        parser.error('Output must be project-local JSON')
    if output.exists():
        parser.error('Do not overwrite existing evidence')
    defaults = ((1500, 3), (1450, 3), (1500, 2), (1550, 3), (0, 2)) if args.channel == 0 else DEFAULT_STEPS
    steps = parse_steps(args.steps) if args.steps else defaults
    output.parent.mkdir(parents=True, exist_ok=True)

    session = ConnectHelper.session_with_chosen_probe(
        unique_id='005300515000000556305941', target_override='stm32h743xx',
        options={'connect_mode': 'attach', 'frequency': 200000,
                 'resume_on_disconnect': False, 'cache.enable_memory': False})
    if session is None:
        raise SystemExit('No probe')
    passed, error = False, None
    with session:
        target = session.target
        bench = Hold(target, symbols(), args.channel)
        target.write_memory_block8(bench.sym['g_motor_clear_request'],
                                   struct.pack('<I', 1))
        target.flush()
        target.resume()
        time.sleep(0.3)
        try:
            bench.run(steps)
            passed = True
        except BaseException as exc:
            error = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            try:
                bench.set_pulse(0)
                time.sleep(0.2)
                final = {'applied_us': bench.u16('g_servo_applied_us', args.channel),
                         'ccr_us': bench.ccr(), 'wheel_duty': bench.wheel_duty(),
                         'cpu_halted': target.is_halted()}
            except BaseException as exc:
                final = {'error': str(exc)}
            output.write_text(json.dumps({
                'passed': passed, 'error': error,
                'channel': args.channel, 'pin': PIN_NAMES[args.channel],
                'steps': bench.steps, 'final_state': final,
                'execution': 'pyocd attach, hold g_servo_request_us, SWD only',
                'firmware': {
                    'hex_sha256': hashlib.sha256(
                        (ROOT / 'MDK-ARM/TB6612/TB6612.hex').read_bytes()).hexdigest(),
                    'elf_sha256': hashlib.sha256(
                        (ROOT / 'MDK-ARM/TB6612/TB6612.axf').read_bytes()).hexdigest()},
                'limitations': ['Operator observes the horn; no encoder or '
                                'current feedback on the servo',
                                'Servo power and load are external to the firmware']},
                indent=2, ensure_ascii=False), encoding='utf-8')
    print(f'evidence: {output}')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
