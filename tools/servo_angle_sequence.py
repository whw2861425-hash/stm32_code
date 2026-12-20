"""Run bounded logical-angle steps on one servo and hold the final angle.

Only the selected servo mailbox is written. The other servos and wheels are
monitored. A command/feedback failure disables the selected servo's pulses.
"""
import argparse
from datetime import datetime
import hashlib
import json
import math
import sys
import time

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from servo_swd_test import Bench, ROOT, TIM12, TIM2, symbols


def angle_pulse(angle):
    # Matches the firmware's 500/1500/2500 us, 0/90/180 degree profile.
    return 500 + (angle * 1000 + 45) // 90


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', type=int, choices=(0, 1), required=True)
    parser.add_argument('--angles', type=int, nargs='+', required=True)
    parser.add_argument('--hold', type=float, default=4.0)
    parser.add_argument('--ramp', type=float, default=2.0)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if any(not 30 <= angle <= 150 for angle in args.angles):
        parser.error('This bench tool limits logical angles to 30..150 degrees')
    if not math.isfinite(args.hold) or not 1 <= args.hold <= 15:
        parser.error('Hold must be 1..15 seconds')
    if not math.isfinite(args.ramp) or not 1 <= args.ramp <= 10:
        parser.error('Ramp must be 1..10 seconds')
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix != '.json' or output.exists():
        parser.error('Output must be a new project-local JSON file')
    output.parent.mkdir(parents=True, exist_ok=True)
    elf_path = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
    with elf_path.open('rb') as handle:
        elf = ELFFile(handle)
        segments = [(s['p_paddr'], s.data()) for s in elf.iter_segments()
                    if s['p_type'] == 'PT_LOAD' and s['p_filesz']
                    and 0x08000000 <= s['p_paddr'] < 0x08200000]
    assert segments, 'No flash image available for identity check'
    result = {'started_at': datetime.now().astimezone().isoformat(),
              'passed': False, 'channel': args.channel,
              'pin': ('PB14', 'PB10')[args.channel],
              'logical_angles': args.angles, 'hold_s': args.hold,
              'ramp_s': args.ramp, 'hold_after_disconnect': True,
              'elf_sha256': hashlib.sha256(elf_path.read_bytes()).hexdigest(),
              'execution': 'SWD only; no flash, reset, UART, or motor writes',
              'steps': [], 'limitations': ['No measured shaft angle or direction']}
    try:
        session = ConnectHelper.session_with_chosen_probe(
            unique_id='005300515000000556305941',
            target_override='stm32h743xx',
            options={'connect_mode': 'attach', 'frequency': 200000,
                     'resume_on_disconnect': False, 'cache.enable_memory': False})
        assert session is not None, 'ST-Link unavailable'
        with session:
            target = session.target
            bench = Bench(target, symbols())
            assert not target.is_halted(), 'Target must already be running'
            for address, expected in segments:
                assert bytes(target.read_memory_block8(address, len(expected))) == expected, (
                    'Board flash differs from local ELF; no writes made')
            result['flash_verified_bytes'] = sum(len(data) for _, data in segments)

            def capture():
                return {'applied_us': bench.pulses(),
                        'request_us': bench.pulses('g_servo_request_us'),
                        'ccr_us': bench.registers(),
                        'wheel_duty': bench.wheel_duty(),
                        'cpu_halted': target.is_halted(),
                        'board_ms': bench.u32('uwTick')}

            before = result['before'] = capture()
            assert before['wheel_duty'] == [0] * 4, 'Wheels must be idle'
            assert before['request_us'] == before['applied_us'] == before['ccr_us']
            start = before['applied_us'][args.channel]
            assert 500 <= start <= 2500, 'Selected servo must already have an active position'
            assert list(target.read_memory_block8(bench.sym['g_servo_moving'], 3)) == [0] * 3
            timer = {name: target.read32(TIM12 + offset) for name, offset in
                     [('cr1', 0), ('ccer', 0x20), ('psc', 0x28), ('arr', 0x2c)]}
            assert timer['psc'] == 199 and timer['arr'] == 3002
            assert timer['cr1'] & 1 and timer['ccer'] & 0x33 == 1
            assert target.read32(TIM2 + 0x28) == 199 and target.read32(TIM2 + 0x2c) == 19999
            assert target.read32(TIM2 + 0x20) & 0x3300 == 0x1100
            result['timer'] = timer

            def check(pulse):
                expected = before['applied_us'].copy()
                expected[args.channel] = pulse
                sample = capture()
                assert sample['request_us'] == sample['applied_us'] == sample['ccr_us'] == expected
                assert sample['wheel_duty'] == [0] * 4
                assert not sample['cpu_halted']
                return sample

            attempted_write = False
            try:
                for angle in args.angles:
                    pulse = angle_pulse(angle)
                    print(f'{result["pin"]}: moving to logical {angle} deg ({pulse} us)', flush=True)
                    begin = time.monotonic()
                    ramp_samples = []
                    while True:
                        fraction = min(1.0, (time.monotonic() - begin) / args.ramp)
                        current = round(start + (pulse - start) * fraction)
                        attempted_write = True
                        bench.request(args.channel, current)
                        ramp_samples.append(check(current))
                        if fraction == 1.0:
                            break
                        time.sleep(0.04)
                    hold_samples = []
                    deadline = time.monotonic() + args.hold
                    while time.monotonic() < deadline:
                        hold_samples.append(check(pulse))
                        time.sleep(0.2)
                    result['steps'].append({'angle': angle, 'pulse_us': pulse,
                                            'ramp_samples': ramp_samples,
                                            'hold_samples': hold_samples})
                    start = pulse
                    print(f'{result["pin"]}: verified {angle} deg command', flush=True)
                result['final_state'] = check(start)
                result['swd_write_retries'] = bench.torn
                result['passed'] = True
            except BaseException:
                if attempted_write:
                    try:
                        bench.request(args.channel, 0)
                        result['failure_cleanup'] = capture()
                    except Exception as exc:
                        result['failure_cleanup_error'] = str(exc)
                raise
    except BaseException as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        result['ended_at'] = datetime.now().astimezone().isoformat()
        with output.open('x', encoding='utf-8') as handle:
            json.dump(result, handle, ensure_ascii=False, indent=2)
    print(json.dumps({'passed': result['passed'], 'error': result.get('error'),
                      'final_state': result.get('final_state'),
                      'evidence': str(output)}, ensure_ascii=False, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
