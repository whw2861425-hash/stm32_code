"""Center PB14/PB10, optionally test direct angle steps, then hold center.

Uses the existing SWD mailbox helper. Does not flash, reset, clear motor
faults, or command the wheels. Verifies the flash image before any write.
"""
import argparse
import hashlib
import json
import sys
import time
from datetime import datetime

from servo_swd_test import Bench, ROOT, TIM12, TIM2, symbols
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='tests/servo_center_20261030/center90.json')
    parser.add_argument('--direct-test', action='store_true',
                        help='Center both, PB10 to 150, PB14 to 87, then center both; no ramp')
    args = parser.parse_args()
    stamp = datetime.now().astimezone().isoformat()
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
    result = {'started_at': stamp, 'passed': False, 'channels': [0, 1],
              'pins': ['PB14', 'PB10'], 'logical_angle_degrees': 90,
              'requested_us': [1500, 1500], 'hold_after_disconnect': True,
              'direct_test': args.direct_test, 'software_ramp_s': 0,
              'elf_sha256': hashlib.sha256(elf_path.read_bytes()).hexdigest(),
              'execution': 'SWD mailbox only; no flash, reset, UART, or motor writes',
              'samples': [], 'stages': [],
              'limitations': ['Logical angles; no measured shaft position or speed',
                              'Direct setpoints remove software ramping; actual speed is not measured']}
    try:
        session = ConnectHelper.session_with_chosen_probe(
            unique_id='005300515000000556305941',
            target_override='stm32h743xx',
            options={'connect_mode': 'attach', 'frequency': 200000,
                     'resume_on_disconnect': False,
                     'cache.enable_memory': False})
        assert session is not None, 'ST-Link unavailable'
        with session:
            target = session.target
            bench = Bench(target, symbols())
            assert not target.is_halted(), 'Target must already be running'
            verified_bytes = 0
            for address, expected in segments:
                actual = bytes(target.read_memory_block8(address, len(expected)))
                assert actual == expected, 'Board flash differs from local ELF; no writes made'
                verified_bytes += len(expected)
            result['flash_verified_bytes'] = verified_bytes

            def capture():
                return {'applied_us': bench.pulses(),
                        'request_us': bench.pulses('g_servo_request_us'),
                        'ccr_us': bench.registers(),
                        'wheel_duty': bench.wheel_duty(),
                        'cpu_halted': target.is_halted(),
                        'board_ms': bench.u32('uwTick')}

            result['before'] = capture()
            assert result['before']['wheel_duty'] == [0] * 4, 'Wheels must be idle'
            assert result['before']['request_us'] == result['before']['applied_us'] == result['before']['ccr_us']
            assert list(target.read_memory_block8(bench.sym['g_servo_moving'], 3)) == [0] * 3
            timer = {name: target.read32(TIM12 + offset) for name, offset in
                     [('cr1', 0), ('ccer', 0x20), ('psc', 0x28), ('arr', 0x2c)]}
            result['timer'] = timer
            assert timer['psc'] == 199 and timer['arr'] == 3002
            assert timer['cr1'] & 1 and timer['ccer'] & 0x33 == 1
            assert target.read32(TIM2 + 0x28) == 199 and target.read32(TIM2 + 0x2c) == 19999
            assert target.read32(TIM2 + 0x20) & 0x3300 == 0x1100
            plan = [('both_center_90', [(0, 1500), (1, 1500)], [90, 90])]
            if args.direct_test:
                plan += [('pb10_direct_150', [(1, 2167)], [90, 150]),
                         ('pb14_direct_87', [(0, 1467)], [87, 150]),
                         ('both_return_90', [(0, 1500), (1, 1500)], [90, 90])]
            expected = result['before']['applied_us'].copy()
            attempted_write = False
            try:
                for label, writes, angles in plan:
                    stage = {'label': label, 'angles_pb14_pb10': angles,
                             'writes': [], 'samples': []}
                    result['stages'].append(stage)
                    print(f'{label}: PB14={angles[0]} deg, PB10={angles[1]} deg; direct step', flush=True)
                    for channel, pulse in writes:
                        attempted_write = True
                        bench.request(channel, pulse)
                        expected[channel] = pulse
                        stage['writes'].append({'channel': channel, 'pulse_us': pulse})
                    deadline = time.monotonic() + (3.0 if args.direct_test else 2.0)
                    while time.monotonic() < deadline:
                        time.sleep(0.2)
                        sample = capture()
                        result['samples'].append(sample)
                        stage['samples'].append(sample)
                        assert sample['request_us'] == sample['applied_us'] == sample['ccr_us'] == expected
                        assert sample['wheel_duty'] == [0] * 4
                        assert not sample['cpu_halted']
                    print(f'{label}: board readback verified', flush=True)
            except BaseException:
                if attempted_write:
                    try:
                        for channel in (0, 1):
                            bench.request(channel, 0)
                        result['failure_cleanup'] = capture()
                    except Exception as exc:
                        result['failure_cleanup_error'] = str(exc)
                raise
            result['final_state'] = result['samples'][-1]
            assert result['final_state']['board_ms'] != result['before']['board_ms']
            result['swd_write_retries'] = bench.torn
            result['passed'] = True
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
