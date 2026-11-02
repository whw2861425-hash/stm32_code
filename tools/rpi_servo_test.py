"""Drive the gimbal servo the way the Raspberry Pi would, and verify the output.

The wire protocol has no separate servo frame: the motion frame (0x10) carries a
`servo` byte (0 hold, 1 up, 2 down) and a `mech` byte (0 hold, 1 open, 2 close).
This tool sends those frames over the real USART1 link - on this bench the
ST-Link VCP is wired to PA9/PA10 - and keeps an SWD session open to sample what
the firmware actually applied.

Mapping under test:
  Core/Src/rpi_link.c:19-20  servo -> channel 1 (gimbal), mech -> channel 0 (gripper)
  servo_config.h             gimbal up 1500 us / down 1000 us,
                             gripper open 1000 us / close 1450 us
  servo.h:43-44              PB15 / TIM12_CH2 (gimbal), PB14 / TIM12_CH1 (gripper)

Every frame is mode STOP, so the four wheels must stay at zero duty for the whole
run; a motion mode would need a fault-free board and a clear floor.
"""
from pathlib import Path
import argparse
import json
import sys
import time

import serial
import serial.tools.list_ports

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

from rpi_link_drive import (StateParser, motion_frame, PROTO_STOP, PERIOD_S,  # noqa: E402
                            PROTO_HOLD)

ELF = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
TIM12_CCR1 = 0x40001834
TIM12_CCR2 = 0x40001838
TIM5_CCR = [0x40000C34, 0x40000C38, 0x40000C3C, 0x40000C40]
# gimbal (servo byte -> channel 1): up 1500 us, down 1000 us
# gripper (mech byte -> channel 0): open 1000 us, close 1450 us
EXPECTED_SERVO = {1: (1500, 1), 2: (1000, 2)}
EXPECTED_MECH = {1: (1000, 1), 2: (1450, 2)}

# servo byte, mech byte, seconds; both boot states are already applied
DEFAULT_STEPS = ('0:0:1.0,1:0:1.2,0:0:0.6,2:0:1.2,0:0:0.6,1:0:1.0,0:0:0.4,'
                 '0:1:1.2,0:0:0.6,0:2:1.2,0:0:0.4,0:1:1.0,0:0:0.4')
SAMPLE_S = 0.15


def pick_port(requested):
    if requested:
        return requested
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if len(ports) != 1:
        raise SystemExit(f'need --port, saw {ports}')
    return ports[0]


def parse_steps(text):
    steps = []
    for item in text.split(','):
        servo, mech, seconds = item.split(':')
        servo, mech, seconds = int(servo), int(mech), float(seconds)
        if servo not in (0, 1, 2) or mech not in (0, 1, 2) or seconds <= 0:
            raise SystemExit(f'bad step {item!r}')
        if servo and mech:
            raise SystemExit(f'step {item!r} drives both actuators at once')
        steps.append((servo, mech, seconds))
    return steps


def load_symbols():
    from elftools.elf.elffile import ELFFile
    symbols = {}
    with ELF.open('rb') as handle:
        table = ELFFile(handle).get_section_by_name('.symtab')
        for entry in table.iter_symbols():
            if entry.name and entry['st_info']['type'] == 'STT_OBJECT':
                symbols[entry.name] = entry['st_value']
    return symbols


def open_session(probe):
    from pyocd.core.helpers import ConnectHelper
    session = ConnectHelper.session_with_chosen_probe(
        unique_id=probe, target_override='stm32h743xx',
        options={'frequency': 200000, 'connect_mode': 'attach'})
    session.open()
    target = session.target
    # Attaching halts the core and the motion gate would latch a timing fault on
    # resume; a fresh reset starts the servo boot sequence from a fault-free
    # state and keeps the link usable for later motion tests.
    target.reset()
    target.resume()
    return session, target


def sample(target, symbols):
    raw = bytes(target.read_memory_block8(symbols['g_servo_applied_us'], 6))
    applied = [raw[0] | raw[1] << 8, raw[2] | raw[3] << 8, raw[4] | raw[5] << 8]
    state = bytes(target.read_memory_block8(symbols['g_gimbal_state'], 1))[0]
    gripper = bytes(target.read_memory_block8(symbols['g_gripper_state'], 1))[0]
    invalid = int.from_bytes(bytes(target.read_memory_block8(
        symbols['g_servo_invalid_requests'], 4)), 'little')
    ccr1 = target.read32(TIM12_CCR1)
    ccr2 = target.read32(TIM12_CCR2)
    wheels = [target.read32(addr) >> 16 for addr in TIM5_CCR]
    return {'applied': applied, 'gimbal_state': state, 'gripper_state': gripper,
            'invalid': invalid, 'ccr1': ccr1, 'ccr2': ccr2, 'wheels': wheels}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--steps', default=DEFAULT_STEPS)
    ap.add_argument('--output', required=True)
    ap.add_argument('--probe', default='005300515000000556305941')
    args = ap.parse_args()

    port = pick_port(args.port)
    steps = parse_steps(args.steps)
    symbols = load_symbols()
    parser = StateParser()
    states, samples, failures = [], [], []
    session, target = open_session(args.probe)
    try:
        base = sample(target, symbols)
        with serial.Serial(port, args.baud, timeout=0) as ser:
            ser.dtr = False   # the VCP header wires these to NRST on this bench
            ser.rts = False
            time.sleep(0.2)
            seq = 0
            for index, (servo, mech, seconds) in enumerate(steps):
                end = time.time() + seconds
                next_sample = 0.0
                while time.time() < end:
                    ser.write(motion_frame(seq, PROTO_STOP, 0, 0, 0,
                                           servo=servo, mech=mech))
                    states.extend(parser.feed(ser.read(4096), time.time()))
                    seq += 1
                    if time.time() >= next_sample:
                        row = sample(target, symbols)
                        row.update({'step': index, 'servo': servo, 'mech': mech,
                                    't': round(time.time() - end + seconds, 3)})
                        samples.append(row)
                        next_sample = time.time() + SAMPLE_S
                    time.sleep(PERIOD_S)
    finally:
        try:
            session.close()
        except Exception:
            pass

    for index, (servo, mech, seconds) in enumerate(steps):
        if servo:
            expected, want_state = EXPECTED_SERVO[servo]
            settled = [s for s in samples if s['step'] == index and s['t'] >= 0.3]
            if not settled:
                failures.append(f'step {index}: no settled sample')
                continue
            bad = [s for s in settled if s['applied'][1] != expected
                   or s['gimbal_state'] != want_state or s['ccr2'] != expected]
            if bad:
                failures.append(f'step {index} servo={servo}: applied={bad[0]["applied"][1]} '
                                f'state={bad[0]["gimbal_state"]} ccr2={bad[0]["ccr2"]} '
                                f'want {expected}/{want_state}')
        if mech:
            expected, want_state = EXPECTED_MECH[mech]
            settled = [s for s in samples if s['step'] == index and s['t'] >= 0.3]
            if not settled:
                failures.append(f'step {index}: no settled sample')
                continue
            bad = [s for s in settled if s['applied'][0] != expected
                   or s['gripper_state'] != want_state or s['ccr1'] != expected]
            if bad:
                failures.append(f'step {index} mech={mech}: applied={bad[0]["applied"][0]} '
                                f'state={bad[0]["gripper_state"]} ccr1={bad[0]["ccr1"]} '
                                f'want {expected}/{want_state}')
    wheels_on = [s for s in samples if any(s['wheels'])]
    if wheels_on:
        failures.append(f'wheels moved: {wheels_on[0]["wheels"]}')

    last = samples[-1] if samples else {}
    report = {
        'port': port,
        'baud': args.baud,
        'steps': steps,
        'base_sample': base,
        'final_sample': last,
        'samples': samples,
        'state_frames': len(states),
        'crc_errors': parser.crc_errors,
        'length_errors': parser.length_errors,
        'modes': sorted({s.mode for s in states}),
        'voltage_mv': states[-1].voltage_mv if states else None,
        'invalid_requests_delta': (last.get('invalid', 0) - base['invalid']),
        'passed': not failures,
        'failures': failures,
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: report[k] for k in
                      ('port', 'state_frames', 'crc_errors', 'modes', 'voltage_mv',
                       'invalid_requests_delta', 'passed', 'failures')}))
    if failures:
        print('VERDICT: servo did not follow the wire command: ' + '; '.join(failures))
        return 1
    print('VERDICT: gimbal and gripper followed the wire command, wheels stayed at zero')
    return 0


if __name__ == '__main__':
    sys.exit(main())
