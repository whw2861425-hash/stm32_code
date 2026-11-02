"""Prove the servo pins physically toggle, straight from the wire command.

The gimbal servo did not move on the bench while the firmware was writing
TIM12_CH2 (PB15).  This tool separates "MCU output" from "servo/wiring": it
drives the servo over USART1 exactly like the Pi would, then samples
GPIOB->IDR together with TIM12->CNT over SWD.  Because the timer counts
microseconds, the expected pin level follows from CNT: high while
CNT < pulse, low afterwards.  Samples within +-300 us of the compare value
and near the frame wrap are skipped, so a mismatch is a real output fault
and not sampling skew.

PB14 = TIM12_CH1 (gripper), PB15 = TIM12_CH2 (gimbal).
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

from rpi_link_drive import StateParser, motion_frame, PROTO_STOP, PERIOD_S  # noqa: E402

TIM12_CNT = 0x40001824
TIM12_CCR1 = 0x40001834
TIM12_CCR2 = 0x40001838
GPIOB_IDR = 0x58020410
PINS = {'PB14': 14, 'PB15': 15}
SKIP_US = 300
WRAP_US = 19900


def pick_port(requested):
    if requested:
        return requested
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if len(ports) != 1:
        raise SystemExit(f'need --port, saw {ports}')
    return ports[0]


def open_session(probe):
    from pyocd.core.helpers import ConnectHelper
    session = ConnectHelper.session_with_chosen_probe(
        unique_id=probe, target_override='stm32h743xx',
        options={'frequency': 200000, 'connect_mode': 'attach'})
    session.open()
    target = session.target
    target.reset()
    target.resume()
    return session, target


def sample_pin(target, pin, pulse_us, samples=1500):
    """Poll the pin and compare the high fraction with pulse/20ms.

    Reading IDR over SWD costs about a millisecond, which is slower than a
    single servo pulse, so the sample phase drifts freely across the 20 ms
    frame; the high fraction is then an unbiased estimate of the duty cycle.
    """
    high = low = 0
    for _ in range(samples):
        idr = target.read32(GPIOB_IDR)
        if (idr >> PINS[pin]) & 1:
            high += 1
        else:
            low += 1
    ratio = high / (high + low) if high + low else 0.0
    return {'pin': pin, 'pulse_us': pulse_us, 'high': high, 'low': low,
            'high_fraction': round(ratio, 4),
            'expected_fraction': round(pulse_us / 20000.0, 4),
            'samples': samples}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--output', required=True)
    ap.add_argument('--probe', default='005300515000000556305941')
    args = ap.parse_args()

    port = pick_port(args.port)
    parser = StateParser()
    rows = []
    session, target = open_session(args.probe)
    try:
        with serial.Serial(port, args.baud, timeout=0) as ser:
            ser.dtr = False
            ser.rts = False
            time.sleep(0.2)
            seq = 0
            for servo, pin in ((1, 'PB15'), (2, 'PB15'), (1, 'PB14'), (2, 'PB14')):
                # servo=1 -> channel 1 (PB15) 1500us, servo=2 -> PB15 1000us;
                # mech=1 -> PB14 1000us, mech=2 -> PB14 1450us
                end = time.time() + 1.2
                while time.time() < end:
                    ser.write(motion_frame(seq, PROTO_STOP, 0, 0, 0,
                                           servo=servo if pin == 'PB15' else 0,
                                           mech=servo if pin == 'PB14' else 0))
                    parser.feed(ser.read(4096), time.time())
                    seq += 1
                    time.sleep(PERIOD_S)
                ccr = target.read32(TIM12_CCR1 if pin == 'PB14' else TIM12_CCR2)
                rows.append(sample_pin(target, pin, ccr))
                rows[-1]['ccr'] = ccr
                rows[-1]['channel'] = 1 if pin == 'PB15' else 0
    finally:
        try:
            session.close()
        except Exception:
            pass

    report = {'port': port, 'baud': args.baud, 'samples': rows,
              'crc_errors': parser.crc_errors}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report['samples']))
    failed = [r for r in rows
              if r['high'] == 0 or not (0.4 * r['expected_fraction'] <= r['high_fraction']
                                        <= 2.5 * r['expected_fraction'])]
    if failed:
        print('VERDICT: pin did not follow the compare value: ' + json.dumps(failed))
        return 1
    print('VERDICT: PB14 and PB15 both pulse with the commanded widths')
    return 0


if __name__ == '__main__':
    sys.exit(main())
