"""Exercise the Raspberry Pi link from the PC side.

Sends STOP frames, then an optional short NAV pulse, and decodes the state
frames the board transmits back. This is the shortest end-to-end check of the
USART1 RX path after the ORE deadlock fix: bytes in, parser, motion gate, and
state frames out on the same wire.

The NAV pulse is deliberately tiny (default 20 mm/s for 0.3 s) so the check can
run with the chassis in place; pass --v-y 0 to make it STOP-only.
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

from rpi_link_drive import (StateParser, clear_timing_fault, motion_frame,  # noqa: E402
                            stop_frame, PROTO_NAV, PROTO_SPEED_LIMIT, PERIOD_S)


def pick_port(requested):
    if requested:
        return requested
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if len(ports) != 1:
        raise SystemExit(f'need --port, saw {ports}')
    return ports[0]


def send(ser, parser, frame, states):
    ser.write(frame)
    states.extend(parser.feed(ser.read(4096), time.time()))


def phase(ser, parser, name, seconds, builder, states, period=PERIOD_S):
    start = len(states)
    end = time.time() + seconds
    seq = 0
    while time.time() < end:
        send(ser, parser, builder(seq), states)
        seq += 1
        time.sleep(period)
    return states[start:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--park', type=float, default=1.0)
    ap.add_argument('--v-y', type=int, default=20, help='NAV speed, mm/s; 0 = STOP only')
    ap.add_argument('--drive', type=float, default=0.3, help='NAV pulse length, s')
    ap.add_argument('--output', required=True)
    ap.add_argument('--clear-faults', action='store_true',
                    help='clear a fault latched by an earlier debugger attach, over SWD, '
                         'before sending; the SWD session is held open for the whole run')
    ap.add_argument('--probe', default='005300515000000556305941')
    args = ap.parse_args()
    if abs(args.v_y) > PROTO_SPEED_LIMIT:
        ap.error('v3 speed must be within [-30000, 30000] mm/s')

    port = pick_port(args.port)
    parser = StateParser()
    states = []
    nav_states = []
    swd = None
    cleared = None
    if args.clear_faults:
        cleared, swd = clear_timing_fault(args.probe, ROOT / 'MDK-ARM/TB6612/TB6612.axf')
    try:
        with serial.Serial(port, args.baud, timeout=0) as ser:
            # An ST-Link VCP exposes DTR/RTS on its header, and on this bench they
            # are wired to NRST: leaving them asserted holds the MCU in reset, so
            # the board looks dead on both directions of the UART.
            ser.dtr = False
            ser.rts = False
            time.sleep(0.2)
            phase(ser, parser, 'park', args.park, stop_frame, states)
            if args.v_y:
                nav_states = phase(ser, parser, 'nav', args.drive,
                                   lambda seq: motion_frame(seq, PROTO_NAV, args.v_y, 0, 0), states)
            phase(ser, parser, 'stop', 0.6, stop_frame, states)
    finally:
        if swd is not None:
            try:
                swd.close()
            except Exception:
                pass

    direction = -1 if args.v_y < 0 else 1
    observed = max((s.v_y_mm_s for s in nav_states), key=lambda speed: direction * speed, default=0)
    report = {
        'port': port,
        'baud': args.baud,
        'fault_clear': cleared,
        'state_frames': len(states),
        'crc_errors': parser.crc_errors,
        'length_errors': parser.length_errors,
        'state_frames_during_nav': len(nav_states),
        'v_y_observed': observed,
        'seq_first': states[0].seq if states else None,
        'seq_last': states[-1].seq if states else None,
        'x_mm': states[-1].x_mm if states else None,
        'y_mm': states[-1].y_mm if states else None,
        'voltage_mv': states[-1].voltage_mv if states else None,
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))
    if not states:
        print('VERDICT: no v3 state frame received')
    elif parser.crc_errors:
        print('VERDICT: state frames with CRC errors - baud/level problem')
    elif args.v_y and direction * observed <= 0:
        print('VERDICT: state frames received, no wheel speed observed in the commanded direction')
    else:
        print('VERDICT: v3 state frames received' + (' and wheel speed observed' if args.v_y else ''))
    return 0


if __name__ == '__main__':
    sys.exit(main())
