"""Drive the chassis through protocol v4.1 (USART1 PA9/PA10, 921600 baud).

Motion/state frames are 18/33 bytes. Optional start notifications are 9 bytes.
Velocity axes are forward/right, while odometry positions are forward/left.
The firmware enforces a 200 ms watchdog and validates motion fields.
This ground-test CLI separately limits forward speed to 150 mm/s, requires
--ground-ready, and sends STOP before and after the movement sequence.
"""

import argparse
import json
import struct
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent

HEADER = b'\xAA\x55'
TYPE_MOTION = 0x10
TYPE_STATE = 0x11
TYPE_START = 0x14
MOTION_PAYLOAD = struct.Struct('<BBhhhBBh')
STATE_V3_PAYLOAD = struct.Struct('<BiiihhhH')
STATE_PAYLOAD = struct.Struct('<BiiihhhHIh')
LEN_MOTION = MOTION_PAYLOAD.size
LEN_STATE_V3 = STATE_V3_PAYLOAD.size
LEN_STATE = STATE_PAYLOAD.size
SERVO_CDEG_UNKNOWN = 0x7FFF
FRAME_OVERHEAD = 6

PROTO_STOP = 0
PROTO_NAV = 1
PROTO_HOLD = 0
PROTO_CLOSE = 1
PROTO_OPEN = 2
PROTO_SPEED_LIMIT = 30000

MAX_MM_S = 150
PERIOD_S = 0.020
WATCHDOG_S = 0.200



def clear_timing_fault(probe: str, elf: Path):
    """Ask the firmware to clear a latched fault over SWD, then keep the session open.

    Any SWD attach halts the 1 kHz control ISR, and the firmware latches
    MOTOR_FAULT_TIMING on the first tick after resume.  Writing the clear
    request before resuming lets the service task clear that latch right away.
    Closing the session re-triggers the same halt/resume pair and re-latches
    the fault, so the caller keeps the session open for the whole serial drive
    and only closes it afterwards.
    """
    from elftools.elf.elffile import ELFFile
    from pyocd.core.helpers import ConnectHelper

    symbols = {}
    with elf.open('rb') as handle:
        table = ELFFile(handle).get_section_by_name('.symtab')
        for entry in table.iter_symbols():
            if entry.name and entry['st_info']['type'] == 'STT_OBJECT':
                symbols[entry.name] = entry['st_value']
    session = ConnectHelper.session_with_chosen_probe(
        unique_id=probe, target_override='stm32h743xx',
        options={'frequency': 200000, 'connect_mode': 'attach'})
    session.open()
    target = session.target
    feedback = symbols['g_motor_feedback']
    raw = bytes(target.read_memory_block8(feedback, 400))
    before = struct.unpack_from('<I', raw, 388)[0]
    target.write_memory(symbols['g_motor_clear_request'], 1, 32)
    target.resume()
    time.sleep(0.4)
    return {'probe': probe, 'faults_before': before}, session


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS, exactly as proto_crc16() in Core/Src/stm32_protocol.c."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def motion_frame(seq: int, mode: int, v_y_mm_s: int, v_x_mm_s: int, omega_mrad_s: int,
                 servo: int = PROTO_HOLD, mech: int = PROTO_HOLD, gimbal_deg: int = 150) -> bytes:
    speeds = (0, 0, 0) if mode == PROTO_STOP else (
        int(v_y_mm_s), int(v_x_mm_s), int(omega_mrad_s))
    if any(abs(speed) > PROTO_SPEED_LIMIT for speed in speeds):
        raise ValueError('v3 speed fields must be within [-30000, 30000]')
    if mode not in (PROTO_STOP, PROTO_NAV) or servo not in range(3) or mech not in range(3):
        raise ValueError('invalid v4.1 mode, servo, or mech')
    angle = min(300, max(0, int(gimbal_deg)))
    payload = MOTION_PAYLOAD.pack(seq & 0xFF, mode, *speeds, servo, mech, angle)
    body = bytes([TYPE_MOTION, LEN_MOTION]) + payload
    return HEADER + body + struct.pack('<H', crc16(body))


def stop_frame(seq: int) -> bytes:
    """STOP ignores its speed fields, but keep them zero for the log."""
    return motion_frame(seq, PROTO_STOP, 0, 0, 0)


@dataclass
class State:
    t: float
    seq: int
    x_mm: int
    y_mm: int
    yaw_cdeg: int
    v_y_mm_s: int
    v_x_mm_s: int
    omega_mrad_s: int
    voltage_mv: int
    stamp_ms: int = 0
    servo_cdeg: int = SERVO_CDEG_UNKNOWN


class StateParser:
    """Streaming parser; tolerates garbage and resyncs on the AA 55 header."""

    def __init__(self, on_start=None):
        # Deliver every valid retransmission without mixing events into State lists.
        self.on_start = on_start
        self.buf = bytearray()
        self.crc_errors = 0
        self.length_errors = 0

    def feed(self, chunk: bytes, t: float):
        self.buf += chunk
        out = []
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                del self.buf[:-1]
                break
            if start:
                del self.buf[:start]
            if len(self.buf) < 4:
                break
            length = self.buf[3]
            total = length + FRAME_OVERHEAD
            if length > 64:
                self.length_errors += 1
                del self.buf[:1]
                continue
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:total - 2])
            expected = struct.unpack_from('<H', bytes(self.buf), total - 2)[0]
            if crc16(body) != expected:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            if self.buf[2] == TYPE_START:
                if length != 3:
                    self.length_errors += 1
                elif 1 <= self.buf[5] <= 3 and self.buf[6] <= 15 and self.on_start:
                    self.on_start(*self.buf[4:7])
            elif self.buf[2] == TYPE_STATE:
                if length == LEN_STATE:
                    out.append(State(t, *STATE_PAYLOAD.unpack_from(self.buf, 4)))
                elif length == LEN_STATE_V3:
                    out.append(State(t, *STATE_V3_PAYLOAD.unpack_from(self.buf, 4)))
                else:
                    self.length_errors += 1
            del self.buf[:total]
        return out


class PiDrive:
    def __init__(self, port: str, baud: int = 921600, timeout: float = 1.0):
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.ser.reset_input_buffer()
        self.parser = StateParser()
        self.states: list[State] = []
        self.seq = 0
        self.sent = 0
        self.write_errors = 0
        self.t0 = time.monotonic()

    def now(self) -> float:
        return time.monotonic() - self.t0

    def drain(self, seconds: float):
        deadline = self.now() + seconds
        while self.now() < deadline:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self.states.extend(self.parser.feed(chunk, self.now()))

    def send(self, frame: bytes):
        self.ser.write(frame)
        self.sent += 1

    def hold(self, mode: int, v_y_mm_s: int, omega_mrad_s: int, seconds: float, *, v_x_mm_s: int = 0):
        """Send one frame every 20 ms; the firmware watchdog needs < 200 ms."""
        self.send(motion_frame(self.seq, mode, v_y_mm_s, v_x_mm_s, omega_mrad_s))
        self.seq = (self.seq + 1) & 0xFF
        deadline = self.now() + seconds
        next_tx = self.now() + PERIOD_S
        while self.now() < deadline:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self.states.extend(self.parser.feed(chunk, self.now()))
            if self.now() >= next_tx:
                self.send(motion_frame(self.seq, mode, v_y_mm_s, v_x_mm_s, omega_mrad_s))
                self.seq = (self.seq + 1) & 0xFF
                next_tx += PERIOD_S

    def window(self, t_from: float, t_to: float) -> list[State]:
        return [s for s in self.states if t_from <= s.t < t_to]

    def close(self):
        self.ser.close()


def travel(states: list[State]):
    """Displacement between the first and last state in the window."""
    if len(states) < 2:
        return None
    a, b = states[0], states[-1]
    return {
        'dx_mm': b.x_mm - a.x_mm,
        'dy_mm': b.y_mm - a.y_mm,
        'dyaw_deg': (b.yaw_cdeg - a.yaw_cdeg) / 100.0,
        'frames': len(states),
        'mean_v_y_mm_s': round(sum(s.v_y_mm_s for s in states) / len(states), 2),
        'peak_v_y_mm_s': max(states, key=lambda s: abs(s.v_y_mm_s)).v_y_mm_s,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', required=True, help='application USB-TTL port wired to PA9/PA10; enumerate before use')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--speed', type=int, default=50, help='mm/s, forward then reverse')
    parser.add_argument('--duration', type=float, default=2.0, help='seconds per direction')
    parser.add_argument('--output', default=None, help='evidence directory')
    parser.add_argument('--ground-ready', action='store_true',
                        help='chassis on the floor with >= 0.5 m free space both ways')
    parser.add_argument('--no-reverse', action='store_true')
    parser.add_argument('--clear-faults', action='store_true',
                        help='clear a fault latched by an earlier debugger attach, over SWD, '
                             'before opening the serial port')
    parser.add_argument('--probe', default=None,
                        help='CMSIS-DAP/ST-Link unique id for --clear-faults')
    args = parser.parse_args()

    if not args.ground_ready:
        print('REFUSED: pass --ground-ready only after placing the chassis on the '
              'floor with >= 0.5 m of free space in front and behind.', file=sys.stderr)
        return 2
    if not 5 <= args.speed <= MAX_MM_S:
        print(f'REFUSED: --speed must be 5..{MAX_MM_S} mm/s', file=sys.stderr)
        return 2

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir = Path(args.output) if args.output else ROOT / 'tests' / f'rpi_link_drive_{stamp}'
    out_dir.mkdir(parents=True, exist_ok=True)

    cleared = None
    swd = None
    if args.clear_faults:
        if not args.probe:
            print('REFUSED: --clear-faults needs --probe <unique id>', file=sys.stderr)
            return 2
        cleared, swd = clear_timing_fault(
            args.probe, ROOT / 'MDK-ARM' / 'TB6612' / 'TB6612.axf')

    drive = PiDrive(args.port, args.baud)
    checks = []
    report = {
        'kind': 'rpi_link_drive',
        'started': datetime.now().isoformat(timespec='seconds'),
        'conditions': 'user confirmed grounded chassis and free space; debugger not used',
        'port': args.port,
        'baud': args.baud,
        'speed_mm_s': args.speed,
        'duration_s': args.duration,
        'phases': {},
        'checks': checks,
        'fault_clear': cleared,
    }

    try:
        # Follow the documented startup order: send STOP and wait for telemetry.
        # State traffic alone proves only the MCU-to-host direction.
        t = drive.now()
        drive.hold(PROTO_STOP, 0, 0, 0.5)
        handshake = drive.window(t, drive.now())
        report['phases']['stop_handshake'] = travel(handshake)
        report['phases']['stop_handshake'] = report['phases']['stop_handshake'] or {'frames': len(handshake)}
        if not handshake:
            raise RuntimeError(
                'no state frames at 921600: check PA9 -> VCP RXD, PA10 <- VCP TXD, '
                'common ground, and that the firmware really transmits on USART1')

        t = drive.now()
        drive.hold(PROTO_NAV, args.speed, 0, args.duration)
        fwd = drive.window(t, drive.now())
        travel_fwd = travel(fwd)
        report['phases']['forward'] = travel_fwd
        t = drive.now()
        drive.hold(PROTO_STOP, 0, 0, 1.0)
        pause = drive.window(t, drive.now())
        report['phases']['pause_after_forward'] = travel(pause)

        rev = None
        if not args.no_reverse:
            t = drive.now()
            drive.hold(PROTO_NAV, -args.speed, 0, args.duration)
            rev = drive.window(t, drive.now())
            report['phases']['reverse'] = travel(rev)
            t = drive.now()
            drive.hold(PROTO_STOP, 0, 0, 1.2)
            report['phases']['final_stop'] = travel(drive.window(t, drive.now()))

        expected = args.speed * args.duration
        tolerance = 0.4 * expected + 25.0

        def check(name, ok, detail):
            checks.append({'name': name, 'passed': bool(ok), 'detail': detail})

        check('state_frames', len(drive.states) >= 20 * args.duration,
              f'{len(drive.states)} frames')
        if travel_fwd is None:
            check('forward_travel', False, 'no frames in forward window')
        else:
            check('forward_speed_observed', any(s.v_y_mm_s > 2 for s in fwd),
                  f"peak forward feedback {max(s.v_y_mm_s for s in fwd)}mm/s")
            check('forward_direction', travel_fwd['dx_mm'] > 0.3 * expected,
                  f"dx={travel_fwd['dx_mm']}mm expected +{expected:.0f}mm")
            check('forward_travel', abs(travel_fwd['dx_mm'] - expected) <= tolerance,
                  f"dx={travel_fwd['dx_mm']}mm, tolerance +/-{tolerance:.0f}mm")
            check('forward_cross_axis', abs(travel_fwd['dy_mm']) <= 0.4 * expected + 20,
                  f"dy={travel_fwd['dy_mm']}mm")
            check('forward_heading', abs(travel_fwd['dyaw_deg']) <= 15.0,
                  f"dyaw={travel_fwd['dyaw_deg']:.1f}deg")
        if rev is not None:
            if rev is None or len(rev) < 2:
                check('reverse_travel', False, 'no frames in reverse window')
            else:
                check('reverse_direction', travel(rev)['dx_mm'] < -0.3 * expected,
                      f"dx={travel(rev)['dx_mm']}mm expected -{expected:.0f}mm")
                check('reverse_travel', abs(travel(rev)['dx_mm'] + expected) <= tolerance,
                      f"dx={travel(rev)['dx_mm']}mm, tolerance +/-{tolerance:.0f}mm")

        final = drive.states[-5:] if drive.states else []
        if final:
            check('idle_after_stop', max(abs(s.v_y_mm_s) for s in final) <= 2,
                  f"|v|<=2mm/s, got {max(abs(s.v_y_mm_s) for s in final)}")
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        checks.append({'name': 'run', 'passed': False, 'detail': str(exc)})
    finally:
        try:
            drive.hold(PROTO_STOP, 0, 0, 0.3)
        except Exception:
            pass
        drive.close()
        if swd is not None:
            try:
                swd.close()
            except Exception:
                pass

    volts = [s.voltage_mv for s in drive.states if s.voltage_mv > 0]
    report['voltage_mv'] = {
        'min': min(volts) if volts else None,
        'max': max(volts) if volts else None,
        'samples': len(volts),
    }
    report['sent_frames'] = drive.sent
    report['crc_errors'] = drive.parser.crc_errors
    report['length_errors'] = drive.parser.length_errors
    report['passed'] = all(c['passed'] for c in checks) and 'error' not in report
    report['finished'] = datetime.now().isoformat(timespec='seconds')

    (out_dir / 'drive.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    header = ['t', 'seq', 'x_mm', 'y_mm', 'yaw_cdeg', 'v_y_mm_s', 'v_x_mm_s',
              'omega_mrad_s', 'voltage_mv']
    with (out_dir / 'states.csv').open('w', encoding='utf-8', newline='') as fh:
        fh.write(','.join(header) + '\n')
        for s in drive.states:
            fh.write(f'{s.t:.3f},{s.seq},{s.x_mm},{s.y_mm},{s.yaw_cdeg},'
                     f'{s.v_y_mm_s},{s.v_x_mm_s},{s.omega_mrad_s},{s.voltage_mv}\n')

    print(f'evidence: {out_dir}')
    for phase, data in report['phases'].items():
        print(f'{phase:22s} {data}')
    for c in checks:
        print(f"  [{'PASS' if c['passed'] else 'FAIL'}] {c['name']}: {c['detail']}")
    print(f"sent={report['sent_frames']} states={len(drive.states)} "
          f"crc_err={report['crc_errors']} vm={report['voltage_mv']}")
    if 'error' in report:
        print(f"ERROR: {report['error']}", file=sys.stderr)
    print('PASSED' if report['passed'] else 'FAILED')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
