"""Attended 15 cm forward/left trial using the production PC waypoint loop."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT / 'tools'), str(next(p for p in ROOT.glob('26*') if (p / 'rescue_view').is_dir()))]

from autodebug_servo_test import select_serial_port
from autodebug_motor_test import AutoDebugConfig, HardwareProbe
from elftools.elf.elffile import ELFFile
from rescue_view.control import Command
from rescue_view.cruise import CruiseEngine
from rescue_view.serial_navigation import READY, STILL, SerialNavigation
from rescue_view.stats import Stats
from serial.tools import list_ports

IMAGE = ROOT / 'MDK-ARM/TB6612/TB6612.axf'


def flash_and_verify(probe, report):
    if not probe.open():
        raise RuntimeError('Configured ST-Link did not open')
    probe.clear_fault_registers()
    result = probe.flash(str(IMAGE), halt_after=True)
    report['flash'] = asdict(result)
    if not result.success or not result.halted or not probe.target.is_halted():
        raise RuntimeError('Flash or verified halt failed: ' + result.message)
    checked = 0
    with IMAGE.open('rb') as file:
        for seg in ELFFile(file).iter_segments():
            base = int(seg['p_paddr'])
            if seg['p_type'] != 'PT_LOAD' or not 0x08000000 <= base < 0x08200000:
                continue
            expected = seg.data()
            for offset in range(0, len(expected), 2048):
                block = expected[offset:offset + 2048]
                actual = bytes(probe.target.read_memory_block8(base + offset, len(block)))
                if actual != block:
                    raise RuntimeError(f'Flash mismatch at 0x{base + offset:08X}')
            checked += len(expected)
    if checked < 100_000:
        raise RuntimeError('Incomplete flash verification')
    report['verified_flash_bytes'] = checked
    print(f'Flash verified byte for byte ({checked} bytes)', flush=True)


class RecordingLink(SerialNavigation):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.feedback = []
        self.writes = []
        self.phase = 'discovery'
        self.start_time = time.monotonic()

    def _observe(self, sample, now):
        super()._observe(sample, now)
        self.feedback.append(dict(host_s=now - self.start_time, phase=self.phase, **asdict(sample)))

    def _write(self, cmd, session, *, arm=False):
        sent = super()._write(cmd, session, arm=arm)
        self.writes.append(dict(host_s=time.monotonic() - self.start_time, phase=self.phase,
                                session=session, arm=arm, sent=sent, **asdict(cmd)))
        return sent

    def current(self):
        with self._lock:
            return self._sample, time.monotonic() - self._received


def wait_still(link, *, send_stop=False, release=False):
    deadline = time.monotonic() + 5
    still_since = None
    last_stamp = None
    while time.monotonic() < deadline:
        if send_stop:
            link.send(Command(apply_actuators=False))
        s, age = link.current()
        if s and age < .1 and s.stamp != last_stamp:
            last_stamp = s.stamp
            if s.faults:
                raise RuntimeError(f'Board reported motor faults 0x{s.faults:X}')
            if (s.status == READY | STILL and s.mode == 0 and s.voltage_mv >= 8000
                    and (not release or s.session == 0)):
                if still_since is None:
                    still_since = s.stamp
                if s.stamp - still_since >= 400:
                    return s
            else:
                still_since = None
        time.sleep(.02)
    raise RuntimeError(f'Fresh stationary feedback with >=8 V was not established: {link.current()}')


def require(result):
    ok, message = result
    if not ok:
        raise RuntimeError(message)


def run_leg(engine, link, name, direction):
    start, valid, _ = link.latest()
    if not valid:
        raise RuntimeError('No live heading anchor')
    target = {axis: start[axis] + .15 * step for axis, step in zip(('x', 'y'), direction)}
    record = {'phase': name, 'start': start, 'target': target, 'peak_yaw_deg': 0.0}
    link.phase = name
    first = len(link.feedback)
    require(engine.load([target]))
    print(f'{name}: start 0.15 m waypoint, 80 mm/s speed cap', flush=True)
    require(engine.start_task())
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        st = engine.status()
        s, sample_age = link.current()
        if s is None or sample_age >= .1 or s.faults or s.voltage_mv < 7500:
            raise RuntimeError(f'{name}: feedback stale, motor fault, or motor voltage below 7.5 V: {s}')
        if not st['pose_valid'] or st['state'] == 'aborted':
            raise RuntimeError(f"{name}: {st['message']} ({st['serial_navigation']['reason']})")
        pose = st['pose']
        delta = [pose[axis] - start[axis] for axis in ('x', 'y')]
        along = sum(d * v for d, v in zip(delta, direction))
        cross = delta[1] * direction[0] - delta[0] * direction[1]
        yaw = abs(math.degrees(math.remainder(pose['yaw'], math.tau)))
        if along < -.025 or along > .23 or abs(cross) > .06 or yaw > 8 or pose['speed_mm_s'] > 180:
            raise RuntimeError(f'{name}: bounded travel exceeded {delta=} {yaw=} {pose=} ')
        record['peak_yaw_deg'] = max(record['peak_yaw_deg'], yaw)
        if st['state'] == 'finished':
            break
        time.sleep(.01)
    else:
        raise RuntimeError(f'{name}: did not reach the waypoint within 8 s')

    wait_still(link)
    end, valid, _ = link.latest()
    travel = sum((end[a] - start[a]) * d for a, d in zip(('x', 'y'), direction))
    err = math.hypot(end['x'] - target['x'], end['y'] - target['y'])
    frames = link.feedback[first:]
    record.update(final=end, along_mm=travel * 1000, target_error_mm=err * 1000,
                  final_yaw_deg=math.degrees(end['yaw']), feedback_frames=len(frames),
                  nav_feedback_frames=sum(row['mode'] == 1 for row in frames),
                  min_voltage_mv=min((row['voltage_mv'] for row in frames), default=0))
    if not valid or not record['nav_feedback_frames'] or travel < .12 or err > .025:
        raise RuntimeError(f'{name}: final waypoint error or missing NAV acknowledgment: {record}')
    print(f'{name}: {travel*1000:.1f} mm estimated travel, {err*1000:.1f} mm waypoint error, '
          f'{record["peak_yaw_deg"]:.2f} deg peak heading error; board reports parked', flush=True)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--attended', action='store_true', required=True)
    parser.add_argument('--record', required=True, choices=('floor', 'floor_retry', 'floor_repeat'))
    parser.add_argument('--flash', action='store_true', help='Flash and verify the current Keil image before testing')
    args = parser.parse_args()
    outcome_file = HERE / f'{args.record}.json'
    with outcome_file.open('x', encoding='utf-8') as output:
        cfg = AutoDebugConfig.load(str(ROOT / 'autodebug.config.yaml'))
        # VCP on USART1 was explicitly confirmed for this run.
        port = select_serial_port(list_ports.comports(), cfg.serial, True, cfg.debugger.probe_id)
        probe = HardwareProbe(cfg.debugger) if args.flash else None
        link = engine = None
        report = {'port': port.device, 'device_identity': port.hwid,
                  'hex_sha256': hashlib.sha256(IMAGE.with_suffix('.hex').read_bytes()).hexdigest(),
                  'axf_sha256': hashlib.sha256(IMAGE.read_bytes()).hexdigest(),
                  'legs': []}
        try:
            if probe is not None:
                flash_and_verify(probe, report)
            link = RecordingLink.connect(port.device)
            report['baud'] = link.target[1]
            if not link.status()['connected']:
                raise RuntimeError(link.status()['reason'])
            engine = CruiseEngine({'motion_mode': 'continuous', 'cam2_mode': 'off'}, Stats(), link)
            if probe is not None:
                report['halted_when_serial_opened'] = bool(probe.target.is_halted())
                if not report['halted_when_serial_opened']:
                    raise RuntimeError('CPU was not halted while opening USART1')
            link.start()
            if probe is not None and not probe.resume():
                raise RuntimeError('CPU did not resume after USART1 opened')
            report['preflight'] = asdict(wait_still(link, send_stop=True))
            engine.set_control(True)
            require(engine.set_motion(speed_mm_s=80))
            # This temporary map defines its +X along the observed parked front.
            require(engine.set_start_pose(.5, .5, 0))
            deadline = time.monotonic() + 1
            while not link.latest()[1]:
                if time.monotonic() >= deadline:
                    raise RuntimeError(link.status()['reason'])
                time.sleep(.01)
            engine.start()
            report['legs'].append(run_leg(engine, link, 'forward', (1, 0)))
            report['legs'].append(run_leg(engine, link, 'left', (0, 1)))
            report['passed'] = True
        except BaseException as exc:
            report['error'] = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            try:
                if engine is not None and link.is_alive() and link.status()['connected']:
                    link.phase = 'release'
                    engine.set_control(False)
                    report['released_stop'] = asdict(wait_still(link, send_stop=True, release=True))
                    print('Release verified: STOP, stationary, session 0', flush=True)
            except (RuntimeError, OSError) as exc:
                report['release_error'] = str(exc)
                if report.pop('passed', False):
                    raise
            finally:
                if engine is not None:
                    engine.stop()
                elif link is not None:
                    link.close()
                if probe is not None:
                    probe.close()
                if link is not None:
                    report.update(crc_errors=link._stream.crc_errors, serial_errors=link.errors,
                                  feedback=link.feedback, writes=link.writes)
                json.dump(report, output, indent=2, ensure_ascii=False)


if __name__ == '__main__':
    main()
