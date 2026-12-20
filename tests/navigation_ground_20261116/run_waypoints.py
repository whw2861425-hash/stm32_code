"""Run three attended waypoints through the production app and its HTTP API."""

import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
from threading import Event, Thread
import time
from urllib.request import ProxyHandler, Request, build_opener

from run_floor import IMAGE, ROOT, RecordingLink, select_serial_port, wait_still
from autodebug_motor_test import AutoDebugConfig
from serial.tools import list_ports
import app as navigation_app

ORIGIN = {'x': .50, 'y': .50, 'yaw_deg': 0}
GOALS = [{'x': .75, 'y': .50}, {'x': .75, 'y': .75}, {'x': .95, 'y': .95}]
LIMIT_MM_S = 80


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--attended', action='store_true', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    if not out.is_relative_to(ROOT / 'tests'):
        parser.error('Evidence must be inside the project tests directory')
    out.mkdir(parents=True, exist_ok=False)

    cfg = AutoDebugConfig.load(str(ROOT / 'autodebug.config.yaml'))
    port = select_serial_port(list_ports.comports(), cfg.serial, True, cfg.debugger.probe_id)
    config_file = out / 'app_config.json'
    config_file.write_text(json.dumps({'track_dir': str(out)}, indent=2), encoding='utf-8')
    report = {'port': port.device, 'hwid': port.hwid, 'speed_limit_mm_s': LIMIT_MM_S,
              'hex_sha256': hashlib.sha256(IMAGE.with_suffix('.hex').read_bytes()).hexdigest(),
              'origin': ORIGIN, 'targets': GOALS, 'http_events': []}
    ready = Event()
    handles = {}
    make_server = navigation_app.make_server

    class TestLink(RecordingLink):
        @classmethod
        def connect(cls, requested):
            link = super().connect(requested)
            handles['link'] = link
            return link

    def capture_server(*a, **kw):
        handles['server'] = server = make_server(*a, **kw)
        ready.set()
        return server

    def service():
        handles['exit'] = navigation_app.main()

    navigation_app.SerialNavigation = TestLink
    navigation_app.make_server = capture_server
    sys.argv = [str(navigation_app.__file__), '--serial-port', port.device,
                '--config', str(config_file), '--port', '0', '--no-browser']
    server_thread = Thread(target=service, daemon=True)
    listener = build_opener(ProxyHandler({}))
    base = None
    link = None

    def api(action, body=None):
        data = None if body is None else json.dumps(body).encode('utf-8')
        req = Request(f'{base}/api/cruise/{action}', data=data,
                      headers={'Content-Type': 'application/json'})
        with listener.open(req, timeout=.5) as response:
            result = json.load(response)
        if body is None:
            return result
        report['http_events'].append({'action': action, 'request': body, 'response': result})
        if not result['ok']:
            raise RuntimeError(f'{action}: {result.get("error")}')
        return result['status']

    server_thread.start()
    try:
        if not ready.wait(4):
            raise RuntimeError(f'Planner server did not start: {handles.get("exit")}')
        base = f"http://127.0.0.1:{handles['server'].server_port}"
        link = handles['link']
        with listener.open(base + '/planner', timeout=1) as response:
            report['planner_http_status'] = response.status
        if not link.status()['connected']:
            raise RuntimeError(link.status()['reason'])
        api('reset', {})
        report['preflight'] = asdict(wait_still(link, release=True))
        api('motion', {'mode': 'continuous', 'speed_mm_s': LIMIT_MM_S, 'sweep': False})
        api('start_pose', ORIGIN)
        end = time.monotonic() + 1
        while not api('status')['pose_valid']:
            if time.monotonic() >= end:
                raise RuntimeError(link.status()['reason'])
            time.sleep(.015)
        api('load', {'waypoints': GOALS})

        print(f'{port.device}: armed and stationary. Running one route with {len(GOALS)} fixed waypoints.', flush=True)
        link.phase = 'route'
        api('start', {})
        deadline = time.monotonic() + 22
        passed = 0
        while time.monotonic() < deadline:
            st = api('status')
            s, age = link.current()
            if s is None or age >= .1 or s.faults or s.voltage_mv < 7500 or not st['pose_valid']:
                raise RuntimeError(f'Invalid route feedback: {st["message"]}, {s}')
            if st['state'] == 'aborted':
                raise RuntimeError(st['message'])
            p = st['pose']
            yaw = abs(math.degrees(math.remainder(p['yaw'], math.tau)))
            if not (.445 <= p['x'] <= 1.01 and .445 <= p['y'] <= 1.01) or yaw > 8 or p['speed_mm_s'] > 180:
                raise RuntimeError(f'Route guard stopped the test: {p}')
            if st['passed'] != passed:
                passed = st['passed']
                print(f'Waypoint {passed}/{len(GOALS)} accepted by controller', flush=True)
            if st['state'] == 'finished' and passed == len(GOALS):
                report['finished'] = st
                break
            time.sleep(.023)
        else:
            raise RuntimeError('Three-waypoint route exceeded 22 s')

        report['parked'] = asdict(wait_still(link))
        report['parked_pose'] = link.latest()[0]
        link.phase = 'release'
        api('reset', {})
        report['released'] = asdict(wait_still(link, release=True))
        report['passed'] = True
        print('Route finished. STOP, stationary, no faults, session released.', flush=True)
    except BaseException as error:
        report['error'] = f'{type(error).__name__}: {error}'
        raise
    finally:
        if link and not report.get('passed'):
            link.invalidate()
            try:
                api('reset', {})
                report['released_after_failure'] = asdict(wait_still(link, release=True))
            except (OSError, RuntimeError) as error:
                report['stop_verification_error'] = str(error)
        try:
            if base:
                handles['server'].shutdown()
            server_thread.join(2)
            report['app_exit'] = handles.get('exit')
            if link:
                report.update(feedback=link.feedback, writes=link.writes,
                              crc_errors=link._stream.crc_errors, serial_errors=link.errors)
            if 'finished' in report:
                session = report['finished']['track']['session']
                with (out / f'trajectory_{session}.csv').open(encoding='utf-8', newline='') as file:
                    report['arrival_events'] = [r for r in csv.DictReader(file) if r['event'].startswith('arrive_wp')]
                if len(report['arrival_events']) != len(GOALS):
                    raise RuntimeError('Trajectory does not contain all arrival events')
            if report.get('passed') and (report['app_exit'] != 0 or report['crc_errors'] or report['serial_errors']):
                raise RuntimeError('Service shutdown or serial validation failed')
        except BaseException as error:
            report['passed'] = False
            report['verification_error'] = str(error)
            raise
        finally:
            (out / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
