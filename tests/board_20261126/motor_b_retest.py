"""Attended, lifted, two-direction test of only motor B via production SWD requests."""

import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
import struct
import time

from board_acceptance import (AutoDebugConfig, Bench, ConnectHelper, ELFFile, HERE,
                              HardwareProbe, IMAGE, ROOT, Serial, check, config_value,
                              list_ports, select_serial_port, verify_flash)


def request(bench, name, value=1):
    bench.target.write32(bench.symbols[name], value)
    bench.target.flush()


def wait_until(read, expected, label):
    deadline = time.monotonic() + .25
    while time.monotonic() < deadline:
        if read() == expected:
            return
        time.sleep(.012)
    raise RuntimeError(f'{label} did not acknowledge')


def stopped(bench):
    request(bench, 'g_motor_stop_request')
    wait_until(lambda: bench.word('g_motor_stop_request'), 0, 'STOP')
    time.sleep(.30)
    return bench.stop_state(require_fault_free=False)


def supply(bench):
    check(bench.byte('g_d24a_voltage_valid') == 1, 'Voltage sample invalid')
    sampled_ms = bench.word('g_d24a_voltage_last_sample_ms')
    check((bench.word('uwTick') - sampled_ms) % (1 << 32) < 150,
          'Voltage sample stale')
    return bench.word('g_d24a_voltage_filtered_mv')


def test_direction(bench, rpm, result):
    before = stopped(bench)
    result['before'] = before
    if before['faults']:
        request(bench, 'g_motor_clear_request')
        wait_until(lambda: bench.word('g_motor_clear_request'), 0, 'CLEAR')
        bench.stop_state()
    check(not bench.byte('g_rpi_online') and not bench.byte('g_chassis_serial_active'), 'Serial control is active')
    check(supply(bench) >= 8000, 'Motor supply below 8 V')

    sequence = (bench.word('g_motor_ack_seq') + 1) % (1 << 32)
    keepalive = bench.word('g_motor_keepalive_ack')
    data = struct.pack('<4f', 0, rpm, 0, 0)
    started = time.monotonic()
    next_renewal = started + .14
    samples = result['samples'] = []
    try:
        bench.target.write_memory_block8(bench.symbols['g_motor_target_rpm'], data)
        request(bench, 'g_motor_submit_seq', sequence)
        wait_until(lambda: bench.word('g_motor_ack_seq'), sequence, 'B target')
        check(bench.byte('g_motor_last_result') == 0, 'B target rejected')
        while time.monotonic() - started < 1.30:
            wheels = bench.wheels()
            driver = bench.driver_b()
            fault_channels = bench.target.read32(bench.symbols['g_motor_feedback'] + 392)
            raw_b = bench.target.read16(0x40010024)
            now = time.monotonic()
            row = dict(elapsed_ms=round((now - started) * 1000), **wheels,
                       driver_b=driver, fault_channels=fault_channels, tim1_count=raw_b)
            samples.append(row)
            check(not any(wheels['pwm'][i] for i in (0, 2, 3)), f'Unexpected output on another wheel: {row}')
            if wheels['faults']:
                check(wheels['faults'] == 2 and fault_channels == 2, f'Unexpected motor fault: {row}')
                break
            check(abs(wheels['rpm'][1]) <= 40 and abs(wheels['pwm'][1]) <= 500,
                  f'B wheel exceeded the test bound: {row}')
            if now >= next_renewal:
                check(supply(bench) >= 7500, 'Motor supply below 7.5 V under load')
                keepalive = (keepalive + 1) % (1 << 32)
                request(bench, 'g_motor_keepalive_seq', keepalive)
                wait_until(lambda: bench.word('g_motor_keepalive_ack'), keepalive, 'Keepalive')
                next_renewal = now + .14
            time.sleep(.025)
    finally:
        result['after'] = stopped(bench)

    delta = result['after']['ticks'][1] - before['ticks'][1]
    result['encoder_delta'] = delta
    result['peak_output_percent'] = max((row['driver_b']['ccr'] * 100 / (row['driver_b']['arr'] + 1)
                                         for row in samples), default=0)
    result['direction_pin_masks'] = sorted({row['driver_b']['direction_pins'] for row in samples
                                            if row['driver_b']['ccr']})
    expected_pins = 2 if rpm > 0 else 1
    result['passed'] = (rpm * delta > 23.5 * 300 and not result['after']['faults']
                        and result['direction_pin_masks'] == [expected_pins])
    print(f'B {rpm:+g} rpm: encoder {delta:+d}, PWM {result["peak_output_percent"]:.1f}%, '
          f'PC2/PC3 mask {result["direction_pin_masks"]}, fault 0x{result["after"]["faults"]:x}', flush=True)


def flash_and_open_serial(probe, elf, port, report):
    target = probe.target
    device_id = target.read32(0x5C001000)
    flash_kib = target.read16(0x1FF1E880)
    report['mcu'] = {'device_id': hex(device_id & 0xFFF), 'revision_id': hex(device_id >> 16),
                     'flash_kib': flash_kib}
    check((device_id & 0xFFF) == 0x450 and flash_kib == 2048, f'Unexpected MCU: {report["mcu"]}')
    print(f'Compatible MCU: {report["mcu"]}', flush=True)
    probe.clear_fault_registers()
    result = probe.flash(str(IMAGE), halt_after=True)
    report['flash'] = asdict(result)
    check(result.success and result.halted and probe.target.is_halted(), f'Flash failed: {result}')
    report['verified_flash_bytes'] = verify_flash(probe.target, elf)
    print(f'Flash verified: {report["verified_flash_bytes"]} bytes', flush=True)
    uart = Serial(baudrate=config_value('UART1_BAUDRATE'), timeout=0, write_timeout=.2)
    try:
        uart.dtr = uart.rts = False
        uart.port = port.device
        uart.open()
        report['serial'] = {'port': port.device, 'baud': uart.baudrate, 'identity': port.hwid,
                            'halted_at_open': probe.target.is_halted()}
        check(report['serial']['halted_at_open'] and probe.resume(), 'Halt/open/resume sequence failed')
        return uart
    except BaseException:
        uart.close()
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--lifted', action='store_true')
    mode.add_argument('--preflight', action='store_true')
    mode.add_argument('--flash-lifted-vcp', action='store_true')
    parser.add_argument('--direction', choices=('both', 'forward', 'reverse'), default='both')
    args = parser.parse_args()
    image_hash = hashlib.sha256(IMAGE.with_suffix('.hex').read_bytes()).hexdigest()
    cfg = AutoDebugConfig.load(str(ROOT / 'autodebug.config.yaml'))
    probe_ids = {p.unique_id for p in ConnectHelper.get_all_connected_probes(blocking=False)}
    port = None
    if args.flash_lifted_vcp:
        ports = list_ports.comports()
        matches = [p for p in ports if p.serial_number in probe_ids and p.vid == 0x0483]
        check(len(matches) == 1, 'Could not identify one matching ST-Link and VCP')
        cfg.debugger.probe_id = matches[0].serial_number
        port = select_serial_port(ports, cfg.serial, True, cfg.debugger.probe_id)
    else:
        previous = json.loads((HERE / 'board_085654_716208.json').read_text(encoding='utf-8'))
        check(image_hash == previous['hex_sha256'], 'Current image differs from the last verified image')
        cfg.debugger.probe_id = previous['flash']['probe_id']
        check(cfg.debugger.probe_id in probe_ids, 'Previously verified ST-Link is disconnected')
        cfg.debugger.connect_mode = 'attach'
    probe = HardwareProbe(cfg.debugger)
    report = {'time': datetime.now().astimezone().isoformat(), 'image_sha256': image_hash,
              'probe': cfg.debugger.probe_id, 'runs': []}
    bench = uart = None
    try:
        with IMAGE.open('rb') as file:
            elf = ELFFile(file)
            symbols = {entry.name: entry['st_value'] for entry in elf.get_section_by_name('.symtab').iter_symbols()}
            check(probe.open(), 'Could not open ST-Link session')
            if args.flash_lifted_vcp:
                uart = flash_and_open_serial(probe, elf, port, report)
            else:
                check(probe.resume(), 'Could not resume the board')
                for segment in elf.iter_segments():
                    base = segment['p_paddr']
                    if segment['p_type'] == 'PT_LOAD' and 0x08000000 <= base < 0x08200000:
                        mark = segment.data()[:128]
                        check(bytes(probe.target.read_memory_block8(base, len(mark))) == mark,
                              f'Loaded image mismatch at 0x{base:08x}')
        bench = Bench(probe.target, uart, symbols)
        if uart is not None:
            bench.run(.80)
            report['boot_uart'] = {'valid_frames': bench.frames[0x11], 'invalid_frames': bench.bad_frames,
                                   'last': bench.last.get(0x11)}
            check(bench.frames[0x11] >= 25, 'No sustained startup telemetry on the confirmed VCP')
        report['initial'] = bench.stop_state(require_fault_free=False)
        report['supply_mv'] = supply(bench)
        if args.preflight:
            print(f'Preflight: {report["supply_mv"]} mV, {report["initial"]}', flush=True)
            report['passed'] = report['supply_mv'] >= 8000
        else:
            targets = {'both': (23.5, -23.5), 'forward': (23.5,), 'reverse': (-23.5,)}
            for rpm in targets[args.direction]:
                result = {'rpm': rpm}
                report['runs'].append(result)
                test_direction(bench, rpm, result)
            report['passed'] = all(row['passed'] for row in report['runs'])
    except BaseException as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        try:
            if bench is not None and not args.preflight:
                report['final_stop'] = stopped(bench)
                report['final_b_driver'] = bench.driver_b()
        finally:
            if report.get('flash', {}).get('success'):
                probe.resume()
            probe.close()
            try:
                if bench is not None and uart is not None:
                    bench.run(.50, dict(nav=(0, 0, 0, 0)))
                    state = bench.last.get(0x13)
                    report['parked_uart'] = {'valid_frames': bench.frames[0x13], 'last': state}
                    check(state and bench.frames[0x13] >= 12 and all(state[key] == 0 for key in
                          ('mode', 'session', 'v_y', 'v_x')), 'Could not verify STOP on VCP')
            finally:
                if uart is not None:
                    uart.close()
                prefix = 'replacement_motor_b' if args.flash_lifted_vcp else 'motor_b'
                path = HERE / f'{prefix}_{datetime.now():%H%M%S_%f}.json'
                path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
                print(f'Results: {path}', flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
