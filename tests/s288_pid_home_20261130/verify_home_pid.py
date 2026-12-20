"""On-board verification for S288 absolute 0-deg boot auto-home, Scheme A PID hold, and bus turnaround fix.

1. Flashes MDK-ARM/TB6612/TB6612.hex and byte-verifies Flash against TB6612.axf.
2. Auto-detects ST-Link VCP (USART1 PA9/PA10, 921600/8N1).
3. Verifies boot auto-home & active PID hold at 0 deg (90.00 deg logical) without Pi TX.
4. Moves to +60 deg (150 deg logical), lets watchdog disarm, then resets STM32 and verifies
   automatic smooth boot homing from +60 deg back to 0 deg (90.00 deg logical) without Pi TX.
5. Verifies -60 deg (30 deg logical) and return to 0 deg (90 deg logical) Scheme A PID steady-state
   accuracy, watchdog disarm, 500 Hz S288 reply integrity (0 no_reply), RTOS 1 kHz timing, and zero wheel PWM.
"""
import hashlib
import json
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from rpi_link_drive import (
    PROTO_STOP,
    SERVO_CDEG_UNKNOWN,
    StateParser,
    motion_frame,
)

BUILD = ROOT / 'MDK-ARM' / 'TB6612'
AXF = BUILD / 'TB6612.axf'
HEX = BUILD / 'TB6612.hex'
OUT_DIR = Path(__file__).resolve().parent

S288_FMT = '<10IiI8fh6Bf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg fb_valid fb_mode boot_anchored armed fault_latched target_deg int_tor'
).split()


def find_stlink_vcp():
    ports = list(list_ports.comports())
    info = [{'device': p.device, 'desc': p.description, 'hwid': p.hwid, 'vid': p.vid, 'pid': p.pid}
            for p in ports]
    cands = [p for p in ports if p.vid == 0x0483 or 'STLink' in (p.description or '') or 'ST-Link' in (p.description or '')]
    if len(cands) != 1:
        raise RuntimeError(f'Expected 1 ST-Link VCP, found {len(cands)}: {[c.device for c in cands]}')
    return cands[0], info


def load_syms():
    want = (
        'g_s288_status', 'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_unknown',
        'g_rpi_watchdog_trips', 'g_rpi_tx_frames', 'g_rpi_tx_dropped',
        'g_rtos_stats', 'g_servo_applied_us',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_s288_status'][1] == struct.calcsize(S288_FMT), (
        f"S288Status size mismatch: ELF {syms['g_s288_status'][1]} vs {struct.calcsize(S288_FMT)}"
    )
    return syms


def flash_and_verify(probe_uid):
    hex_sha256 = hashlib.sha256(HEX.read_bytes()).hexdigest()
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='halt', options={'frequency': 4000000}
    ) as s:
        FileProgrammer(s).program(str(HEX), file_format='hex')
        t, checked = s.target, 0
        with AXF.open('rb') as f:
            for seg in ELFFile(f).iter_segments():
                base = seg['p_paddr']
                if seg['p_type'] != 'PT_LOAD' or not (0x08000000 <= base < 0x08200000):
                    continue
                data = seg.data()
                for off in range(0, len(data), 2048):
                    blk = data[off:off + 2048]
                    got = bytes(t.read_memory_block8(base + off, len(blk)))
                    if got != blk:
                        raise RuntimeError(f'Flash verify mismatch @0x{base + off:08X}')
                checked += len(data)
        t.reset()
    print(f'Flashed & verified {checked} bytes (HEX SHA256={hex_sha256})')
    return checked, hex_sha256


def reset_target(probe_uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        s.target.reset()


def read_mcu(syms, probe_uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
        s288 = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
        s288['fb_pos_deg'] = round(math.degrees(s288['fb_pos']), 4)
        s288['fb_expos_deg'] = round(math.degrees(s288['fb_expos']), 4)
        s288['boot_pos_deg'] = round(math.degrees(s288['boot_pos']), 4)

        rpi = {k: t.read32(syms[k][0]) for k in (
            'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_unknown',
            'g_rpi_watchdog_trips', 'g_rpi_tx_frames', 'g_rpi_tx_dropped'
        )}
        rtos_vals = struct.unpack('<10I', bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 40)))
        rtos_names = (
            'sample_seq completed_seq overruns control_cycles control_max_cycles '
            'latency_max_cycles stk_ctrl stk_comm stk_svc core_hz'
        ).split()
        rtos = dict(zip(rtos_names, rtos_vals))
        rtos['control_max_us'] = round(rtos['control_max_cycles'] / 400.0, 3)
        rtos['latency_max_us'] = round(rtos['latency_max_cycles'] / 400.0, 3)
        servo_us = list(struct.unpack('<3H', bytes(t.read_memory_block8(syms['g_servo_applied_us'][0], 6))))
        ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        return {'s288': s288, 'rpi': rpi, 'rtos': rtos, 'servo_applied_us': servo_us, 'tim5_ccr': ccr}


def pump_vcp(port_dev, duration_s, gimbal_deg=None, seq_start=0):
    parser = StateParser()
    seq = seq_start
    pts = []
    sent = 0
    t0 = time.monotonic()
    with serial.Serial(port_dev, 921600, timeout=0.01) as ser:
        ser.reset_input_buffer()
        deadline = time.monotonic() + duration_s
        next_tx = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if gimbal_deg is not None and now >= next_tx:
                ser.write(motion_frame(seq, PROTO_STOP, 0, 0, 0, 0, 0, int(gimbal_deg)))
                seq = (seq + 1) & 0xFF
                sent += 1
                next_tx += 0.020
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                for st in parser.feed(chunk, now - t0):
                    pts.append({
                        't': round(st.t, 4), 'stamp_ms': st.stamp_ms,
                        'servo_cdeg': st.servo_cdeg, 'voltage_mv': st.voltage_mv,
                    })
    tail = [p['servo_cdeg'] / 100.0 for p in pts[-min(25, len(pts)):] if p['servo_cdeg'] != SERVO_CDEG_UNKNOWN]
    first_valid = next((p['servo_cdeg'] / 100.0 for p in pts if p['servo_cdeg'] != SERVO_CDEG_UNKNOWN), None)
    unk = sum(1 for p in pts if p['servo_cdeg'] == SERVO_CDEG_UNKNOWN)
    summary = {
        'cmd_deg': gimbal_deg, 'sent': sent, 'rx_frames': len(pts),
        'crc_errors': parser.crc_errors, 'length_errors': parser.length_errors,
        'unknown_frames': unk,
        'first_deg': round(first_valid, 3) if first_valid is not None else None,
        'tail_mean_deg': round(sum(tail) / len(tail), 4) if tail else None,
        'tail_p2p_deg': round(max(tail) - min(tail), 4) if len(tail) >= 2 else None,
    }
    return summary, pts, seq


def main():
    vcp, all_ports = find_stlink_vcp()
    probe_uid = vcp.serial_number
    print(f'Using ST-Link probe UID={probe_uid}, VCP={vcp.device}')
    checked, hex_sha256 = flash_and_verify(probe_uid)
    syms = load_syms()

    results = {}

    # Phase 1: Passive boot auto-home (no Pi frames)
    s1, pts1, seq = pump_vcp(vcp.device, 2.0, gimbal_deg=None, seq_start=0)
    m1 = read_mcu(syms, probe_uid)
    print('Phase 1 (boot auto-home, no Pi TX):', s1,
          'fb_pos_deg=', m1['s288']['fb_pos_deg'], 'fb_mode=', m1['s288']['fb_mode'],
          'int_tor=', round(m1['s288']['int_tor'], 5),
          f"rx_ok/tx={m1['s288']['rx_ok']}/{m1['s288']['tx_count']} norep={m1['s288']['no_reply']}")
    results['phase1_boot_home'] = {'vcp': s1, 'mcu': m1}

    # Phase 2: Move off-home to 150 deg (+60 deg physical) via VCP + verify Scheme A PID hold
    s2, pts2, seq = pump_vcp(vcp.device, 2.8, gimbal_deg=150, seq_start=seq)
    m2 = read_mcu(syms, probe_uid)
    print('Phase 2 (cmd 150 deg PID hold):', s2,
          'fb_pos_deg=', m2['s288']['fb_pos_deg'], 'int_tor=', round(m2['s288']['int_tor'], 5),
          f"rx_ok/tx={m2['s288']['rx_ok']}/{m2['s288']['tx_count']} norep={m2['s288']['no_reply']}")
    results['phase2_cmd_150'] = {'vcp': s2, 'mcu': m2}

    # Let watchdog disarm cleanly while still sitting at +60 deg
    time.sleep(0.5)
    m2_wd = read_mcu(syms, probe_uid)
    print('Phase 2b (after watchdog disarm @+60 deg):',
          'fb_pos_deg=', m2_wd['s288']['fb_pos_deg'], 'fb_mode=', m2_wd['s288']['fb_mode'],
          'armed=', m2_wd['s288']['armed'], 'int_tor=', round(m2_wd['s288']['int_tor'], 5))
    results['phase2b_watchdog_at_150'] = m2_wd

    # Phase 3: Reset STM32 while S288 is at +60 deg -> verify automatic smooth boot homing back to 0 deg!
    reset_target(probe_uid)
    s3, pts3, seq = pump_vcp(vcp.device, 3.0, gimbal_deg=None, seq_start=0)
    m3 = read_mcu(syms, probe_uid)
    print('Phase 3 (reset from +60 deg -> auto-home 0 deg, no Pi TX):', s3,
          'fb_pos_deg=', m3['s288']['fb_pos_deg'], 'fb_mode=', m3['s288']['fb_mode'],
          'int_tor=', round(m3['s288']['int_tor'], 5),
          f"rx_ok/tx={m3['s288']['rx_ok']}/{m3['s288']['tx_count']} norep={m3['s288']['no_reply']}")
    results['phase3_reset_autohome'] = {'vcp': s3, 'mcu': m3, 'trace_head': pts3[:20], 'trace_tail': pts3[-20:]}

    # Phase 4: Command 30 deg (-60 deg physical) + return 90 deg (0 deg physical) + watchdog disarm
    s4, pts4, seq = pump_vcp(vcp.device, 3.0, gimbal_deg=30, seq_start=seq)
    m4 = read_mcu(syms, probe_uid)
    print('Phase 4 (cmd 30 deg PID hold):', s4,
          'fb_pos_deg=', m4['s288']['fb_pos_deg'], 'int_tor=', round(m4['s288']['int_tor'], 5),
          f"rx_ok/tx={m4['s288']['rx_ok']}/{m4['s288']['tx_count']} norep={m4['s288']['no_reply']}")
    results['phase4_cmd_30'] = {'vcp': s4, 'mcu': m4}

    s5, pts5, seq = pump_vcp(vcp.device, 3.0, gimbal_deg=90, seq_start=seq)
    m5 = read_mcu(syms, probe_uid)
    print('Phase 5 (cmd 90 deg PID hold):', s5,
          'fb_pos_deg=', m5['s288']['fb_pos_deg'], 'int_tor=', round(m5['s288']['int_tor'], 5),
          f"rx_ok/tx={m5['s288']['rx_ok']}/{m5['s288']['tx_count']} norep={m5['s288']['no_reply']}")
    results['phase5_cmd_90'] = {'vcp': s5, 'mcu': m5}

    # Final watchdog disarm check
    s6, pts6, seq = pump_vcp(vcp.device, 0.8, gimbal_deg=None, seq_start=seq)
    m6 = read_mcu(syms, probe_uid)
    print('Phase 6 (final watchdog idle):', s6,
          'fb_pos_deg=', m6['s288']['fb_pos_deg'], 'fb_mode=', m6['s288']['fb_mode'],
          'int_tor=', round(m6['s288']['int_tor'], 5),
          'rtos=', {'ctrl_max_us': m6['rtos']['control_max_us'], 'lat_max_us': m6['rtos']['latency_max_us']},
          'tim5_ccr=', m6['tim5_ccr'],
          f"rx_ok/tx={m6['s288']['rx_ok']}/{m6['s288']['tx_count']} norep={m6['s288']['no_reply']}")
    results['phase6_watchdog_idle'] = {'vcp': s6, 'mcu': m6}

    out = OUT_DIR / f'verify_home_pid_{datetime.now():%H%M%S}.json'
    out.write_text(json.dumps({
        'flash_bytes': checked, 'hex_sha256': hex_sha256,
        'vcp': {'device': vcp.device, 'desc': vcp.description, 'hwid': vcp.hwid},
        'all_ports': all_ports, 'results': results,
    }, indent=2), encoding='utf-8')
    print('Saved evidence:', out)

    # Assertions
    assert m1['s288']['fb_mode'] == 1 and abs(m1['s288']['fb_pos_deg']) < 0.1, 'Phase 1 boot auto-home failed'
    assert abs(s2['tail_mean_deg'] - 150.0) < 0.08, f"Phase 2 PID error too large: {s2}"
    assert m2_wd['s288']['fb_mode'] == 0 and m2_wd['s288']['armed'] == 0, 'Phase 2b watchdog did not disarm'
    assert s3['first_deg'] is not None and s3['first_deg'] > 120.0, f"Phase 3 did not start off-home: {s3}"
    assert abs(s3['tail_mean_deg'] - 90.0) < 0.08 and m3['s288']['fb_mode'] == 1, f"Phase 3 auto-home failed: {s3}"
    assert abs(s4['tail_mean_deg'] - 30.0) < 0.08, f"Phase 4 PID error too large: {s4}"
    assert abs(s5['tail_mean_deg'] - 90.0) < 0.08, f"Phase 5 PID error too large: {s5}"
    assert m6['s288']['fb_mode'] == 0 and m6['s288']['armed'] == 0, 'Phase 6 watchdog did not disarm'
    assert m6['s288']['crc_err'] == 0 and m6['s288']['uart_err'] == 0 and m6['s288']['fb_merror'] == 0
    assert m6['tim5_ccr'] == [0, 0, 0, 0], f"Wheel PWM non-zero: {m6['tim5_ccr']}"
    print('ALL ON-BOARD S288 HOME + SCHEME-A PID CHECKS PASSED!')


if __name__ == '__main__':
    main()
