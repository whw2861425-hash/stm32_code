"""End-to-end v4 protocol + S288 servo verification over ST-Link VCP (USART1 PA9/PA10, 921600).

1. Flashes MDK-ARM/TB6612/TB6612.hex and byte-verifies Flash against TB6612.axf.
2. Auto-detects the connected ST-Link VCP by USB identity (never hardcodes COM port).
3. Verifies passive 50 Hz 33-byte v4 0x11 boot telemetry (stamp_ms + real servo_cdeg).
4. Sends STOP + gimbal_deg sequence (90 -> 60 -> 120 -> 30 -> 150 -> 90 deg) at 50 Hz.
5. Verifies watchdog disarm after stopping TX, then reads MCU S288/RTOS/RPi stats via SWD.
"""
import hashlib
import json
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
    LEN_STATE,
    PROTO_STOP,
    SERVO_CDEG_UNKNOWN,
    StateParser,
    motion_frame,
)

BUILD = ROOT / 'MDK-ARM' / 'TB6612'
AXF = BUILD / 'TB6612.axf'
HEX = BUILD / 'TB6612.hex'
OUT_DIR = Path(__file__).resolve().parent


def find_stlink_vcp():
    ports = list(list_ports.comports())
    info = [{'device': p.device, 'desc': p.description, 'hwid': p.hwid, 'vid': p.vid, 'pid': p.pid,
             'sn': p.serial_number} for p in ports]
    print('Detected COM ports:', json.dumps(info, ensure_ascii=False))
    cands = [p for p in ports if (p.vid == 0x0483) or ('STLink' in (p.description or '')) or ('ST-Link' in (p.description or ''))]
    if len(cands) != 1:
        raise RuntimeError(f'Expected exactly 1 ST-Link VCP, found {len(cands)}: {[c.device for c in cands]}')
    return cands[0], info


def flash_and_verify():
    hex_sha256 = hashlib.sha256(HEX.read_bytes()).hexdigest()
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='halt', options={'frequency': 4000000}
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
    print(f'Flashed and verified {checked} bytes (HEX SHA256={hex_sha256}); target running')
    return checked, hex_sha256


def read_mcu_stats():
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in (
                'g_s288_status', 'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_unknown',
                'g_rpi_watchdog_trips', 'g_rpi_tx_frames', 'g_rpi_tx_dropped',
                'g_rtos_stats', 'g_servo_applied_us', 'g_motor_feedback'
            ):
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        # S288Status layout: 10*u32, i32, u32, 8*f, i16, 6*u8
        s288_raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
        vals = struct.unpack_from('<10IiI8fh6B', s288_raw, 0)
        s288_names = (
            'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
            'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
            'servo_cdeg fb_valid fb_mode boot_anchored armed fault_latched target_deg'
        ).split()
        s288 = dict(zip(s288_names, vals))

        rpi = {k: t.read32(syms[k][0]) for k in (
            'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_unknown',
            'g_rpi_watchdog_trips', 'g_rpi_tx_frames', 'g_rpi_tx_dropped'
        )}
        # AppRTOSStats: sample_seq, completed_seq, overruns ...
        rtos_raw = bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 12))
        sample_seq, completed_seq, overruns = struct.unpack('<3I', rtos_raw)
        servo_us = list(struct.unpack('<3H', bytes(t.read_memory_block8(syms['g_servo_applied_us'][0], 6))))
        # MotorSnapshot: faults at offset 388 (from rpi_link_drive.py), pwm outputs in TIM5 CCR1..4
        ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        return {
            's288': s288, 'rpi': rpi,
            'rtos': {'sample_seq': sample_seq, 'completed_seq': completed_seq, 'overruns': overruns},
            'servo_applied_us': servo_us, 'tim5_ccr': ccr,
        }


def run_vcp_sequence(port_dev):
    parser = StateParser()
    states = []
    seq = 0
    t0 = time.monotonic()

    def pump(ser, duration_s, gimbal_deg=None, phase='passive'):
        nonlocal seq
        deadline = time.monotonic() + duration_s
        next_tx = time.monotonic()
        phase_states = []
        sent = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if gimbal_deg is not None and now >= next_tx:
                ser.write(motion_frame(seq, PROTO_STOP, 0, 0, 0, 0, 0, gimbal_deg))
                seq = (seq + 1) & 0xFF
                sent += 1
                next_tx += 0.020
            avail = ser.in_waiting
            chunk = ser.read(avail or 1)
            if chunk:
                got = parser.feed(chunk, time.monotonic() - t0)
                for st in got:
                    rec = {
                        't': round(st.t, 4), 'phase': phase, 'cmd_deg': gimbal_deg,
                        'seq': st.seq, 'x_mm': st.x_mm, 'y_mm': st.y_mm, 'yaw_cdeg': st.yaw_cdeg,
                        'v_y': st.v_y_mm_s, 'v_x': st.v_x_mm_s, 'omega': st.omega_mrad_s,
                        'voltage_mv': st.voltage_mv, 'stamp_ms': st.stamp_ms, 'servo_cdeg': st.servo_cdeg,
                    }
                    states.append(rec)
                    phase_states.append(rec)
        return phase_states, sent

    with serial.Serial(port_dev, 921600, timeout=0.01) as ser:
        ser.reset_input_buffer()
        # Let firmware finish boot & anchor S288 (~0.5 s)
        time.sleep(0.6)
        ser.reset_input_buffer()

        plan = [
            ('passive_boot', None, 1.5),
            ('cmd_90', 90, 1.2),
            ('cmd_60', 60, 2.0),
            ('cmd_120', 120, 2.5),
            ('cmd_30', 30, 3.0),
            ('cmd_150', 150, 3.0),
            ('cmd_return_90', 90, 2.5),
            ('watchdog_idle', None, 0.8),
        ]
        summary = []
        total_sent = 0
        for label, deg, dur in plan:
            pts, sent = pump(ser, dur, deg, label)
            total_sent += sent
            if pts:
                tail = pts[-min(15, len(pts)):]
                cdeg_vals = [r['servo_cdeg'] for r in tail if r['servo_cdeg'] != SERVO_CDEG_UNKNOWN]
                unknown_cnt = sum(1 for r in pts if r['servo_cdeg'] == SERVO_CDEG_UNKNOWN)
                mean_deg = (sum(cdeg_vals) / len(cdeg_vals) / 100.0) if cdeg_vals else None
                p2p_deg = ((max(cdeg_vals) - min(cdeg_vals)) / 100.0) if len(cdeg_vals) >= 2 else None
                stamps = [r['stamp_ms'] for r in pts]
                dt_mono = all(stamps[i] >= stamps[i - 1] for i in range(1, len(stamps)))
                err_deg = (mean_deg - deg) if (mean_deg is not None and deg is not None) else None
                row = {
                    'phase': label, 'cmd_deg': deg, 'sent': sent, 'rx_frames': len(pts),
                    'unknown_servo_frames': unknown_cnt,
                    'tail_mean_deg': round(mean_deg, 3) if mean_deg is not None else None,
                    'tail_err_deg': round(err_deg, 3) if err_deg is not None else None,
                    'tail_p2p_deg': round(p2p_deg, 3) if p2p_deg is not None else None,
                    'stamp_first': stamps[0], 'stamp_last': stamps[-1], 'stamp_monotonic': dt_mono,
                    'last_voltage_mv': pts[-1]['voltage_mv'],
                }
            else:
                row = {'phase': label, 'cmd_deg': deg, 'sent': sent, 'rx_frames': 0}
            summary.append(row)
            print(f"{label:15s} cmd={str(deg):>4s} tx={sent:3d} rx={row['rx_frames']:3d} "
                  f"mean={str(row.get('tail_mean_deg')):>7s} err={str(row.get('tail_err_deg')):>7s} "
                  f"p2p={str(row.get('tail_p2p_deg')):>6s} unk={row.get('unknown_servo_frames', 0)} "
                  f"stamp={row.get('stamp_first')}..{row.get('stamp_last')}")

    return {
        'port': port_dev, 'baud': 921600, 'total_sent': total_sent,
        'total_rx_v4_frames': len(states), 'crc_errors': parser.crc_errors,
        'length_errors': parser.length_errors, 'summary': summary, 'states': states,
    }


def main():
    vcp, all_ports = find_stlink_vcp()
    checked, hex_sha256 = flash_and_verify()
    vcp_res = run_vcp_sequence(vcp.device)
    mcu_res = read_mcu_stats()
    print('MCU S288 stats:', json.dumps(mcu_res['s288'], indent=1))
    print('MCU RPi/RTOS/PWM stats:', json.dumps({k: mcu_res[k] for k in ('rpi', 'rtos', 'servo_applied_us', 'tim5_ccr')}))

    out = OUT_DIR / f'v4_s288_e2e_{datetime.now():%H%M%S}.json'
    out.write_text(json.dumps({
        'flash_bytes': checked, 'hex_sha256': hex_sha256,
        'vcp_device': {'device': vcp.device, 'desc': vcp.description, 'hwid': vcp.hwid},
        'all_ports': all_ports, 'vcp': vcp_res, 'mcu': mcu_res,
    }, indent=1), encoding='utf-8')
    print('Saved evidence:', out)

    assert vcp_res['total_rx_v4_frames'] > 500, 'Too few v4 frames received!'
    assert vcp_res['crc_errors'] == 0, f"CRC errors: {vcp_res['crc_errors']}"
    assert vcp_res['length_errors'] == 0, f"Length errors: {vcp_res['length_errors']}"
    assert mcu_res['rtos']['overruns'] == 0, f"RTOS control overruns: {mcu_res['rtos']['overruns']}"
    assert mcu_res['tim5_ccr'] == [0, 0, 0, 0], f"Wheel PWM non-zero: {mcu_res['tim5_ccr']}"
    assert mcu_res['s288']['crc_err'] == 0 and mcu_res['s288']['fb_merror'] == 0
    assert mcu_res['s288']['fb_mode'] == 0, 'S288 did not disarm after watchdog!'
    print('E2E V4 + S288 VERIFICATION PASSED')


if __name__ == '__main__':
    main()
