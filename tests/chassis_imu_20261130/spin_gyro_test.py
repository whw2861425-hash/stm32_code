"""In-place CCW/CW ground rotation & gyroscope drift test over ST-Link VCP + persistent SWD monitor.

Keeps a single SWD attach open (clearing the attach-induced sticky timing fault via
g_motor_clear_request=1, per tools/autodebug_ground_test.py), resets odometry cleanly via
g_chassis_pose_reset_request=1, and runs 2 symmetric cycles:
  0 -> +150 -> 0 -> -150 -> 0 deg (1200 deg total rotation, max cable swing +-150 deg)
with 1.5 s STOP dwell after each leg to measure post-stop drift, wheel vs fused yaw,
IMU flags, rejected_steps, quaternion heading, and magnetometer disturbance.
"""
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

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from rpi_link_drive import PROTO_NAV, PROTO_STOP, StateParser, motion_frame

AXF = ROOT / 'MDK-ARM' / 'TB6612' / 'TB6612.axf'
OUT_DIR = Path(__file__).resolve().parent


def find_stlink():
    cands = [
        p for p in list_ports.comports()
        if p.vid == 0x0483 or 'STLink' in (p.description or '') or 'ST-Link' in (p.description or '')
    ]
    if len(cands) != 1:
        raise RuntimeError(f'Expected 1 ST-Link VCP, got {[p.device for p in cands]}')
    return cands[0]


def load_syms():
    want = (
        'g_imu_online', 'g_imu_rx_bytes', 'g_imu_rx_dropped', 'g_imu_rx_errors',
        'g_imu_sample', 'g_ms901m_parser', 'g_odometry_feedback',
        'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_watchdog_trips',
        'g_rtos_stats', 'g_d24a_voltage_filtered_mv',
        'g_motor_clear_request', 'g_chassis_pose_reset_request', 'g_motor_feedback',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    return syms


def quat_to_heading_deg(q):
    """Exact same +X-up quaternion projection as fused_odometry.c (forward_ref=1, yaw_sign=+1)."""
    w, x, y, z = q
    norm2 = w * w + x * x + y * y + z * z
    if norm2 < 0.9 or norm2 > 1.1:
        return None, None
    k = 2.0 / norm2
    hx = k * (x * y - w * z)
    hy = 1.0 - k * (x * x + z * z)
    up_x = k * (x * z - w * y)
    return round(math.degrees(math.atan2(hy, hx)), 4), round(up_x, 4)


def snap_mcu(t, syms):
    raw_imu = bytes(t.read_memory_block8(syms['g_imu_sample'][0], syms['g_imu_sample'][1]))
    doubles = struct.unpack_from('<13d', raw_imu, 0)
    mags = struct.unpack_from('<4h', raw_imu, 104)
    bflags = struct.unpack_from('<3B', raw_imu, 148)

    raw_odom = bytes(t.read_memory_block8(syms['g_odometry_feedback'][0], syms['g_odometry_feedback'][1]))
    px, py, pyaw = struct.unpack_from('<3d', raw_odom, 0)
    ptime, pvalid = struct.unpack_from('<IB', raw_odom, 24)
    dist, wyaw, yrate, gbias, gyrate = struct.unpack_from('<5d', raw_odom, 32)
    imu_age, flags, rej_steps, gyro_age = struct.unpack_from('<4I', raw_odom, 72)

    # MotorSnapshot.faults is at end of g_motor_feedback; check offset via size (MotorSnapshot: 4*MotorFeedback + 4*u32)
    mf_addr, mf_sz = syms['g_motor_feedback']
    # Read last 24 bytes of MotorSnapshot: time_ms, faults, mode, ...
    mf_tail = struct.unpack_from('<4I', bytes(t.read_memory_block8(mf_addr + mf_sz - 16, 16)), 0)
    ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]

    q_hdg, up_x = quat_to_heading_deg(doubles[9:13])
    return {
        'x_mm': round(px * 1000.0, 2),
        'y_mm': round(py * 1000.0, 2),
        'yaw_deg': round(math.degrees(pyaw), 3),
        'wheel_yaw_deg': round(math.degrees(wyaw), 3),
        'imu_quat_hdg_deg': q_hdg,
        'up_x': up_x,
        'accel_g': [round(v, 3) for v in doubles[0:3]],
        'mag': list(mags[0:3]),
        'mag_norm': round(math.sqrt(sum(m * m for m in mags[0:3])), 1),
        'flags': flags,
        'rejected_steps': rej_steps,
        'gyro_bias_rad_s': round(gbias, 6),
        'imu_rx_errors': t.read32(syms['g_imu_rx_errors'][0]),
        'rpi_accepted': t.read32(syms['g_rpi_accepted'][0]),
        'rpi_rejected': t.read32(syms['g_rpi_rejected'][0]),
        'voltage_mv': t.read32(syms['g_d24a_voltage_filtered_mv'][0]),
        'tim5_ccr': ccr,
        'mf_tail': list(mf_tail),
        'valid_mask': bflags[0],
    }


def wrap_deg(d):
    while d > 180.0:
        d -= 360.0
    while d < -180.0:
        d += 360.0
    return d


def main():
    vcp = find_stlink()
    probe_uid = vcp.serial_number
    syms = load_syms()

    parser = StateParser()
    seq = 0
    t0 = time.monotonic()
    trace = []
    leg_summaries = []
    latest = None

    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        # Clear sticky SWD-attach timing fault & reset odometry cleanly via firmware mailboxes
        t.write32(syms['g_motor_clear_request'][0], 1)
        time.sleep(0.05)
        t.write32(syms['g_chassis_pose_reset_request'][0], 1)
        time.sleep(0.05)

        def pump_once(ser, mode, omega_mrad_s):
            nonlocal seq, latest
            ser.write(motion_frame(seq, mode, 0, 0, int(omega_mrad_s), 0, 0, 90))
            seq = (seq + 1) & 0xFF
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                for st in parser.feed(chunk, time.monotonic() - t0):
                    latest = st
                    trace.append({
                        't': round(st.t, 4), 'stamp_ms': st.stamp_ms,
                        'x_mm': st.x_mm, 'y_mm': st.y_mm, 'yaw_deg': round(st.yaw_cdeg / 100.0, 3),
                        'omega_mrad_s': st.omega_mrad_s, 'voltage_mv': st.voltage_mv,
                        'cmd_mode': mode, 'cmd_omega': int(omega_mrad_s),
                    })

        def hold_stop(ser, dur_s, label):
            start_idx = len(trace)
            deadline = time.monotonic() + dur_s
            next_tx = time.monotonic()
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_tx:
                    pump_once(ser, PROTO_STOP, 0)
                    next_tx += 0.020
                else:
                    time.sleep(0.002)
            seg = trace[start_idx:]
            snap = snap_mcu(t, syms)
            if seg:
                y0, y1 = seg[0]['yaw_deg'], seg[-1]['yaw_deg']
                t_rest = seg[0]['t'] + 0.25
                rest_seg = [r for r in seg if r['t'] >= t_rest]
                r0 = rest_seg[0]['yaw_deg'] if rest_seg else y0
                r1 = rest_seg[-1]['yaw_deg'] if rest_seg else y1
                drift = round(wrap_deg(r1 - r0), 3)
                rec = {
                    'leg': label, 'type': 'stop', 'frames': len(seg),
                    'yaw_start_deg': y0, 'yaw_rest_start_deg': r0, 'yaw_end_deg': r1,
                    'post_stop_drift_deg': drift, 'snap': snap,
                }
                leg_summaries.append(rec)
                print(
                    f'{label:18s} STOP  yaw:{y0:7.2f}->rest {r0:7.2f}->{r1:7.2f} (drift={drift:+6.3f}) '
                    f'wheel={snap["wheel_yaw_deg"]:7.2f} q_hdg={str(snap["imu_quat_hdg_deg"]):>8s} '
                    f'flags={snap["flags"]:4d} rej={snap["rejected_steps"]:3d} mag={snap["mag_norm"]:5.1f} '
                    f'up_x={snap["up_x"]}'
                )
            return snap

        def turn_to(ser, target_deg, label, max_omega=800, timeout_s=6.0):
            start_idx = len(trace)
            t_start = time.monotonic()
            next_tx = t_start
            reached = False
            while time.monotonic() - t_start < timeout_s:
                now = time.monotonic()
                if now >= next_tx:
                    cur_deg = (latest.yaw_cdeg / 100.0) if latest is not None else 0.0
                    err_deg = wrap_deg(target_deg - cur_deg)
                    if abs(err_deg) <= 1.5:
                        reached = True
                        pump_once(ser, PROTO_STOP, 0)
                        break
                    mag = min(max_omega, max(220, int(abs(err_deg) * 28.0)))
                    omega = mag if err_deg > 0 else -mag
                    pump_once(ser, PROTO_NAV, omega)
                    next_tx += 0.020
                else:
                    time.sleep(0.002)
            seg = trace[start_idx:]
            dur = round(time.monotonic() - t_start, 3)
            snap = snap_mcu(t, syms)
            if seg:
                y0, y1 = seg[0]['yaw_deg'], seg[-1]['yaw_deg']
                max_w = max(abs(r['omega_mrad_s']) for r in seg)
                rec = {
                    'leg': label, 'type': 'turn', 'target_deg': target_deg, 'reached': reached,
                    'dur_s': dur, 'frames': len(seg),
                    'yaw_start_deg': y0, 'yaw_end_deg': y1, 'max_meas_omega_mrad_s': max_w,
                    'snap': snap,
                }
                leg_summaries.append(rec)
                print(
                    f'{label:18s} TURN  tgt={target_deg:+6.1f} ok={str(reached):5s} {dur:4.2f}s '
                    f'yaw:{y0:7.2f}->{y1:7.2f} wheel={snap["wheel_yaw_deg"]:7.2f} '
                    f'max_w={max_w:4d} flags={snap["flags"]:4d} rej={snap["rejected_steps"]:3d} '
                    f'acc/rej={snap["rpi_accepted"]}/{snap["rpi_rejected"]}'
                )
            return snap

        with serial.Serial(vcp.device, 921600, timeout=0.01) as ser:
            ser.reset_input_buffer()
            try:
                s0 = hold_stop(ser, 1.5, 'init_dwell')
                if s0['voltage_mv'] < 9500:
                    raise RuntimeError(f'Low battery: {s0["voltage_mv"]} mV')

                # 2 symmetric cycles: 0 -> +150 -> 0 -> -150 -> 0 (1200 deg total rotation)
                targets = [
                    ('c1_ccw_+150', +150.0),
                    ('c1_ret_0a', 0.0),
                    ('c1_cw_-150', -150.0),
                    ('c1_ret_0b', 0.0),
                    ('c2_ccw_+150', +150.0),
                    ('c2_ret_0a', 0.0),
                    ('c2_cw_-150', -150.0),
                    ('c2_ret_0b', 0.0),
                ]
                for name, tgt in targets:
                    turn_to(ser, tgt, name)
                    hold_stop(ser, 1.5, f'{name}_stop')
            finally:
                for _ in range(30):
                    pump_once(ser, PROTO_STOP, 0)
                    time.sleep(0.020)

        final_snap = snap_mcu(t, syms)
        rtos = struct.unpack('<6I', bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 24)))
        final_snap['rtos'] = {
            'sample_seq': rtos[0], 'completed_seq': rtos[1], 'overruns': rtos[2],
            'ctrl_max_us': round(rtos[4] / 400.0, 3), 'lat_max_us': round(rtos[5] / 400.0, 3),
        }

    out_path = OUT_DIR / f'spin_gyro_{datetime.now():%H%M%S}.json'
    out_path.write_text(json.dumps({
        'vcp': vcp.device,
        'crc_errors': parser.crc_errors,
        'length_errors': parser.length_errors,
        'total_rx_frames': len(trace),
        'legs': leg_summaries,
        'final_snap': final_snap,
        'trace': trace,
    }, indent=1, ensure_ascii=False), encoding='utf-8')
    print('\nFinal snap:', json.dumps(final_snap, indent=2))
    print('Saved:', out_path)


if __name__ == '__main__':
    main()
