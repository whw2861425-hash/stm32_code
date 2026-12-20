"""Flash updated chassis geometry firmware, verify Flash byte-for-byte, and run a zero-motion
static pre-check on IMU (USART3 @ 96MHz PLL2Q), D24A voltage, VCP v4 telemetry, and S288.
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
from rpi_link_drive import StateParser

BUILD = ROOT / 'MDK-ARM' / 'TB6612'
AXF = BUILD / 'TB6612.axf'
HEX = BUILD / 'TB6612.hex'
OUT_DIR = Path(__file__).resolve().parent


def find_ports():
    ports = list(list_ports.comports())
    info = [
        {'device': p.device, 'desc': p.description, 'hwid': p.hwid,
         'vid': p.vid, 'pid': p.pid, 'sn': p.serial_number}
        for p in ports
    ]
    stlinks = [p for p in ports if p.vid == 0x0483 or 'STLink' in (p.description or '') or 'ST-Link' in (p.description or '')]
    return info, stlinks


def load_syms():
    want = (
        'g_imu_online', 'g_imu_rx_bytes', 'g_imu_rx_dropped', 'g_imu_rx_errors',
        'g_imu_queries', 'g_imu_tx_errors', 'g_imu_sample_age_ms', 'g_imu_detected_baud',
        'g_imu_sample', 'g_ms901m_parser', 'g_odometry_feedback',
        'g_d24a_voltage_filtered_mv', 'g_d24a_voltage_valid',
        'g_s288_status', 'g_rtos_stats',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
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
    return checked, hex_sha256


def read_vcp_passive(port_dev, dur_s=2.5):
    parser = StateParser()
    states = []
    t0 = time.monotonic()
    with serial.Serial(port_dev, 921600, timeout=0.02) as ser:
        ser.reset_input_buffer()
        while time.monotonic() - t0 < dur_s:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                for st in parser.feed(chunk, time.monotonic() - t0):
                    states.append(st)
    if not states:
        return {'rx_frames': 0, 'crc_errors': parser.crc_errors, 'length_errors': parser.length_errors}
    return {
        'rx_frames': len(states),
        'crc_errors': parser.crc_errors,
        'length_errors': parser.length_errors,
        'first_yaw_deg': round(states[0].yaw_cdeg / 100.0, 3),
        'last_yaw_deg': round(states[-1].yaw_cdeg / 100.0, 3),
        'last_voltage_mv': states[-1].voltage_mv,
        'last_servo_cdeg': states[-1].servo_cdeg,
        'last_stamp_ms': states[-1].stamp_ms,
    }


def read_static_mcu(syms, probe_uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        # MS901MSample: 3d accel, 3d gyro, 3d angle, 4d quat (13*8=104), 4h mag+temp (8),
        # 9I timestamps/seqs (36), 3B flags (3) + padding
        raw_imu = bytes(t.read_memory_block8(syms['g_imu_sample'][0], syms['g_imu_sample'][1]))
        doubles = struct.unpack_from('<13d', raw_imu, 0)
        mags = struct.unpack_from('<4h', raw_imu, 104)
        u32s = struct.unpack_from('<9I', raw_imu, 112)
        bflags = struct.unpack_from('<3B', raw_imu, 148)

        # MS901MParser tail after MS901MSample
        raw_parser = bytes(t.read_memory_block8(syms['g_ms901m_parser'][0], syms['g_ms901m_parser'][1]))
        samp_sz = syms['g_imu_sample'][1]
        p_used, p_rvalid, p_grange, p_arange = struct.unpack_from('<4B', raw_parser, samp_sz + 33)
        p_off = (samp_sz + 37 + 3) & ~3
        p_started, p_packets, p_csum, p_unk, p_to, p_len = struct.unpack_from('<6I', raw_parser, p_off)

        # OdometryFeedback: ChassisPose(3d, I, B + 3pad = 32), 5d (40), 4I (16)
        raw_odom = bytes(t.read_memory_block8(syms['g_odometry_feedback'][0], syms['g_odometry_feedback'][1]))
        px, py, pyaw = struct.unpack_from('<3d', raw_odom, 0)
        ptime, pvalid = struct.unpack_from('<IB', raw_odom, 24)
        dist, wyaw, yrate, gbias, gyrate = struct.unpack_from('<5d', raw_odom, 32)
        imu_age, flags, rej_steps, gyro_age = struct.unpack_from('<4I', raw_odom, 72)

        # USART3 BRR check
        u3_brr = t.read32(0x4000480C)
        ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]

        return {
            'usart3_brr': u3_brr,
            'imu_online': t.read8(syms['g_imu_online'][0]),
            'imu_rx_bytes': t.read32(syms['g_imu_rx_bytes'][0]),
            'imu_rx_dropped': t.read32(syms['g_imu_rx_dropped'][0]),
            'imu_rx_errors': t.read32(syms['g_imu_rx_errors'][0]),
            'imu_queries': t.read32(syms['g_imu_queries'][0]),
            'imu_tx_errors': t.read32(syms['g_imu_tx_errors'][0]),
            'imu_sample_age_ms': t.read32(syms['g_imu_sample_age_ms'][0]),
            'imu_detected_baud': t.read32(syms['g_imu_detected_baud'][0]),
            'parser': {
                'ranges_valid': p_rvalid, 'gyro_range': p_grange, 'accel_range': p_arange,
                'packets': p_packets, 'checksum_errors': p_csum, 'unknown_packets': p_unk,
                'timeouts': p_to, 'length_errors': p_len,
            },
            'sample': {
                'accel_g': [round(x, 4) for x in doubles[0:3]],
                'gyro_rad_s': [round(x, 5) for x in doubles[3:6]],
                'angle_deg': [round(math.degrees(x), 3) for x in doubles[6:9]],
                'quat': [round(x, 4) for x in doubles[9:13]],
                'mag': list(mags[0:3]),
                'valid_mask': bflags[0],
                'gyro_sat': bflags[1], 'accel_sat': bflags[2],
                'gyro_seq': u32s[3], 'angle_seq': u32s[4], 'epoch': u32s[5],
            },
            'odom': {
                'x_m': round(px, 5), 'y_m': round(py, 5), 'yaw_deg': round(math.degrees(pyaw), 4),
                'valid': pvalid, 'imu_age_ms': imu_age, 'gyro_age_ms': gyro_age,
                'flags': flags, 'rejected_steps': rej_steps,
                'gyro_bias_rad_s': round(gbias, 6), 'gyro_yaw_rate_rad_s': round(gyrate, 6),
            },
            'voltage_mv': t.read32(syms['g_d24a_voltage_filtered_mv'][0]),
            'voltage_valid': t.read8(syms['g_d24a_voltage_valid'][0]),
            'tim5_ccr': ccr,
        }


def main():
    all_ports, stlinks = find_ports()
    print('Ports:', json.dumps(all_ports, ensure_ascii=False))
    if len(stlinks) != 1:
        raise RuntimeError(f'Expected 1 ST-Link VCP, got {len(stlinks)}')
    vcp = stlinks[0]
    probe_uid = vcp.serial_number

    checked, hex_sha = flash_and_verify(probe_uid)
    print(f'Flashed & verified {checked} bytes (HEX SHA256={hex_sha})')

    # Wait 2.5s stationary so IMU learns stationary bias (>=1s dwell) and collect passive VCP frames
    vcp_stat = read_vcp_passive(vcp.device, dur_s=2.5)
    syms = load_syms()
    mcu = read_static_mcu(syms, probe_uid)
    out_data = {
        'flash_bytes': checked, 'hex_sha256': hex_sha,
        'vcp_device': vcp.device, 'vcp_passive': vcp_stat, 'mcu': mcu,
    }
    print(json.dumps(out_data, indent=2, ensure_ascii=False))
    out_path = OUT_DIR / f'precheck_{datetime.now():%H%M%S}.json'
    out_path.write_text(json.dumps(out_data, indent=2, ensure_ascii=False), encoding='utf-8')
    print('Saved:', out_path)


if __name__ == '__main__':
    main()
