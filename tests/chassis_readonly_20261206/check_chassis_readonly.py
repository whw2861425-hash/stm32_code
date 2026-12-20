"""Read-only SWD health check for the chassis (zero motor/servo writes, zero fault clears)."""
import json
import math
import struct
import time
from datetime import datetime
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

ROOT = Path(__file__).resolve().parents[2]
AXF = ROOT / 'MDK-ARM' / 'TB6612' / 'TB6612.axf'
OUT_DIR = Path(__file__).resolve().parent

MOTOR_FB_FMT = '<H2xiq18fhbb4x'
assert struct.calcsize(MOTOR_FB_FMT) == 96
ODOM_FMT = '<3dIB3x5d4I'
assert struct.calcsize(ODOM_FMT) == 88
IMU_SAMPLE_FMT = '<13d4h9I3B1x'
assert struct.calcsize(IMU_SAMPLE_FMT) == 152
S288_FMT = '<10IiI8fhh5B3xf'
assert struct.calcsize(S288_FMT) == 96


def load_syms():
    want = (
        'g_motor_feedback', 'g_odometry_feedback', 'g_imu_sample',
        'g_imu_rx_bytes', 'g_imu_rx_errors',
        'g_d24a_adc_raw', 'g_d24a_voltage_mv', 'g_d24a_voltage_filtered_mv',
        'g_d24a_voltage_samples', 'g_d24a_voltage_errors', 'g_d24a_voltage_valid',
        'g_servo_applied_us', 'g_s288_status',
        'g_rpi_online', 'g_rpi_mode', 'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_tx_frames',
        'g_rtos_stats',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_odometry_feedback'][1] == struct.calcsize(ODOM_FMT)
    assert syms['g_imu_sample'][1] == struct.calcsize(IMU_SAMPLE_FMT)
    assert syms['g_s288_status'][1] == struct.calcsize(S288_FMT)
    return syms


def decode_odom_flags(flags):
    names = [
        (1, 'IMU_USED'), (2, 'IMU_STALE'), (4, 'IMU_REJECTED'), (8, 'STATIONARY'),
        (16, 'REANCHORED'), (32, 'IMU_DISABLED'), (64, 'BIAS_READY'), (128, 'GYRO_VALID'),
        (256, 'ATTITUDE_QUAT'), (512, 'REF_GATED'), (1024, 'MAG_DISTURBED'),
        (2048, 'ACCEL_DYNAMIC'), (4096, 'WHEEL_YAW_DISAGREE'),
    ]
    return [n for bit, n in names if flags & bit]


def decode_motor_faults(faults):
    names = [(1, 'TIMEOUT'), (2, 'NO_FEEDBACK'), (4, 'TIMING')]
    return [n for bit, n in names if faults & bit]


def sample_once(syms, uid=None):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        probe_uid = s.probe.unique_id

        # Motor snapshot (400 bytes)
        mraw = bytes(t.read_memory_block8(syms['g_motor_feedback'][0], syms['g_motor_feedback'][1]))
        wheels = []
        for i, label in enumerate(('A_FR', 'B_FL', 'C_RL', 'D_RR')):
            vals = struct.unpack_from(MOTOR_FB_FMT, mraw, i * 96)
            wheels.append({
                'wheel': label,
                'raw_count': vals[0],
                'delta': vals[1],
                'total_count': vals[2],
                'target_rpm': round(vals[3], 3),
                'raw_rpm': round(vals[5], 3),
                'filtered_rpm': round(vals[6], 3),
                'pwm_permille': vals[21],
            })
        m_time_ms, m_faults, m_fault_ch = struct.unpack_from('<3I', mraw, 384)
        m_mode = mraw[396]
        motor = {
            'time_ms': m_time_ms,
            'mode': m_mode,
            'faults': m_faults,
            'fault_names': decode_motor_faults(m_faults),
            'fault_channels': m_fault_ch,
            'tim5_ccr': [t.read32(0x40000C34 + 4 * i) for i in range(4)],
            'wheels': wheels,
        }

        # Voltage
        voltage = {
            'adc_raw': t.read16(syms['g_d24a_adc_raw'][0]),
            'voltage_mv': t.read32(syms['g_d24a_voltage_mv'][0]),
            'filtered_mv': t.read32(syms['g_d24a_voltage_filtered_mv'][0]),
            'filtered_v': round(t.read32(syms['g_d24a_voltage_filtered_mv'][0]) / 1000.0, 3),
            'valid': t.read8(syms['g_d24a_voltage_valid'][0]),
            'samples': t.read32(syms['g_d24a_voltage_samples'][0]),
            'errors': t.read32(syms['g_d24a_voltage_errors'][0]),
        }

        # IMU sample
        iraw = bytes(t.read_memory_block8(syms['g_imu_sample'][0], syms['g_imu_sample'][1]))
        iv = struct.unpack(IMU_SAMPLE_FMT, iraw)
        imu = {
            'accel_g': [round(iv[0], 4), round(iv[1], 4), round(iv[2], 4)],
            'accel_norm_g': round(math.sqrt(iv[0]**2 + iv[1]**2 + iv[2]**2), 4),
            'gyro_deg_s': [round(math.degrees(iv[3]), 4), round(math.degrees(iv[4]), 4), round(math.degrees(iv[5]), 4)],
            'angle_deg': [round(math.degrees(iv[6]), 3), round(math.degrees(iv[7]), 3), round(math.degrees(iv[8]), 3)],
            'quat_wxyz': [round(iv[9], 5), round(iv[10], 5), round(iv[11], 5), round(iv[12], 5)],
            'mag_counts': [iv[13], iv[14], iv[15]],
            'mag_temp_c': round(iv[16] / 100.0, 2),
            'accel_ms': iv[17], 'gyro_ms': iv[18], 'angle_ms': iv[19],
            'gyro_seq': iv[20], 'angle_seq': iv[21], 'epoch': iv[22],
            'quat_ms': iv[23], 'quat_seq': iv[24], 'mag_ms': iv[25],
            'valid_mask': hex(iv[26]),
            'gyro_sat': iv[27], 'accel_sat': iv[28],
            'rx_bytes': t.read32(syms['g_imu_rx_bytes'][0]),
            'rx_errors': t.read32(syms['g_imu_rx_errors'][0]),
        }

        # Fused odometry
        oraw = bytes(t.read_memory_block8(syms['g_odometry_feedback'][0], syms['g_odometry_feedback'][1]))
        ov = struct.unpack(ODOM_FMT, oraw)
        odom = {
            'x_m': round(ov[0], 5), 'y_m': round(ov[1], 5),
            'yaw_deg': round(math.degrees(ov[2]), 4),
            'time_ms': ov[3], 'valid': ov[4],
            'distance_m': round(ov[5], 5),
            'wheel_yaw_deg': round(math.degrees(ov[6]), 4),
            'yaw_rate_deg_s': round(math.degrees(ov[7]), 4),
            'gyro_bias_deg_s': round(math.degrees(ov[8]), 4),
            'gyro_yaw_rate_deg_s': round(math.degrees(ov[9]), 4),
            'imu_age_ms': ov[10],
            'flags': ov[11], 'flag_names': decode_odom_flags(ov[11]),
            'rejected_steps': ov[12], 'gyro_age_ms': ov[13],
        }

        # DIP switches & PE8 electromagnet
        gpioe_moder = t.read32(0x58021000)
        gpioe_idr = t.read32(0x58021010)
        gpioe_odr = t.read32(0x58021014)
        dip = (
            (1 if gpioe_idr & (1 << 13) else 0) |
            (2 if gpioe_idr & (1 << 12) else 0) |
            (4 if gpioe_idr & (1 << 14) else 0) |
            (8 if gpioe_idr & (1 << 15) else 0)
        )
        gpio = {
            'dip_mask': f'0x{dip:x}',
            'pe8_mode': (gpioe_moder >> 16) & 0x3,
            'pe8_idr': (gpioe_idr >> 8) & 1,
            'pe8_odr': (gpioe_odr >> 8) & 1,
        }

        # S288 & PWM servos & RPi link
        sraw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
        sv = struct.unpack(S288_FMT, sraw)
        s288 = {
            'tx_count': sv[0], 'rx_ok': sv[1], 'crc_err': sv[2], 'uart_err': sv[4],
            'fb_merror': sv[8], 'fb_temp': sv[10], 'fb_sensor': sv[11], 'fb_vol': sv[12],
            'servo_deg': round(sv[20] / 100.0, 2), 'target_deg': sv[21],
            'fb_mode': sv[23], 'armed': sv[25], 'fault_latched': sv[26],
        }
        servo_us = list(struct.unpack('<3H', bytes(t.read_memory_block8(syms['g_servo_applied_us'][0], 6))))
        rpi = {
            'online': t.read8(syms['g_rpi_online'][0]),
            'mode': t.read8(syms['g_rpi_mode'][0]),
            'accepted': t.read32(syms['g_rpi_accepted'][0]),
            'rejected': t.read32(syms['g_rpi_rejected'][0]),
            'tx_frames': t.read32(syms['g_rpi_tx_frames'][0]),
        }
        rtos_vals = struct.unpack('<10I', bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 40)))
        rtos = {
            'sample_seq': rtos_vals[0], 'completed_seq': rtos_vals[1], 'overruns': rtos_vals[2],
            'control_max_us': round(rtos_vals[4] / 400.0, 3),
            'latency_max_us': round(rtos_vals[5] / 400.0, 3),
            'stk_free_words': {'ctrl': rtos_vals[6], 'comm': rtos_vals[7], 'svc': rtos_vals[8]},
        }
        return {
            'probe_uid': probe_uid,
            'motor': motor, 'voltage': voltage, 'imu': imu, 'odom': odom,
            'gpio': gpio, 's288': s288, 'servo_applied_us': servo_us,
            'rpi': rpi, 'rtos': rtos,
        }


def main():
    syms = load_syms()
    s1 = sample_once(syms)
    time.sleep(2.0)
    s2 = sample_once(syms, s1['probe_uid'])
    delta = {
        'voltage_samples': s2['voltage']['samples'] - s1['voltage']['samples'],
        'imu_rx_bytes': s2['imu']['rx_bytes'] - s1['imu']['rx_bytes'],
        'imu_gyro_seq': s2['imu']['gyro_seq'] - s1['imu']['gyro_seq'],
        'imu_angle_seq': s2['imu']['angle_seq'] - s1['imu']['angle_seq'],
        'imu_quat_seq': s2['imu']['quat_seq'] - s1['imu']['quat_seq'],
        'yaw_drift_deg': round(s2['odom']['yaw_deg'] - s1['odom']['yaw_deg'], 4),
        's288_rx_ok': s2['s288']['rx_ok'] - s1['s288']['rx_ok'],
        'rpi_tx_frames': s2['rpi']['tx_frames'] - s1['rpi']['tx_frames'],
        'encoder_deltas': [
            s2['motor']['wheels'][i]['total_count'] - s1['motor']['wheels'][i]['total_count']
            for i in range(4)
        ],
    }
    report = {'timestamp': datetime.now().isoformat(timespec='seconds'), 'snap1': s1, 'snap2': s2, 'delta_2s': delta}
    out = OUT_DIR / f"readonly_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)
    print('VOLTAGE:', json.dumps(s2['voltage']))
    print('MOTOR:', json.dumps(s2['motor']))
    print('IMU:', json.dumps(s2['imu']))
    print('ODOM:', json.dumps(s2['odom']))
    print('GPIO:', json.dumps(s2['gpio']))
    print('S288:', json.dumps(s2['s288']))
    print('SERVO_US:', s2['servo_applied_us'])
    print('RPI:', json.dumps(s2['rpi']))
    print('RTOS:', json.dumps(s2['rtos']))
    print('DELTA_2S:', json.dumps(delta))


if __name__ == '__main__':
    main()
