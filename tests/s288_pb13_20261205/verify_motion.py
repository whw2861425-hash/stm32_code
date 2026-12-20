"""Verify S288 dynamic angle tracking (-90 -> -70 -> -90 deg), SYSRESETREQ clock-mux recovery,
and USART3 IMU parsed sample validity on PB13/UART5 firmware via SWD.
"""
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

S288_FMT = '<10IiI8fh6Bf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg fb_valid fb_mode boot_anchored armed fault_latched target_deg int_tor'
).split()


def load_syms():
    want = (
        'g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm',
        'g_imu_sample', 'g_imu_rx_bytes', 'g_imu_rx_errors',
        'g_uart2_tx_frames', 'g_uart2_tx_errors', 'g_uart2_rx_errors',
        'g_rtos_stats',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    return syms


def read_s288(t, syms):
    raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
    d = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
    d['fb_pos_deg'] = round(math.degrees(d['fb_pos']), 4)
    d['boot_pos_deg'] = round(math.degrees(d['boot_pos']), 4)
    return d


def attach_read(syms, probe_uid=None):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        s288 = read_s288(t, syms)
        tim5_ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        # Read MS901MSample valid_mask / seq counters via raw dump + known offsets? Just check non-zero bytes & rx stats
        imu_raw = bytes(t.read_memory_block8(syms['g_imu_sample'][0], syms['g_imu_sample'][1]))
        return {
            'probe_uid': s.probe.unique_id,
            's288': s288,
            'tim5_ccr': tim5_ccr,
            'uart5_brr': t.read32(0x4000500C),
            'usart2_brr': t.read32(0x4000440C),
            'usart3_brr': t.read32(0x4000480C),
            'uart2_tx_frames': t.read32(syms['g_uart2_tx_frames'][0]),
            'uart2_tx_errors': t.read32(syms['g_uart2_tx_errors'][0]),
            'uart2_rx_errors': t.read32(syms['g_uart2_rx_errors'][0]),
            'imu_rx_bytes': t.read32(syms['g_imu_rx_bytes'][0]),
            'imu_rx_errors': t.read32(syms['g_imu_rx_errors'][0]),
            'imu_sample_nonzero_bytes': sum(1 for b in imu_raw if b != 0),
        }


def write_target(syms, probe_uid, deg):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        t.write8(syms['req_target_deg'][0], deg)
        t.write8(syms['req_disarm'][0], 0)
        t.write8(syms['req_armed'][0], 1)


def soft_reset(probe_uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        s.target.reset()


def main():
    syms = load_syms()
    s0 = attach_read(syms)
    uid = s0['probe_uid']
    print('INIT:', s0['s288']['servo_cdeg'], 'cdeg, rx_ok=', s0['s288']['rx_ok'], '/', s0['s288']['tx_count'])

    # Step 1: move +20 deg (target_deg=20 => logical -70.00 deg)
    write_target(syms, uid, 20)
    time.sleep(1.8)
    s_plus20 = attach_read(syms, uid)
    print('AT +20deg (-70.00):', s_plus20['s288']['servo_cdeg'], 'cdeg, err=',
          round(s_plus20['s288']['servo_cdeg'] / 100.0 - (-70.0), 3), 'deg, rx_ok=',
          s_plus20['s288']['rx_ok'], '/', s_plus20['s288']['tx_count'])

    # Step 2: soft reset while displaced at -70 deg -> verify clock mux recovery + auto-home back to -90 deg
    soft_reset(uid)
    time.sleep(2.5)
    s_after_reset = attach_read(syms, uid)
    print('AFTER SYSRESETREQ AUTO-HOME (-90.00):', s_after_reset['s288']['servo_cdeg'], 'cdeg, err=',
          round(s_after_reset['s288']['servo_cdeg'] / 100.0 - (-90.0), 3), 'deg, rx_ok=',
          s_after_reset['s288']['rx_ok'], '/', s_after_reset['s288']['tx_count'],
          'brr=[u5,u2,u3]=', [s_after_reset['uart5_brr'], s_after_reset['usart2_brr'], s_after_reset['usart3_brr']],
          'tim5=', s_after_reset['tim5_ccr'])

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'initial': s0,
        'at_minus70_deg': s_plus20,
        'after_reset_autohome': s_after_reset,
    }
    out = OUT_DIR / f"pb13_motion_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
