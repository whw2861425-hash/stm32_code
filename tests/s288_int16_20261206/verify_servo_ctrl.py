"""Flash 2026-12-06 int16 gimbal_deg (0..300, 150=reset) firmware and verify S288 control over SWD.

Tests:
1. Flash MDK-ARM/TB6612/TB6612.hex and byte-verify against TB6612.axf.
2. Boot auto-home to 150 deg (servo_cdeg ~= 0, fb_pos ~= S288_HOME_RAD).
3. Multi-point tracking: 120 (-30 deg) -> 180 (+30 deg) -> 260 (+110 deg, proves int16 > 255) -> 150 (0 deg).
4. SYSRESETREQ from displaced 170 deg (+20 deg) -> verify clock mux recovery & auto-home back to 150 deg (0 deg).
5. Disarm check (req_disarm=1 -> fb_mode=0, int_tor=0) so servo cools down safely after test.
"""
import hashlib
import json
import math
import struct
import time
from datetime import datetime
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / 'MDK-ARM' / 'TB6612'
AXF = BUILD / 'TB6612.axf'
HEX = BUILD / 'TB6612.hex'
OUT_DIR = Path(__file__).resolve().parent

# S288Status: 10*u32, i32, u32, 8*f, i16, i16, 5*u8, 3*pad, f = 96 bytes
S288_FMT = '<10IiI8fhh5B3xf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg target_deg fb_valid fb_mode boot_anchored armed fault_latched int_tor'
).split()


def load_syms():
    want = (
        'g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm',
        'g_servo_applied_us', 'g_rtos_stats',
        'g_uart2_tx_frames', 'g_uart2_tx_errors', 'g_imu_rx_bytes',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_s288_status'][1] == struct.calcsize(S288_FMT), (
        f"S288Status size mismatch: ELF {syms['g_s288_status'][1]} vs {struct.calcsize(S288_FMT)}"
    )
    assert syms['req_target_deg'][1] == 2, f"req_target_deg size={syms['req_target_deg'][1]}, expected 2 (int16)"
    return syms


def flash_and_verify():
    hex_sha256 = hashlib.sha256(HEX.read_bytes()).hexdigest()
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='halt', options={'frequency': 4000000}
    ) as s:
        uid = s.probe.unique_id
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
    return {'probe_uid': uid, 'checked_bytes': checked, 'hex_sha256': hex_sha256}


def read_state(syms, uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
        s288 = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
        s288['fb_pos_deg'] = round(math.degrees(s288['fb_pos']), 4)
        s288['boot_pos_deg'] = round(math.degrees(s288['boot_pos']), 4)
        s288['cmd_pos_deg'] = round(math.degrees(s288['cmd_pos']), 4)
        s288['servo_deg'] = round(s288['servo_cdeg'] / 100.0, 2)
        servo_us = list(struct.unpack('<3H', bytes(t.read_memory_block8(syms['g_servo_applied_us'][0], 6))))
        tim5_ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        brr = {
            'uart5': t.read32(0x4000500C),
            'usart2': t.read32(0x4000440C),
            'usart3': t.read32(0x4000480C),
        }
        return {
            's288': s288,
            'servo_applied_us': servo_us,
            'tim5_ccr': tim5_ccr,
            'brr': brr,
            'uart2_tx_frames': t.read32(syms['g_uart2_tx_frames'][0]),
            'uart2_tx_errors': t.read32(syms['g_uart2_tx_errors'][0]),
            'imu_rx_bytes': t.read32(syms['g_imu_rx_bytes'][0]),
        }


def set_target(syms, uid, deg):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        t.write16(syms['req_target_deg'][0], int(deg) & 0xFFFF)
        t.write8(syms['req_disarm'][0], 0)
        t.write8(syms['req_armed'][0], 1)


def disarm(syms, uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        s.target.write8(syms['req_disarm'][0], 1)


def soft_reset(uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        s.target.reset()


def main():
    syms = load_syms()
    flash_info = flash_and_verify()
    uid = flash_info['probe_uid']
    print('FLASH:', json.dumps(flash_info))

    phases = {}
    time.sleep(2.5)
    phases['boot_home_150'] = read_state(syms, uid)
    b = phases['boot_home_150']['s288']
    print(f"BOOT_HOME(150->0.00): target={b['target_deg']} servo={b['servo_deg']:+.2f} deg "
          f"rx={b['rx_ok']}/{b['tx_count']} temp={b['fb_temp']}C fault={b['fault_latched']} merror={b['fb_merror']}")

    # Sequence: 120 (-30 deg), 180 (+30 deg), 260 (+110 deg, >255 int16 check), 150 (0 deg)
    steps = [
        ('cmd_120', 120, -30.0, 2.0),
        ('cmd_180', 180, +30.0, 2.2),
        ('cmd_260', 260, +110.0, 2.8),
        ('cmd_150', 150, 0.0, 2.8),
    ]
    for name, deg, expect_deg, wait_s in steps:
        set_target(syms, uid, deg)
        time.sleep(wait_s)
        st = read_state(syms, uid)
        phases[name] = st
        s = st['s288']
        err = round(s['servo_deg'] - expect_deg, 3)
        print(f"{name}({deg}->{expect_deg:+.2f}): target={s['target_deg']} servo={s['servo_deg']:+.2f} "
              f"err={err:+.3f} deg rx={s['rx_ok']}/{s['tx_count']} temp={s['fb_temp']}C "
              f"merror={s['fb_merror']} fault={s['fault_latched']}")
        if s['fb_merror'] != 0 or s['fault_latched'] != 0:
            break

    # Displace to 170 (+20 deg), then SYSRESETREQ and confirm auto-home back to 150 (0.00 deg)
    set_target(syms, uid, 170)
    time.sleep(1.5)
    phases['pre_reset_170'] = read_state(syms, uid)
    soft_reset(uid)
    time.sleep(2.5)
    phases['post_reset_home_150'] = read_state(syms, uid)
    r = phases['post_reset_home_150']['s288']
    print(f"POST_RESET_HOME(150->0.00): target={r['target_deg']} servo={r['servo_deg']:+.2f} deg "
          f"rx={r['rx_ok']}/{r['tx_count']} brr={phases['post_reset_home_150']['brr']} "
          f"tim5={phases['post_reset_home_150']['tim5_ccr']}")

    # Disarm at end so servo rests without heating
    disarm(syms, uid)
    time.sleep(0.3)
    phases['final_disarm'] = read_state(syms, uid)
    d = phases['final_disarm']['s288']
    print(f"FINAL_DISARM: armed={d['armed']} fb_mode={d['fb_mode']} int_tor={d['int_tor']:.5f} "
          f"temp={d['fb_temp']}C tim5={phases['final_disarm']['tim5_ccr']}")

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'flash': flash_info,
        'phases': phases,
    }
    out = OUT_DIR / f"servo_ctrl_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
