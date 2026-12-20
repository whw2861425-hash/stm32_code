"""Reproduce the S288 'stuck/frozen' bug on current firmware and capture proof.

Phase A: On the currently frozen board (fault_latched=1, fb_temp=62C, fb_merror=0),
         send a new target_deg=170 and prove S288 stays completely stuck (fb_mode=0, servo_deg unchanged).
Phase B: Soft-reset STM32, then continuously command S288 (simulating Raspberry Pi control)
         while logging fb_temp / fb_tor / int_tor / fb_merror / fault_latched / fb_mode every 1 s
         until fault_latched flips 0 -> 1 (or max 150 s), proving the exact trigger.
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

S288_FMT = '<10IiI8fhh5B3xf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg target_deg fb_valid fb_mode boot_anchored armed fault_latched int_tor'
).split()


def load_syms():
    want = ('g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm', 'fault_latched', 'boot_homing')
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    return syms


def read_s288(t, syms):
    raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
    d = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
    d['servo_deg'] = round(d['servo_cdeg'] / 100.0, 2)
    d['fb_pos_deg'] = round(math.degrees(d['fb_pos']), 3)
    d['boot_homing'] = t.read8(syms['boot_homing'][0])
    d['req_target_deg'] = struct.unpack('<h', bytes(t.read_memory_block8(syms['req_target_deg'][0], 2)))[0]
    d['req_armed'] = t.read8(syms['req_armed'][0])
    return d


def set_target(t, syms, deg):
    t.write16(syms['req_target_deg'][0], int(deg) & 0xFFFF)
    t.write8(syms['req_disarm'][0], 0)
    t.write8(syms['req_armed'][0], 1)


def main():
    syms = load_syms()
    trace = []
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        # Phase A: verify currently latched board ignores new command
        before_a = read_s288(t, syms)
        set_target(t, syms, 170)
        time.sleep(1.5)
        after_a = read_s288(t, syms)
        print(f"PHASE_A (stuck check): before fault={before_a['fault_latched']} temp={before_a['fb_temp']}C "
              f"servo={before_a['servo_deg']} -> sent 170 -> after fault={after_a['fault_latched']} "
              f"armed={after_a['armed']} mode={after_a['fb_mode']} servo={after_a['servo_deg']}")

        # Phase B: reset and continuously operate to reproduce fault_latched 0 -> 1
        t.reset()
        time.sleep(2.5)
        targets = [150, 120, 180, 150]
        idx = 0
        t0 = time.monotonic()
        next_switch = t0 + 3.0
        reproduced = None
        while time.monotonic() - t0 < 120.0:
            now = time.monotonic()
            if now >= next_switch:
                idx = (idx + 1) % len(targets)
                set_target(t, syms, targets[idx])
                next_switch = now + 4.0
            st = read_s288(t, syms)
            pt = {
                't_s': round(now - t0, 2),
                'target_deg': st['target_deg'],
                'req_target_deg': st['req_target_deg'],
                'servo_deg': st['servo_deg'],
                'fb_temp': st['fb_temp'],
                'fb_sensor': st['fb_sensor'],
                'fb_vol': st['fb_vol'],
                'fb_tor': round(st['fb_tor'], 4),
                'int_tor': round(st['int_tor'], 4),
                'fb_merror': st['fb_merror'],
                'fb_mode': st['fb_mode'],
                'armed': st['armed'],
                'fault_latched': st['fault_latched'],
                'tx_count': st['tx_count'],
                'rx_ok': st['rx_ok'],
                'no_reply': st['no_reply'],
                'crc_err': st['crc_err'],
                'uart_err': st['uart_err'],
            }
            trace.append(pt)
            if len(trace) % 5 == 1 or pt['fault_latched'] or pt['fb_merror']:
                print(f"t={pt['t_s']:5.1f}s tgt={pt['target_deg']:3d} srv={pt['servo_deg']:+6.2f} "
                      f"T={pt['fb_temp']}C/{pt['fb_sensor']}C tor={pt['fb_tor']:+.4f} int={pt['int_tor']:+.4f} "
                      f"merr={pt['fb_merror']} mode={pt['fb_mode']} fault={pt['fault_latched']} "
                      f"rx={pt['rx_ok']}/{pt['tx_count']}")
            if pt['fault_latched']:
                reproduced = pt
                # Send another target to prove permanent lockout after trip
                set_target(t, syms, 130)
                time.sleep(2.0)
                post = read_s288(t, syms)
                print(f"LOCKED_PROOF: sent 130 after trip -> fault={post['fault_latched']} "
                      f"mode={post['fb_mode']} armed={post['armed']} srv={post['servo_deg']} T={post['fb_temp']}C")
                break
            time.sleep(1.0)
        # Disarm at end
        t.write8(syms['req_disarm'][0], 1)

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'phase_a_before': before_a,
        'phase_a_after_cmd170': after_a,
        'reproduced': reproduced,
        'trace': trace,
    }
    out = OUT_DIR / f"repro_freeze_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
