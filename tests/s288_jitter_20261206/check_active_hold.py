"""50 Hz SWD capture of S288 active hold at current target (60 deg) and at 150 deg
to check whether jitter exists during active mode=1 (PID hunting) or only when mode=0 (disarmed).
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

FMT = '<10IiI8fhh6B2xf'
NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg target_deg fb_valid fb_mode boot_anchored armed fault_latched fault_reason int_tor'
).split()


def read_s288(t, syms):
    raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
    d = dict(zip(NAMES, struct.unpack(FMT, raw)))
    return {
        'pos_deg': round(math.degrees(d['fb_pos']), 4),
        'expos_deg': round(math.degrees(d['fb_expos']), 3),
        'cmd_deg': round(math.degrees(d['cmd_pos']), 4),
        'spd': round(d['fb_spd'], 4),
        'tor': round(d['fb_tor'], 4),
        'int_tor': round(d['int_tor'], 4),
        'tgt': d['target_deg'],
        'mode': d['fb_mode'],
        'armed': d['armed'],
        'T': d['fb_temp'],
        'no_rep': d['no_reply'],
    }


def main():
    want = ('g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm')
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])

    def sample_window(t, dur_s):
        pts = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < dur_s:
            p = read_s288(t, syms)
            p['t'] = round(time.monotonic() - t0, 3)
            pts.append(p)
            time.sleep(0.02)
        return pts

    def stats(pts):
        pos = [p['pos_deg'] for p in pts]
        ex = [p['expos_deg'] for p in pts]
        spd = [p['spd'] for p in pts]
        tor = [p['tor'] for p in pts]
        itor = [p['int_tor'] for p in pts]
        return {
            'n': len(pts),
            'pos_p2p_deg': round(max(pos) - min(pos), 4),
            'expos_p2p_deg': round(max(ex) - min(ex), 3),
            'spd_min_max': [min(spd), max(spd)],
            'tor_min_max': [min(tor), max(tor)],
            'int_tor_min_max': [min(itor), max(itor)],
            'no_rep_delta': pts[-1]['no_rep'] - pts[0]['no_rep'],
            'temp_end': pts[-1]['T'],
            'mode_set': sorted(set(p['mode'] for p in pts)),
        }

    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        # Arm at current target (60 deg) and observe 3 s hold
        t.write16(syms['req_target_deg'][0], 60)
        t.write8(syms['req_disarm'][0], 0)
        t.write8(syms['req_armed'][0], 1)
        time.sleep(1.0)
        hold60 = sample_window(t, 3.0)

        # Move to 150 deg and observe 3 s hold
        t.write16(syms['req_target_deg'][0], 150)
        time.sleep(2.2)
        hold150 = sample_window(t, 3.0)

    res = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'hold60_stats': stats(hold60),
        'hold150_stats': stats(hold150),
        'hold60': hold60,
        'hold150': hold150,
    }
    out = OUT_DIR / f"active_hold_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(res, indent=2), encoding='utf-8')
    print('SAVED:', out)
    print('HOLD60:', json.dumps(res['hold60_stats']))
    print('HOLD150:', json.dumps(res['hold150_stats']))


if __name__ == '__main__':
    main()
