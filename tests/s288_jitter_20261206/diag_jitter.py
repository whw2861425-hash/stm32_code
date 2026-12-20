"""High-rate (20 Hz x 4 s) read-only SWD diagnostic capture for S288 jitter/oscillation."""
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


def main():
    want = (
        'g_s288_status', 'g_rpi_online', 'g_rpi_mode', 'g_rpi_accepted', 'g_rpi_rejected',
        'g_rpi_watchdog_trips', 'g_uart1_rx_bytes', 'g_uart1_rx_errors', 'g_servo_applied_us',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])

    pts = []
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        t0 = time.monotonic()
        for _ in range(80):
            raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
            d = dict(zip(NAMES, struct.unpack(FMT, raw)))
            pts.append({
                't': round(time.monotonic() - t0, 3),
                'pos_deg': round(math.degrees(d['fb_pos']), 4),
                'expos_deg': round(math.degrees(d['fb_expos']), 3),
                'cmd_deg': round(math.degrees(d['cmd_pos']), 4),
                'spd': round(d['fb_spd'], 4),
                'tor': round(d['fb_tor'], 4),
                'int_tor': round(d['int_tor'], 4),
                'tgt': d['target_deg'], 'mode': d['fb_mode'], 'armed': d['armed'],
                'fault': d['fault_latched'], 'reason': d['fault_reason'], 'T': d['fb_temp'],
                'rx': d['rx_ok'], 'tx': d['tx_count'], 'no_rep': d['no_reply'],
                'rpi_on': t.read8(syms['g_rpi_online'][0]),
                'rpi_acc': t.read32(syms['g_rpi_accepted'][0]),
                'rpi_rej': t.read32(syms['g_rpi_rejected'][0]),
                'rpi_wd': t.read32(syms['g_rpi_watchdog_trips'][0]),
                'u1_rx': t.read32(syms['g_uart1_rx_bytes'][0]),
                'u1_err': t.read32(syms['g_uart1_rx_errors'][0]),
            })
            time.sleep(0.05)

    pos = [p['pos_deg'] for p in pts]
    ex = [p['expos_deg'] for p in pts]
    tor = [p['tor'] for p in pts]
    summary = {
        'samples': len(pts),
        'pos_p2p_deg': round(max(pos) - min(pos), 4),
        'expos_p2p_deg': round(max(ex) - min(ex), 3),
        'tor_min_max': [min(tor), max(tor)],
        'modes': sorted(set(p['mode'] for p in pts)),
        'armeds': sorted(set(p['armed'] for p in pts)),
        'tgts': sorted(set(p['tgt'] for p in pts)),
        'first': pts[0],
        'last': pts[-1],
    }
    out = OUT_DIR / f"diag_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps({'summary': summary, 'pts': pts}, indent=2), encoding='utf-8')
    print('SAVED:', out)
    print('SUMMARY:', json.dumps(summary))
    for p in pts[::8]:
        print(f"t={p['t']:4.2f} tgt={p['tgt']} mode={p['mode']}/{p['armed']} pos={p['pos_deg']:.4f} "
              f"ex={p['expos_deg']:.3f} spd={p['spd']:+.4f} tor={p['tor']:+.4f} int={p['int_tor']:+.4f} "
              f"rpi={p['rpi_on']}/{p['rpi_acc']}/rej={p['rpi_rej']}/wd={p['rpi_wd']}")


if __name__ == '__main__':
    main()
