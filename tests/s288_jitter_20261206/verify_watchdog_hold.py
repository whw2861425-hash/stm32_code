"""Flash firmware and verify S288 holds firmly (mode=1, zero torque drop, <0.02 deg p2p)
across live 1 kHz RPiLink_WatchdogTick() timeouts at both 150 deg and 120 deg.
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

FMT = '<10IiI8fhh6B2xf'
NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg target_deg fb_valid fb_mode boot_anchored armed fault_latched fault_reason int_tor'
).split()


def load_syms():
    want = ('g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm',
            'g_rpi_online', 'g_rpi_watchdog_trips')
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_s288_status'][1] == struct.calcsize(FMT)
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


def read_pt(t, syms):
    raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
    d = dict(zip(NAMES, struct.unpack(FMT, raw)))
    return {
        'pos_deg': round(math.degrees(d['fb_pos']), 4),
        'servo_deg': round(d['servo_cdeg'] / 100.0, 2),
        'spd': round(d['fb_spd'], 4),
        'tor': round(d['fb_tor'], 4),
        'int_tor': round(d['int_tor'], 4),
        'tgt': d['target_deg'], 'mode': d['fb_mode'], 'armed': d['armed'],
        'fault': d['fault_latched'], 'T': d['fb_temp'],
        'rx': d['rx_ok'], 'tx': d['tx_count'], 'crc': d['crc_err'], 'uerr': d['uart_err'],
        'rpi_on': t.read8(syms['g_rpi_online'][0]),
        'rpi_wd': t.read32(syms['g_rpi_watchdog_trips'][0]),
    }


def trigger_wd_and_sample(t, syms, dur_s=2.0):
    wd_before = t.read32(syms['g_rpi_watchdog_trips'][0])
    # Mark g_rpi_online=1 with stale heartbeat_ms -> 1 kHz TIM6 ISR trips RPiLink_WatchdogTick immediately!
    t.write8(syms['g_rpi_online'][0], 1)
    pts = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < dur_s:
        p = read_pt(t, syms)
        p['t'] = round(time.monotonic() - t0, 3)
        pts.append(p)
        time.sleep(0.025)
    pos = [p['pos_deg'] for p in pts]
    return {
        'wd_before': wd_before,
        'wd_after': pts[-1]['rpi_wd'],
        'modes': sorted(set(p['mode'] for p in pts)),
        'armeds': sorted(set(p['armed'] for p in pts)),
        'pos_p2p_deg': round(max(pos) - min(pos), 4),
        'servo_deg_end': pts[-1]['servo_deg'],
        'tor_min_max': [min(p['tor'] for p in pts), max(p['tor'] for p in pts)],
        'int_tor_min_max': [min(p['int_tor'] for p in pts), max(p['int_tor'] for p in pts)],
        'temp_end': pts[-1]['T'],
        'rx_end': pts[-1]['rx'], 'tx_end': pts[-1]['tx'],
        'crc_err': pts[-1]['crc'], 'uart_err': pts[-1]['uerr'],
    }


def main():
    syms = load_syms()
    flash_info = flash_and_verify()
    uid = flash_info['probe_uid']
    print('FLASH:', json.dumps(flash_info))

    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        time.sleep(2.5)
        wd_at_150 = trigger_wd_and_sample(t, syms, dur_s=2.0)
        print('WD_AT_150:', json.dumps(wd_at_150))

        # Move to 120 (-30 deg), let settle, then fire watchdog again
        t.write16(syms['req_target_deg'][0], 120)
        t.write8(syms['req_disarm'][0], 0)
        t.write8(syms['req_armed'][0], 1)
        time.sleep(2.0)
        wd_at_120 = trigger_wd_and_sample(t, syms, dur_s=2.0)
        print('WD_AT_120:', json.dumps(wd_at_120))

        # Return to 150 (0 deg) and keep firmly held
        t.write16(syms['req_target_deg'][0], 150)
        time.sleep(2.0)
        end_pt = read_pt(t, syms)
        tim5 = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        print('END:', json.dumps(end_pt), 'TIM5:', tim5)

    out = OUT_DIR / f"verify_watchdog_hold_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps({
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'flash': flash_info,
        'wd_at_150': wd_at_150,
        'wd_at_120': wd_at_120,
        'end': end_pt,
        'tim5_ccr': tim5,
    }, indent=2), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
