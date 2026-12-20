"""Flash fixed S288 firmware and verify 120 s continuous operation (past the old 72.6 s freeze)
plus live fault-latch auto-recovery over SWD.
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

S288_FMT = '<10IiI8fhh6B2xf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg target_deg fb_valid fb_mode boot_anchored armed fault_latched fault_reason int_tor'
).split()


def load_syms():
    want = ('g_s288_status', 'req_target_deg', 'req_armed', 'req_disarm', 's288_fault', 'fault_latched')
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_s288_status'][1] == struct.calcsize(S288_FMT), (
        f"S288Status size mismatch: {syms['g_s288_status'][1]} vs {struct.calcsize(S288_FMT)}"
    )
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


def read_s288(t, syms):
    raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
    d = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
    d['servo_deg'] = round(d['servo_cdeg'] / 100.0, 2)
    d['fb_pos_deg'] = round(math.degrees(d['fb_pos']), 3)
    return d


def set_target(t, syms, deg):
    t.write16(syms['req_target_deg'][0], int(deg) & 0xFFFF)
    t.write8(syms['req_disarm'][0], 0)
    t.write8(syms['req_armed'][0], 1)


def main():
    syms = load_syms()
    flash_info = flash_and_verify()
    uid = flash_info['probe_uid']
    print('FLASH:', json.dumps(flash_info))

    trace = []
    recovery_test = {}
    with ConnectHelper.session_with_chosen_probe(
        unique_id=uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        time.sleep(2.5)
        targets = [150, 120, 180, 260, 150]
        idx = 0
        t0 = time.monotonic()
        next_switch = t0 + 3.0
        max_temp = -99
        any_fault = 0
        while time.monotonic() - t0 < 115.0:
            now = time.monotonic()
            if now >= next_switch:
                idx = (idx + 1) % len(targets)
                set_target(t, syms, targets[idx])
                next_switch = now + 4.0
            st = read_s288(t, syms)
            max_temp = max(max_temp, st['fb_temp'])
            if st['fault_latched']:
                any_fault += 1
            pt = {
                't_s': round(now - t0, 2),
                'target_deg': st['target_deg'],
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
                'fault_reason': st['fault_reason'],
                'tx_count': st['tx_count'],
                'rx_ok': st['rx_ok'],
                'no_reply': st['no_reply'],
                'crc_err': st['crc_err'],
                'uart_err': st['uart_err'],
            }
            trace.append(pt)
            if len(trace) % 10 == 1 or pt['fault_latched'] or pt['fb_merror']:
                print(f"t={pt['t_s']:5.1f}s tgt={pt['target_deg']:3d} srv={pt['servo_deg']:+6.2f} "
                      f"T={pt['fb_temp']}C/{pt['fb_sensor']}C tor={pt['fb_tor']:+.4f} "
                      f"merr={pt['fb_merror']} mode={pt['fb_mode']} fault={pt['fault_latched']}/{pt['fault_reason']} "
                      f"rx={pt['rx_ok']}/{pt['tx_count']}")
            time.sleep(1.0)

        # Inject a simulated fault latch (s288_fault.latched=1, reason=2) while healthy (<=75C)
        # and verify auto-recovery within ~1.0 s + live tracking of target 180 -> 150!
        set_target(t, syms, 150)
        time.sleep(2.5)
        pre_inj = read_s288(t, syms)
        t.write8(syms['s288_fault'][0], 1)      # latched = 1
        t.write8(syms['s288_fault'][0] + 1, 2)  # reason = OVERTEMP
        t.write8(syms['fault_latched'][0], 1)
        time.sleep(0.15)
        during_inj = read_s288(t, syms)
        set_target(t, syms, 180)
        time.sleep(2.5)
        after_rec = read_s288(t, syms)
        set_target(t, syms, 150)
        time.sleep(2.0)
        after_home = read_s288(t, syms)
        recovery_test = {
            'pre_temp': pre_inj['fb_temp'],
            'during_fault_latched': during_inj['fault_latched'],
            'during_fb_mode': during_inj['fb_mode'],
            'after_recovery_fault_latched': after_rec['fault_latched'],
            'after_recovery_fb_mode': after_rec['fb_mode'],
            'after_recovery_servo_deg': after_rec['servo_deg'],
            'after_return150_servo_deg': after_home['servo_deg'],
        }
        print('RECOVERY_TEST:', json.dumps(recovery_test))

        # Final disarm & verify TIM5 CCR == 0
        t.write8(syms['req_disarm'][0], 1)
        time.sleep(0.3)
        final_s288 = read_s288(t, syms)
        tim5_ccr = [t.read32(0x40000C34 + 4 * i) for i in range(4)]
        print(f"FINAL: max_temp={max_temp}C any_fault_samples={any_fault} "
              f"rx={final_s288['rx_ok']}/{final_s288['tx_count']} crc={final_s288['crc_err']} "
              f"uart_err={final_s288['uart_err']} tim5={tim5_ccr}")

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'flash': flash_info,
        'max_temp_c': max_temp,
        'any_fault_samples': any_fault,
        'recovery_test': recovery_test,
        'final_s288': final_s288,
        'tim5_ccr': tim5_ccr,
        'trace': trace,
    }
    out = OUT_DIR / f"verify_fix_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
