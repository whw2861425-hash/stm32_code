"""Flash TB6612.hex and verify S288 on UART5/PB13 plus USART2/USART3 coexistence over SWD.

Does not open any COM/VCP port; inspects hardware registers and RAM symbols via pyOCD.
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

S288_FMT = '<10IiI8fh6Bf'
S288_NAMES = (
    'tx_count rx_ok crc_err no_reply uart_err brr kernel_hz fb_time_ms fb_merror fb_mwarn '
    'fb_temp fb_sensor fb_vol fb_pos fb_expos fb_spd fb_tor boot_pos cmd_pos cmd_vel '
    'servo_cdeg fb_valid fb_mode boot_anchored armed fault_latched target_deg int_tor'
).split()


def load_syms():
    want = (
        'g_s288_status', 'g_rtos_stats', 'g_servo_applied_us',
        'g_telemetry_frames', 'g_telemetry_dropped', 'g_telemetry_errors',
        'g_uart2_tx_frames', 'g_uart2_tx_bytes', 'g_uart2_tx_errors', 'g_uart2_rx_errors',
        'g_rpi_tx_frames', 'g_rpi_tx_dropped',
        'g_imu_rx_bytes', 'g_imu_frames', 'g_imu_rx_errors',
        'req_target_deg', 'req_armed', 'req_disarm',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    assert syms['g_s288_status'][1] == struct.calcsize(S288_FMT), (
        f"S288Status size mismatch: ELF {syms['g_s288_status'][1]} vs {struct.calcsize(S288_FMT)}"
    )
    return syms


def flash_and_verify():
    hex_sha256 = hashlib.sha256(HEX.read_bytes()).hexdigest()
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='halt', options={'frequency': 4000000}
    ) as s:
        probe_uid = s.probe.unique_id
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
    return {'probe_uid': probe_uid, 'checked_bytes': checked, 'hex_sha256': hex_sha256}


def read_snapshot(syms, probe_uid):
    with ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        raw = bytes(t.read_memory_block8(syms['g_s288_status'][0], syms['g_s288_status'][1]))
        s288 = dict(zip(S288_NAMES, struct.unpack(S288_FMT, raw)))
        s288['fb_pos_deg'] = round(math.degrees(s288['fb_pos']), 4)
        s288['fb_expos_deg'] = round(math.degrees(s288['fb_expos']), 4)
        s288['boot_pos_deg'] = round(math.degrees(s288['boot_pos']), 4)
        s288['cmd_pos_deg'] = round(math.degrees(s288['cmd_pos']), 4)

        # Hardware registers
        gpiob_moder = t.read32(0x58020400)
        gpiob_otyper = t.read32(0x58020404)
        gpiob_ospeedr = t.read32(0x58020408)
        gpiob_pupdr = t.read32(0x5802040C)
        gpiob_idr = t.read32(0x58020410)
        gpiob_afrh = t.read32(0x58020424)
        regs = {
            'pb13_moder': (gpiob_moder >> 26) & 0x3,
            'pb13_otyper': (gpiob_otyper >> 13) & 0x1,
            'pb13_ospeedr': (gpiob_ospeedr >> 26) & 0x3,
            'pb13_pupdr': (gpiob_pupdr >> 26) & 0x3,
            'pb13_idr': (gpiob_idr >> 13) & 0x1,
            'pb13_af': (gpiob_afrh >> 20) & 0xF,
            'rcc_d2ccip2r_usart28sel': t.read32(0x58024454) & 0x7,
            'uart5_cr1': hex(t.read32(0x40005000)),
            'uart5_cr3': hex(t.read32(0x40005008)),
            'uart5_brr': t.read32(0x4000500C),
            'usart2_cr1': hex(t.read32(0x40004400)),
            'usart2_brr': t.read32(0x4000440C),
            'usart3_cr1': hex(t.read32(0x40004800)),
            'usart3_brr': t.read32(0x4000480C),
            'tim5_ccr': [t.read32(0x40000C34 + 4 * i) for i in range(4)],
        }

        rtos_vals = struct.unpack('<10I', bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 40)))
        rtos_names = (
            'sample_seq completed_seq overruns control_cycles control_max_cycles '
            'latency_max_cycles stk_ctrl stk_comm stk_svc core_hz'
        ).split()
        rtos = dict(zip(rtos_names, rtos_vals))
        rtos['control_max_us'] = round(rtos['control_max_cycles'] / 400.0, 3)
        rtos['latency_max_us'] = round(rtos['latency_max_cycles'] / 400.0, 3)

        servo_us = list(struct.unpack('<3H', bytes(t.read_memory_block8(syms['g_servo_applied_us'][0], 6))))
        u32_names = (
            'g_telemetry_frames', 'g_telemetry_dropped', 'g_telemetry_errors',
            'g_uart2_tx_frames', 'g_uart2_tx_bytes', 'g_uart2_tx_errors', 'g_uart2_rx_errors',
            'g_rpi_tx_frames', 'g_rpi_tx_dropped',
            'g_imu_rx_bytes', 'g_imu_frames', 'g_imu_rx_errors',
        )
        counters = {k: t.read32(syms[k][0]) for k in u32_names if k in syms}
        return {
            't': round(time.monotonic(), 3),
            's288': s288,
            'regs': regs,
            'rtos': rtos,
            'servo_applied_us': servo_us,
            'counters': counters,
        }


def main():
    syms = load_syms()
    flash_info = flash_and_verify()
    print('FLASH:', json.dumps(flash_info))

    # Allow boot auto-home to settle without any SWD interruption
    time.sleep(2.5)
    snap1 = read_snapshot(syms, flash_info['probe_uid'])
    time.sleep(2.0)
    snap2 = read_snapshot(syms, flash_info['probe_uid'])

    delta = {
        'dt_s': round(snap2['t'] - snap1['t'], 3),
        'tx_count': snap2['s288']['tx_count'] - snap1['s288']['tx_count'],
        'rx_ok': snap2['s288']['rx_ok'] - snap1['s288']['rx_ok'],
        'crc_err': snap2['s288']['crc_err'] - snap1['s288']['crc_err'],
        'no_reply': snap2['s288']['no_reply'] - snap1['s288']['no_reply'],
        'uart2_tx_frames': snap2['counters'].get('g_uart2_tx_frames', 0) - snap1['counters'].get('g_uart2_tx_frames', 0),
        'rpi_tx_frames': snap2['counters'].get('g_rpi_tx_frames', 0) - snap1['counters'].get('g_rpi_tx_frames', 0),
        'imu_rx_bytes': snap2['counters'].get('g_imu_rx_bytes', 0) - snap1['counters'].get('g_imu_rx_bytes', 0),
    }

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'flash': flash_info,
        'snap1': snap1,
        'snap2': snap2,
        'delta_2s': delta,
    }
    out = OUT_DIR / f"pb13_boot_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)
    print('REGS:', json.dumps(snap2['regs']))
    print('S288_2:', json.dumps(snap2['s288']))
    print('DELTA_2S:', json.dumps(delta))
    print('COUNTERS_2:', json.dumps(snap2['counters']))
    print('RTOS_2:', json.dumps(snap2['rtos']))
    print('SERVO_US:', snap2['servo_applied_us'])


if __name__ == '__main__':
    main()
