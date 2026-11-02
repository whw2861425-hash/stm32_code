"""Read the Raspberry Pi link state over SWD while the Pi is (or is not) sending.

Attaches without resetting, clears the timing fault a debugger halt latches,
then samples the UART/parser/RPiLink counters twice so the deltas show whether
frames arrive, whether they parse, and whether they are accepted. This does
not send anything to the board and does not touch the flash.
"""
from pathlib import Path
import json
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from link_diagnosis import classify_link

USART1 = 0x40011000
GPIOA = 0x58020000
PARSER_TOTAL = {'started_ms': 72, 'crc_errors': 76, 'length_errors': 80,
                'partial_timeouts': 84, 'frames': 88}
U32 = ('g_uart1_rx_bytes', 'g_uart1_rx_errors', 'g_uart1_rx_dropped',
       'g_uart1_rx_gap_epoch', 'g_rpi_accepted', 'g_rpi_rejected', 'g_rpi_unknown',
       'g_rpi_watchdog_trips', 'g_rpi_tx_frames', 'g_rpi_tx_dropped',
       'g_motor_stop_generation', 'g_test_state')


def symbols():
    with (ROOT / 'MDK-ARM/TB6612/TB6612.axf').open('rb') as handle:
        elf = ELFFile(handle)
        section = elf.get_section_by_name('.symtab')
        return {item.name: item['st_value'] for item in section.iter_symbols()
                if item['st_info']['type'] == 'STT_OBJECT'}


def u8(t, addr):
    return t.read_memory_block8(addr, 1)[0]


def sample(t, s, peripherals=True):
    row = {name: t.read32(s[name]) for name in U32 if name in s}
    row['g_rpi_online'] = u8(t, s['g_rpi_online'])
    row['g_rpi_mode'] = u8(t, s['g_rpi_mode'])
    row['g_rpi_last_seq'] = u8(t, s['g_rpi_last_seq'])
    if 'g_uart1_last_error' in s:
        row['g_uart1_last_error'] = t.read32(s['g_uart1_last_error'])
    if 'g_uart1_last_rx_byte' in s:
        row['g_uart1_last_rx_byte'] = u8(t, s['g_uart1_last_rx_byte'])
    for key, offset in PARSER_TOTAL.items():
        row['parser_' + key] = t.read32(s['g_rpi_parser'] + offset)
    if not peripherals:
        return row
    row['usart1_cr1'] = t.read32(USART1)
    row['usart1_isr'] = t.read32(USART1 + 0x1C)
    row['usart1_brr'] = t.read32(USART1 + 0x0C)
    row['usart1_cr3'] = t.read32(USART1 + 0x08)
    row['dma_cr'] = t.read32(0x40020030)
    row['dma_ndtr'] = t.read32(0x40020034)
    if 'rx_dma' in s:
        row['rx_dma_head'] = bytes(t.read_memory_block8(s['rx_dma'], 8)).hex(' ')
    moder = t.read32(GPIOA)
    afr1 = t.read32(GPIOA + 0x24)
    row['pa9_mode'] = (moder >> 18) & 3
    row['pa10_mode'] = (moder >> 20) & 3
    row['pa9_af'] = (afr1 >> 4) & 0xF
    row['pa10_af'] = (afr1 >> 8) & 0xF
    return row


def hex_vector():
    """First 8 flash bytes from the repo HEX: initial SP and reset handler."""
    for line in (ROOT / 'MDK-ARM/TB6612/TB6612.hex').read_text().split():
        if not line.startswith(':') or len(line) < 11:
            continue
        raw = bytes.fromhex(line[1:])
        if raw[3] != 0 or (raw[1] << 8 | raw[2]) != 0:
            continue
        return raw[4:12].hex(' ')
    return None


def main():
    session = ConnectHelper.session_with_chosen_probe(
        unique_id='005300515000000556305941', target_override='stm32h743xx',
        options={'connect_mode': 'attach', 'frequency': 200000,
                 'resume_on_disconnect': False, 'cache.enable_memory': False})
    if session is None:
        raise SystemExit('No probe')
    with session:
        t, s = session.target, symbols()
        t.write_memory_block8(s['g_motor_clear_request'], struct.pack('<I', 1))
        t.flush()
        t.resume()
        time.sleep(0.3)
        first = sample(t, s)
        first['flash_vector'] = bytes(t.read_memory_block8(0x08000000, 8)).hex(' ')
        first['hex_vector'] = hex_vector()
        time.sleep(3.0)
        second = sample(t, s, peripherals=False)
        t.resume()
    delta = {k: second[k] - first[k] for k in second
             if k in first and not k.startswith(('usart1_', 'dma_', 'pa9_', 'pa10_', 'rx_dma'))}
    print('first :', json.dumps(first))
    print('second:', json.dumps(second))
    print('delta :', json.dumps(delta))
    print()
    code, explanation = classify_link(delta)
    print(f'VERDICT [{code}]: {explanation}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
