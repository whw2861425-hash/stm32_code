"""Scratch: resolve struct layouts from DWARF and dump live UART/RTOS state (read-only)."""
from __future__ import annotations

import struct
import sys
from pathlib import Path

from pyocd.core.helpers import ConnectHelper
from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection

ROOT = Path(__file__).resolve().parent.parent
ELF = ROOT / 'MDK-ARM/TB6612/TB6612.axf'
PROBE = '005300515000000556305941'


def symbols(path: Path) -> dict[str, int]:
    with path.open('rb') as handle:
        file = ELFFile(handle)
        for section in file.iter_sections():
            if isinstance(section, SymbolTableSection):
                return {s.name: s['st_value'] for s in section.iter_symbols()
                        if s['st_info']['type'] == 'STT_OBJECT' and s['st_value']}
    return {}


def layouts(path: Path) -> dict[str, dict[str, int]]:
    """Map struct name -> {member: byte offset} plus size under key '__size'."""
    result: dict[str, dict[str, int]] = {}
    with path.open('rb') as handle:
        dwarfinfo = ELFFile(handle).get_dwarf_info()
        for cu in dwarfinfo.iter_CUs():
            for die in cu.iter_DIEs():
                if die.tag != 'DW_TAG_structure_type':
                    continue
                name = None
                size = None
                members: dict[str, int] = {}
                for child in die.iter_children():
                    if child.tag == 'DW_TAG_member':
                        attr = child.attributes.get('DW_AT_data_member_location')
                        if attr is None:
                            continue
                        offset = attr.value
                        if isinstance(offset, list):
                            try:
                                offset = offset[-1]
                            except Exception:
                                continue
                        if not isinstance(offset, int):
                            continue
                        members[child.attributes['DW_AT_name'].value.decode()] = offset
                    elif child.tag == 'DW_TAG_typedef':
                        pass
                for attr in die.iter_children():
                    if attr.tag == 'DW_TAG_structure_type':
                        pass
                attrs = die.attributes
                if 'DW_AT_name' in attrs:
                    name = attrs['DW_AT_name'].value.decode()
                if 'DW_AT_byte_size' in attrs:
                    size = attrs['DW_AT_byte_size'].value
                if name and members:
                    members['__size'] = size or 0
                    result.setdefault(name, members)
    return result


def main() -> int:
    syms = symbols(ELF)
    types = layouts(ELF)
    for name in ('UART_HandleTypeDef', 'DMA_HandleTypeDef', 'AppRtosStats'):
        if name in types:
            print(name, types[name])

    session = ConnectHelper.session_with_chosen_probe(
        blocking=False, unique_id=PROBE, target_override='stm32h743xx', frequency=200000)
    if session is None:
        print('no probe')
        return 2
    session.open()
    target = session.target

    def u32(addr: int) -> int:
        return struct.unpack('<I', bytes(target.read_memory_block8(addr, 4)))[0]

    huart1 = syms['huart1']
    uart_layout = types.get('UART_HandleTypeDef', {})
    print('huart1 @ %08x' % huart1)
    for member in ('gState', 'RxState', 'ErrorCode', 'RxXferSize', 'RxXferCount', 'hdmarx'):
        if member in uart_layout:
            print('  %s = %d (0x%x)' % (member, u32(huart1 + uart_layout[member]),
                                        u32(huart1 + uart_layout[member])))
    if 'hdmarx' in uart_layout:
        dma = u32(huart1 + uart_layout['hdmarx'])
        print('  hdmarx -> %08x' % dma)
        dma_layout = types.get('DMA_HandleTypeDef', {})
        for member in ('State', 'ErrorCode', 'Instance'):
            if member in dma_layout:
                print('    dma.%s = %d (0x%x)' % (member, u32(dma + dma_layout[member]),
                                                  u32(dma + dma_layout[member])))

    stats = syms.get('g_rtos_stats')
    stats_layout = types.get('AppRtosStats', {})
    if stats and stats_layout:
        print('g_rtos_stats @ %08x' % stats)
        for member, offset in sorted(stats_layout.items(), key=lambda item: item[1]):
            if member == '__size' or member.endswith('_max_cycles'):
                continue
            print('  %s = %d' % (member, u32(stats + offset)))
    session.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
