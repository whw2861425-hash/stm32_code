"""Read UART and GPIO configuration using actual ELF type offsets; no writes."""
from pathlib import Path
import json,sys
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'tools'))
from autodebug_motor_test import AutoDebugConfig,HardwareProbe,symbols
from elftools.elf.elffile import ELFFile
def underlying(die):
    while die.tag in ('DW_TAG_typedef','DW_TAG_const_type','DW_TAG_volatile_type'):
        die=die.get_DIE_from_attribute('DW_AT_type')
    return die
members={}
with (root/'MDK-ARM/TB6612/TB6612.axf').open('rb') as f:
    dwarf=ELFFile(f).get_dwarf_info()
    for cu in dwarf.iter_CUs():
        for die in cu.iter_DIEs():
            name=die.attributes.get('DW_AT_name')
            if die.tag=='DW_TAG_variable' and name and name.value==b'huart2' and 'DW_AT_type' in die.attributes:
                structure=underlying(die.get_DIE_from_attribute('DW_AT_type'))
                for member in structure.iter_children():
                    if member.tag=='DW_TAG_member' and 'DW_AT_data_member_location' in member.attributes:
                        key=member.attributes['DW_AT_name'].value.decode()
                        typ=underlying(member.get_DIE_from_attribute('DW_AT_type'))
                        if key in ('RxState','gState','ErrorCode','RxISR','RxXferCount','RxXferSize'):
                            size=typ.attributes['DW_AT_byte_size'].value if 'DW_AT_byte_size' in typ.attributes else 4
                            members[key]={'offset':member.attributes['DW_AT_data_member_location'].value,'size':size}
                if members:break
        if members:break
assert len(members)==6,members
cfg=AutoDebugConfig.load(str(root/'autodebug.config.yaml'));cfg.debugger.connect_mode='attach'
probe=HardwareProbe(cfg.debugger);s=symbols()
try:
    assert probe.open();t=probe.target
    values={key:int.from_bytes(bytes(t.read_memory_block8(s['huart2']+v['offset'],v['size'])),'little') for key,v in members.items()}
    registers={key:t.read32(0x40004400+offset) for key,offset in [('cr1',0),('cr3',8),('brr',0x0c),('isr',0x1c)]}
    moder=t.read32(0x58020c00);afrl=t.read32(0x58020c20)
    result={'handle':values,'elf_member_layout':members,'usart2':registers,
      'pd6_mode':(moder>>12)&3,'pd6_af':(afrl>>24)&15,'pd6_input':(t.read32(0x58020c10)>>6)&1,
      'usart2_nvic_enabled':bool(t.read32(0xe000e104)&(1<<6)),
      'cpu_halted':t.is_halted(),'rtos_overruns':t.read32(s['g_rtos_stats']+8),
      'cfsr':t.read32(0xe000ed28),'hfsr':t.read32(0xe000ed2c)}
finally:probe.close()
Path(__file__).with_name('uart_state.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
