"""Read live board state without halting/resetting; test approved ST-Link UART with STOP only."""
from pathlib import Path
import json
import struct
import sys
import time
import argparse
sys.path.insert(0,str(Path(__file__).resolve().parent))
from autodebug_motor_test import ROOT, symbols, AutoDebugConfig
from serial.tools import list_ports
import serial
from pyocd.core.helpers import ConnectHelper

config=AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--serial-id',default=config.debugger.probe_id)
parser.add_argument('--output',default='tests/digital_servo_20261028/link_diagnostic.json')
args=parser.parse_args()
output=(ROOT/args.output).resolve()
assert output.is_relative_to(ROOT) and output.suffix=='.json' and not output.exists()
ports=[p for p in list_ports.comports() if p.serial_number==args.serial_id]
assert len(ports)==1,'Approved VCP identity is not connected'
names=symbols()
session=ConnectHelper.session_with_chosen_probe(unique_id=config.debugger.probe_id,
    target_override=config.debugger.target_override,
    options={'connect_mode':'attach','frequency':config.debugger.frequency_hz,
             'resume_on_disconnect':False,'cache.enable_memory':False})
assert session is not None
data={}
with session:
    target=session.target
    def capture():
        result={'cpu_halted':target.is_halted()}
        for name in ('uwTick','g_uart2_tx_frames','g_uart2_tx_bytes','g_uart2_tx_busy',
                     'g_uart2_tx_errors','g_uart2_tx_timeouts','g_uart2_rx_bytes','g_uart2_rx_errors',
                     'g_telemetry_frames','g_telemetry_dropped','g_telemetry_errors','g_vofa_invalid'):
            result[name]=target.read32(names[name])
        for name in ('g_telemetry_enabled','g_chassis_csv_enabled','g_uart2_tx_active'):
            result[name]=target.read8(names[name])
        for name in ('g_servo_request_us','g_servo_applied_us'):
            result[name]=list(struct.unpack('<3H',bytes(target.read_memory_block8(names[name],6))))
        result['rtos']=list(target.read_memory_block32(names['g_rtos_stats'],12))
        result['faults']={'cfsr':target.read32(0xe000ed28),'hfsr':target.read32(0xe000ed2c)}
        result['tim12']={n:target.read32(0x40001800+offset) for n,offset in [('cnt',0x24),('psc',0x28),('arr',0x2c),('ccr1',0x34),('ccr2',0x38)]}
        result['tim16_ccr1']=target.read32(0x40014434)
        result['gpiob_idr']=target.read32(0x58020410)
        result['gpiod']={n:target.read32(0x58020c00+offset) for n,offset in [('moder',0),('idr',0x10),('afrl',0x20)]}
        result['usart2']={n:target.read32(0x40004400+offset) for n,offset in [('cr1',0),('cr3',8),('brr',0x0c),('isr',0x1c)]}
        return result
    data['before']=capture()
    with serial.Serial(ports[0].device,115200,timeout=.1,write_timeout=.5) as port:
        port.write(b'$STOP*AF2E\r\n');port.flush()
        received=bytearray();end=time.monotonic()+1.0
        while time.monotonic()<end:received.extend(port.read(4096))
    data['after']=capture()
data['uart_bytes']=len(received)
data['runtime_device']={'device':ports[0].device,'description':ports[0].description,'serial_number':ports[0].serial_number}
data['operations']='Attach without reset/halt; read memory/registers; serial STOP only; no servo activation'
output.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
output.with_suffix('.bin').write_bytes(received)
print(json.dumps(data,ensure_ascii=False,indent=2))
