"""Check the approved DAPLink command path with STOP only; no reset/halt/motion."""
import json,sys,time,struct
from pathlib import Path
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'tools'))
from autodebug_motor_test import AutoDebugConfig,HardwareProbe,symbols
from autodebug_servo_test import select_serial_port
from serial.tools import list_ports
from motion_command import encode
import serial
cfg=AutoDebugConfig.load(str(root/'autodebug.config.yaml'));cfg.debugger.connect_mode='attach'
port=select_serial_port(list_ports.comports(),cfg.serial,True,'123456')
probe=HardwareProbe(cfg.debugger);s=symbols();data={}
try:
    assert probe.open();t=probe.target
    def read():
        d={name:t.read32(s[name]) for name in ('uwTick','g_uart2_rx_bytes','g_uart2_rx_errors','g_uart2_rx_gap_epoch',
              'g_uart2_rx_dropped','g_uart2_last_error','g_chassis_accepted','g_chassis_rejected','g_chassis_partial_timeouts')}
        d['cpu_halted']=t.is_halted();d['mode']=t.read32(s['g_motor_feedback']+396)
        d['faults']=t.read32(s['g_motor_feedback']+388);d['pwm']=[t.read16(s['g_motor_feedback']+96*i+88) for i in range(4)]
        d['limits']=[t.read16(s['control']+16*i+12) for i in range(4)]
        return d
    with serial.Serial(port.device,115200,timeout=.1,write_timeout=.5) as stream:
        time.sleep(.1);data['before']=read()
        for i in range(10):stream.write(encode(stop=True));stream.flush();time.sleep(.1)
        time.sleep(.2);data['after']=read()
        raw=stream.read(4096)
    data['sent_stop_frames']=10;data['sent_bytes']=len(encode(stop=True))*10
    data['received_telemetry_bytes']=len(raw)
finally:probe.close()
data['runtime_serial']={'device':port.device,'description':port.description,'serial_number':port.serial_number}
data['scope']='Only STOP transmitted; no movement, reset, halt or firmware changes'
Path(__file__).with_name('stop_link.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(data,ensure_ascii=False,indent=2))
