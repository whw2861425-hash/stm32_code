"""Lifted-wheel diagnostic on current firmware using the AutoDebug probe/monitor.

Runs the existing firmware's bounded one-wheel-at-a-time +/-200 permille test.
No firmware edits, flash, reset or CPU halt. VCP requires prior approval.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct
import traceback
from autodebug_motor_test import ROOT,AutoDebugConfig,BinaryMonitor,HardwareProbe,MotorBench
from autodebug_servo_test import select_serial_port
from motion_command import encode

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--wheels-lifted',action='store_true',required=True)
    p.add_argument('--allow-vcp',action='store_true')
    p.add_argument('--vcp-serial')
    p.add_argument('--output',required=True)
    args=p.parse_args()
    output=(ROOT/args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix!='.json':p.error('Project-local JSON required')
    if any(output.with_suffix(ext).exists() for ext in ('.json','.csv','.bin','.result.json')):
        p.error('Existing evidence must not be overwritten')
    output.parent.mkdir(parents=True,exist_ok=True)
    cfg=AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    from serial.tools import list_ports
    port=select_serial_port(list_ports.comports(),cfg.serial,args.allow_vcp,
                            args.vcp_serial or cfg.debugger.probe_id)
    cfg.serial.port=port.device;cfg.debugger.connect_mode='attach'
    monitor,probe=BinaryMonitor(cfg.serial),HardwareProbe(cfg.debugger)
    result={'passed':False,'exit_code':1,'error':None,'final_state':None,
            'execution':'Attach without reset/halt/flash; existing firmware open-loop diagnostic',
            'conditions':'User confirmed all four wheels lifted and fixed',
            'device':{'description':port.description,'serial_number':port.serial_number,'runtime_port':port.device},
            'max_output_permille':200,'wheel_order':['A front-left','B rear-left','C rear-right','D front-right']}
    try:
        if not monitor.open():raise RuntimeError(monitor.open_error)
        monitor._ser.write(encode(stop=True));monitor._ser.flush()
        if not probe.open():raise RuntimeError('Probe attach failed; UART STOP sent')
        if probe.target.is_halted():raise RuntimeError('CPU halted; no wheel drive permitted')
        bench=MotorBench(probe,monitor,output)
        if probe.target.read8(bench.s['g_rpi_online']):raise RuntimeError('Pi control lease active')
        for name in ('g_servo_request_us','g_servo_applied_us'):
            if any(probe.target.read_memory_block8(bench.s[name],6)):raise RuntimeError('Servo is active')
        try:
            bench.run(diagnostic_only=True)
            result['passed']=True;result['exit_code']=0
        finally:
            t=probe.target;s=bench.s
            configs=[struct.unpack('<fffhb',bytes(t.read_memory_block8(s['control']+16*i,15))) for i in range(4)]
            result['final_state']={'cpu_halted':t.is_halted(),'rtos_overruns':t.read32(s['g_rtos_stats']+8),
                'cfsr':t.read32(0xe000ed28),'hfsr':t.read32(0xe000ed2c),
                'motor_mode':t.read32(s['g_motor_feedback']+396),'motor_faults':t.read32(s['g_motor_feedback']+388),
                'motor_pwm':[t.read16(s['g_motor_feedback']+96*i+88) for i in range(4)],
                'output_limits':[c[3] for c in configs],'encoder_signs':[c[4] for c in configs],
                'servo_us':list(struct.unpack('<3H',bytes(t.read_memory_block8(s['g_servo_applied_us'],6))))}
            state=result['final_state']
            assert state['output_limits']==[1000]*4 and state['motor_pwm']==[0]*4
            assert not any(state[k] for k in ('cpu_halted','rtos_overruns','cfsr','hfsr','motor_mode','motor_faults'))
    except BaseException as error:
        result['passed']=False;result['exit_code']=1;result['error']=str(error)
        traceback.print_exc()
    finally:
        if monitor._ser is not None:
            try:monitor._ser.write(encode(stop=True));monitor._ser.flush()
            except Exception:pass
        monitor.close();probe.close()
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with output.with_suffix('.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.writer(f);writer.writerow([f'I{i}' for i in range(41)]);writer.writerows(monitor.frames)
        output.with_suffix('.result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        files=[output,output.with_suffix('.result.json'),output.with_suffix('.bin'),output.with_suffix('.csv'),Path(__file__),ROOT/'MDK-ARM/TB6612/TB6612.hex']
        output.with_suffix('.sha256.json').write_text(json.dumps({str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files if f.exists()},indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False),flush=True)
    return result['exit_code']

if __name__=='__main__':raise SystemExit(main())
