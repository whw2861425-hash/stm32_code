"""Read parked state/configuration after the aborted ground test; no reset/halt/write."""
from pathlib import Path
import json
import struct
import sys
import time
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'tools'))
from autodebug_motor_test import AutoDebugConfig,HardwareProbe,symbols

cfg=AutoDebugConfig.load(str(root/'autodebug.config.yaml'))
cfg.debugger.connect_mode='attach'
probe=HardwareProbe(cfg.debugger);names=symbols()
try:
    assert probe.open()
    t=probe.target
    def snapshot():
        configs=[]
        for ch in range(4):
            raw=bytes(t.read_memory_block8(names['control']+16*ch,16))
            kp,ki,slew,limit,sign=struct.unpack('<fffhb',raw[:15])
            configs.append({'kp':kp,'ki_per_10ms':ki,'slew_rpm_s':slew,'limit_permille':limit,'encoder_sign':sign})
        # Existing MotorFeedback ABI: 96 bytes per wheel, pwm at +88;
        # status follows motor[4] at +384. Reads are sequential while parked.
        fb=names['g_motor_feedback']
        result={'cpu_halted':t.is_halted(),'tick_ms':t.read32(names['uwTick']),
          'motor_targets':list(struct.unpack('<4f',bytes(t.read_memory_block8(names['g_motor_target_rpm'],16)))),
          'motor_pwm':[t.read16(fb+96*ch+88) for ch in range(4)],
          'motor_faults':t.read32(fb+388),'motor_mode':t.read32(fb+396),
          'configs':configs,'rtos_overruns':t.read32(names['g_rtos_stats']+8),
          'cfsr':t.read32(0xe000ed28),'hfsr':t.read32(0xe000ed2c),
          'voltage_mv':t.read32(names['g_d24a_voltage_filtered_mv']),
          'voltage_valid':t.read8(names['g_d24a_voltage_valid']),
          'servo_us':list(struct.unpack('<3H',bytes(t.read_memory_block8(names['g_servo_applied_us'],6))))}
        return result
    samples=[snapshot()]
    for _ in range(5):
        time.sleep(1)
        samples.append(snapshot())
    before=samples[0];after=samples[-1]
finally:
    probe.close()
data={'before':before,'after':after,'samples':samples,'scope':'Passive sequential read while parked; no reset/halt/register writes'}
output=Path(__file__).with_name('power_track.json')
output.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
assert after['tick_ms']>before['tick_ms'] and not after['cpu_halted']
assert not any(after[k] for k in ('motor_faults','motor_mode','rtos_overruns','cfsr','hfsr'))
assert after['motor_targets']==[0]*4 and after['motor_pwm']==[0]*4 and after['servo_us']==[0]*3
assert [c['limit_permille'] for c in after['configs']]==[1000]*4
assert [c['encoder_sign'] for c in after['configs']]==[-1,1,1,-1]
print('Final parked state verified; all limits restored to 1000; no faults/overruns; CPU running')

print('Voltage samples mV:', [v['voltage_mv'] for v in samples])
