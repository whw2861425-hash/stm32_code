"""Passive command-arbitration diagnostics; no reset, halt or motion writes."""
import json,sys,time,struct
from pathlib import Path
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'tools'))
from autodebug_motor_test import AutoDebugConfig,HardwareProbe,symbols
cfg=AutoDebugConfig.load(str(root/'autodebug.config.yaml'));cfg.debugger.connect_mode='attach'
probe=HardwareProbe(cfg.debugger);s=symbols()
try:
    assert probe.open();t=probe.target
    def read():
        d={'cpu_halted':t.is_halted()}
        for name in ('uwTick','g_chassis_accepted','g_chassis_rejected','g_chassis_last_result',
                     'g_chassis_rx_bytes','g_chassis_rx_resets','g_chassis_partial_timeouts',
                     'g_chassis_target_updates','g_chassis_renewals','g_uart2_rx_bytes','g_uart2_rx_errors',
                     'g_uart2_rx_dropped','g_uart2_rx_gap_epoch','g_uart2_last_error',
                     'g_rpi_accepted','g_rpi_rejected','g_rpi_watchdog_trips','g_tuning_state',
                     'g_test_state','g_motor_stop_request','g_motor_stop_generation',
                     'g_motor_submit_seq','g_motor_ack_seq','g_tuning_request_seq','g_tuning_ack_seq'):
            d[name]=t.read8(s[name]) if name=='g_chassis_last_result' else t.read32(s[name])
        for name in ('g_rpi_online','g_chassis_serial_active','motion_allowed'):
            if name in s:d[name]=t.read8(s[name])
        d['mode']=t.read32(s['g_motor_feedback']+396);d['faults']=t.read32(s['g_motor_feedback']+388)
        d['targets']=list(struct.unpack('<4f',bytes(t.read_memory_block8(s['g_motor_target_rpm'],16))))
        d['pwm']=[t.read16(s['g_motor_feedback']+96*i+88) for i in range(4)]
        d['overruns']=t.read32(s['g_rtos_stats']+8);d['cfsr']=t.read32(0xe000ed28);d['hfsr']=t.read32(0xe000ed2c)
        return d
    first=read();time.sleep(.1);last=read()
finally:probe.close()
result={'before':first,'after':last,'scope':'Read-only parked arbitration state'}
Path(__file__).with_name('command_state.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(result,ensure_ascii=False,indent=2))
