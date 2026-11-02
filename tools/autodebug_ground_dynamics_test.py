"""Confirmed-route steady travel and bounded timed-pulse repeatability tests.

Uses current firmware, existing UART GroundBench and parked configuration
mailboxes. No reset, flash or CPU halt. No external position truth is available.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

from autodebug_motor_test import ROOT, AutoDebugConfig, BinaryMonitor, HardwareProbe
from autodebug_ground_test import GroundBench, validate_phase
from motion_command import encode


def make_plan(stage):
    if stage == 'steady':
        return [('steady_forward_150_20s',150,0,0,20.),
                ('steady_reverse_150_20s',-150,0,0,20.)]
    if stage == 'rapid':
        return [(f'pulse_{int(seconds*1000)}ms_r{repeat}_{direction}',sign*150,0,0,seconds)
                for seconds in (.5,1.,2.) for repeat in range(1,6)
                for direction,sign in (('forward',1),('reverse',-1))]
    raise ValueError('Unknown dynamics stage')


def validate_dynamics(stage, runway_m, vx, vy, yaw, seconds):
    if not math.isfinite(runway_m) or runway_m < 5:
        raise ValueError('User-confirmed >=5m clear runway required')
    if stage == 'rapid':
        return validate_phase(vx,vy,yaw,seconds)
    if (stage != 'steady' or type(vx) is not int or abs(vx)>150 or vx==0 or
            vy!=0 or yaw!=0 or not 0<seconds<=20 or
            abs(vx)*seconds>min(3000.,(runway_m-1.)*1000)):
        raise ValueError('Long motion exceeds confirmed straight-route envelope')
    return encode(vx,vy,yaw)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-ready',action='store_true',required=True)
    parser.add_argument('--stage',choices=('steady','rapid'),required=True)
    parser.add_argument('--runway-m',type=float,required=True)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    output=(ROOT/args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix!='.json':
        parser.error('Output must be project-local JSON')
    if any(output.with_suffix(ext).exists() for ext in ('.json','.csv','.bin')):
        parser.error('Evidence exists; choose a new filename')
    plan=make_plan(args.stage)
    validate=lambda vx,vy,yaw,seconds:validate_dynamics(args.stage,args.runway_m,vx,vy,yaw,seconds)
    try:
        for _,vx,vy,yaw,seconds in plan:validate(vx,vy,yaw,seconds)
    except ValueError as exc:
        parser.error(str(exc))
    cfg=AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    cfg.debugger.connect_mode='attach'
    monitor,probe=BinaryMonitor(cfg.serial),HardwareProbe(cfg.debugger)
    try:
        if not monitor.open():raise RuntimeError(monitor.open_error)
        monitor._ser.write(encode(stop=True));monitor._ser.flush()
        if not probe.open():raise RuntimeError('Probe attach failed; UART STOP sent')
        if probe.target.is_halted():raise RuntimeError('CPU halted; no motion permitted')
        bench=GroundBench(probe,monitor,output,args.stage)
        bench.conditions=f'User confirmed {args.runway_m:g}m attended clear runway and cable slack for ~3m travel; '
        bench.conditions+='visual observation only; no external distance measurement'
        bench.phase_validator=validate
        bench.plan_override=plan
        bench.run_ground()
        print(json.dumps({'status':'GROUND_DYNAMICS_COMPLETED','stage':args.stage,
                          'exit_code':0,'output':str(output)}),flush=True)
        return 0
    finally:
        if monitor._ser is not None:
            try:
                monitor._ser.write(encode(stop=True));monitor._ser.flush()
            except Exception:pass
        monitor.close();probe.close()
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with output.with_suffix('.csv').open('w',newline='',encoding='utf-8') as handle:
            writer=csv.writer(handle);writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(monitor.frames)
        paths=[output,output.with_suffix('.csv'),output.with_suffix('.bin'),Path(__file__),
               ROOT/'tools/autodebug_ground_test.py',ROOT/'MDK-ARM/TB6612/TB6612.hex']
        output.with_suffix('.sha256.json').write_text(json.dumps({p.name:
            hashlib.sha256(p.read_bytes()).hexdigest() for p in paths if p.exists()},indent=2),encoding='utf-8')


if __name__=='__main__':sys.exit(main())
