"""Build/flash the direction correction, then one ground forward test.

AutoDebug owns flash/halt/listen/resume. The GroundBench uses real UART motion,
bounded duration, relaxed sustained-speed guard and final STOP/config restore.
Physical direction remains subject to the user's observation after this run.
"""
import argparse
import csv
import hashlib
import json
import shutil
import sys
import traceback

from autodebug_motor_test import (ROOT, AutoDebugConfig, AutoDebugEngine,
                                  BinaryMonitor, SerialTestResult)
from autodebug_ground_test import GroundBench


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-ready',action='store_true',required=True)
    parser.add_argument('--output',default='tests/direction_fix_forward_20261018.json')
    args=parser.parse_args()
    output=(ROOT/args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix!='.json':
        parser.error('Output must be project-local JSON')
    if any(output.with_suffix(ext).exists() for ext in ('.json','.csv','.bin')):
        parser.error('Do not overwrite existing evidence')
    config=AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'))
    monitor=BinaryMonitor(config.serial)
    engine=AutoDebugEngine(config)
    engine.serial_mon=monitor
    original_wait=monitor.wait_for_result

    def after_direction_test(**kwargs):
        bench=GroundBench(engine.probe,monitor,output,'forward')
        bench.execution='AutoDebug build/flash/halt/listen/resume; ground phase via UART'
        bench.health_scope='Ground phase evidence; final build/flash/idle verdict in sibling diagnostic JSON'
        try:
            bench.wait(lambda: len(monitor.frames)>=5 and
                       .08<=monitor.frames[-1][0]<=3.,4.)
            bench.run_ground()
        except BaseException as exc:
            traceback.print_exc()
            tb=traceback.extract_tb(exc.__traceback__)[-1]
            return SerialTestResult(False,False,f'[TEST FAILED] direction ground test: {exc}',
                port=monitor.port,matched_keyword='[TEST FAILED]',assertion_error=str(exc),
                assert_file=tb.filename,assert_line=tb.lineno)
        bench.put('g_telemetry_enabled',0,'<B')
        seq=(bench.u32('g_autodebug_report_request_seq')+1)&0xffffffff
        bench.put('g_autodebug_report_request_seq',seq)
        try:
            result=original_wait(**kwargs)
            if result.passed:
                assert bench.u32('g_autodebug_report_ack_seq')==seq
                assert bench.u32('g_autodebug_report_result')==0
            return result
        finally:
            bench.put('g_telemetry_enabled',1,'<B')

    monitor.wait_for_result=after_direction_test
    old_report=ROOT/'MDK-ARM/diagnostic_report.json'
    if old_report.exists():
        shutil.copyfile(old_report,output.with_suffix('.previous_diagnostic.json'))
    try:
        result=engine.run_closed_loop(str(ROOT/'MDK-ARM/TB6612.uvprojx'))
        if result.report_path:
            shutil.copyfile(result.report_path,output.with_suffix('.diagnostic.json'))
        print(json.dumps({'status':result.final_status,'exit_code':result.exit_code,
            'scope':'Build/flash + one forward ground command + parked health; '
                    'physical direction requires observation',
            'report_path':result.report_path},ensure_ascii=False),flush=True)
        return result.exit_code
    finally:
        monitor.close()
        output.with_suffix('.bin').write_bytes(monitor.raw)
        with output.with_suffix('.csv').open('w',newline='',encoding='utf-8') as f:
            writer=csv.writer(f);writer.writerow([f'I{i}' for i in range(41)])
            writer.writerows(monitor.frames)
        paths=[output,output.with_suffix('.csv'),output.with_suffix('.bin'),
            ROOT/'Core/Src/motor_control.c',ROOT/'Core/Src/motor_output.c',
            ROOT/'tools/autodebug_ground_test.py',ROOT/'MDK-ARM/TB6612/TB6612.hex']
        output.with_suffix('.sha256.json').write_text(json.dumps({p.name:
            hashlib.sha256(p.read_bytes()).hexdigest() for p in paths if p.exists()},indent=2),encoding='utf-8')


if __name__=='__main__':
    sys.exit(main())
