"""Live STOP-only serial TX and on-target RX/CRC acceptance observation.

Uses the approved VCP identity and AutoDebug probe attachment, without reset,
halt, flash, firmware changes or movement commands. Exits after valid reception.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from serial.tools import list_ports
import serial
from autodebug_motor_test import ROOT,AutoDebugConfig,HardwareProbe,symbols
from autodebug_servo_test import select_serial_port
from motion_command import encode

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--allow-vcp',action='store_true')
    parser.add_argument('--vcp-serial',required=True)
    parser.add_argument('--seconds',type=float,default=180)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    if not 0<args.seconds<=600:parser.error('Duration must be 0..600 seconds')
    output=(ROOT/args.output).resolve()
    if not output.is_relative_to(ROOT) or output.suffix!='.json' or output.exists():
        parser.error('Choose a fresh project-local JSON output')
    output.parent.mkdir(parents=True,exist_ok=True)
    cfg=AutoDebugConfig.load(str(ROOT/'autodebug.config.yaml'));cfg.debugger.connect_mode='attach'
    probe=HardwareProbe(cfg.debugger);names=symbols();stream=None
    started=time.monotonic();events=[];baseline=None;latest=None;sent=0;received=0
    next_tx=0.;next_heartbeat=0.;next_probe=0.;byte_notified=False;matched=False;error=None
    def event(kind,**data):
        row={'event':kind,'elapsed_s':round(time.monotonic()-started,3),**data}
        events.append(row);print(json.dumps(row,ensure_ascii=False),flush=True)
    def state():
        t=probe.target
        result={name:t.read32(names[name]) for name in ('uwTick','g_uart2_rx_bytes','g_uart2_rx_errors','g_chassis_accepted','g_chassis_rejected')}
        result['mode']=t.read32(names['g_motor_feedback']+396)
        result['faults']=t.read32(names['g_motor_feedback']+388)
        result['pwm']=[t.read16(names['g_motor_feedback']+96*i+88) for i in range(4)]
        result['cpu_halted']=t.is_halted()
        return result
    try:
        event('STARTED',interval_ms=200,wire_hex=encode(stop=True).hex(' '))
        while time.monotonic()-started<args.seconds:
            now=time.monotonic()
            if stream is None:
                ports=list(list_ports.comports())
                # Explicitly authorized serial identity only; never fall back
                # to an unrelated VCP after an unplug/re-enumeration.
                eligible=[p for p in ports if p.serial_number==args.vcp_serial]
                if eligible:
                    chosen=select_serial_port(eligible,cfg.serial,args.allow_vcp,args.vcp_serial)
                    try:
                        stream=serial.Serial(chosen.device,115200,timeout=0,write_timeout=.3)
                        event('CONNECTED',description=chosen.description,serial_number=chosen.serial_number,runtime_port=chosen.device)
                    except (OSError,serial.SerialException) as exc:
                        stream=None;event('OPEN_RETRY',error=str(exc))
                if stream is None:
                    if now>=next_heartbeat:
                        event('WAITING_FOR_APPROVED_DEVICE',serial_number=args.vcp_serial)
                        next_heartbeat=now+10
                    time.sleep(.2);continue
            try:
                if now>=next_tx:
                    wire=encode(stop=True)
                    if stream.write(wire)!=len(wire):raise IOError('Short STOP write')
                    stream.flush();sent+=1;next_tx=now+.2
                waiting=stream.in_waiting
                if waiting:received+=len(stream.read(min(waiting,4096)))
            except (OSError,serial.SerialException) as exc:
                event('DISCONNECTED',error=str(exc));stream.close();stream=None;continue
            if probe.target is None:
                if now<next_probe:time.sleep(.1);continue
                try:opened=probe.open()
                except Exception:opened=False
                if not opened:
                    event('WAITING_FOR_PROBE')
                    try:probe.close()
                    except Exception:pass
                    probe=HardwareProbe(cfg.debugger);next_probe=now+3
                    time.sleep(.1);continue
            try:latest=state()
            except Exception as exc:
                event('PROBE_READ_RETRY',error=str(exc))
                try:probe.close()
                except Exception:pass
                probe=HardwareProbe(cfg.debugger);baseline=None;next_probe=now+3
                time.sleep(.1);continue
            if baseline is None or ((latest['uwTick']-baseline['uwTick'])&0xffffffff)>0x7fffffff:
                # Re-baseline after a reset/reconnect; a counter resetting to
                # zero must never be mistaken for a huge unsigned RX increase.
                baseline=latest;byte_notified=False;event('BOARD_BASELINE',state=baseline)
                time.sleep(.1);continue
            byte_delta=(latest['g_uart2_rx_bytes']-baseline['g_uart2_rx_bytes'])&0xffffffff
            accepted_delta=(latest['g_chassis_accepted']-baseline['g_chassis_accepted'])&0xffffffff
            if byte_delta and not byte_notified:
                event('MCU_RX_BYTES',byte_delta=byte_delta);byte_notified=True
            if accepted_delta:
                event('MCU_COMMAND_RECEIVED',byte_delta=byte_delta,accepted_delta=accepted_delta,sent_stop_frames=sent)
                matched=True;break
            if now>=next_heartbeat:
                event('SENDING_WAITING_RX',sent_stop_frames=sent,host_rx_bytes=received,
                      board_rx_delta=byte_delta,rx_error_delta=(latest['g_uart2_rx_errors']-baseline['g_uart2_rx_errors'])&0xffffffff)
                next_heartbeat=now+10
            time.sleep(.1)
        if not matched:event('TIMEOUT',sent_stop_frames=sent)
    except BaseException as exc:
        error=str(exc);event('ERROR',error=error)
    finally:
        if stream is not None:
            try:stream.write(encode(stop=True));stream.flush()
            except Exception:pass
            try:stream.close()
            except Exception:pass
        if probe.target is not None:
            try:latest=state()
            except Exception:pass
        probe.close()
        result={'matched':matched,'exit_code':0 if matched else 1,'error':error,
                'duration_s':round(time.monotonic()-started,3),'sent_stop_frames':sent,
                'host_received_bytes':received,'baseline':baseline,'final':latest,'events':events,
                'firmware_changed':False,'operations':'Attach/read state, STOP TX only; no reset/halt/flash/movement',
                'dma_config':{'USART1_TX':'DMA1 Stream0','USART2_TX':'DMA1 Stream1','USART1_RX':'circular DMA','USART2_RX':'1-byte interrupt + ring','USART3':'ATK-MS901M on PC10/11, enabled'}}
        output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        output.with_suffix('.sha256.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (output,Path(__file__),ROOT/'MDK-ARM/TB6612/TB6612.hex')},indent=2),encoding='utf-8')
    return 0 if matched else 1

if __name__=='__main__':raise SystemExit(main())
