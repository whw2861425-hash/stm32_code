"""Record 20Hz fused mileage CSV from debug USART2 PD5/PD6; no motion commands."""
import argparse
import binascii
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import time
import sys
from motion_command import frame
from serial_control import choose_port

FIELDS=('time_ms','x_right_m','y_forward_m','yaw_rad','distance_m',
        'wheel_yaw_rad','imu_age_ms','flags','valid')

def decode_record(line):
    if not line.startswith(b'ODOM,') or len(line)>256:
        return None
    try:
        payload,crc=line.strip().rsplit(b'*',1)
        if len(crc)!=4 or int(crc,16)!=binascii.crc_hqx(payload,0xFFFF):
            return None
        values=payload.decode('ascii').split(',')[1:]
        if len(values)!=len(FIELDS):
            return None
        numbers=[float(v) for v in values]
        if not all(map(math.isfinite,numbers)) or numbers[4]<0:
            return None
        for at in (0,6,7):
            if not 0<=numbers[at]<=0xFFFFFFFF or not numbers[at].is_integer():
                return None
        if numbers[8] not in (0,1):
            return None
        return values
    except (ValueError,UnicodeError):
        return None

def capture(port,destination,seconds=0,*,clock=time.monotonic,utc=None,idle_timeout=5):
    if not math.isfinite(seconds) or seconds<0:
        raise ValueError('Seconds must be nonnegative; zero means until Ctrl+C')
    if not math.isfinite(idle_timeout) or idle_timeout<=0:
        raise ValueError('Idle timeout must be positive')
    writer=csv.writer(destination);writer.writerow(('host_utc',)+FIELDS)
    started=last_enable=last_record=clock();count=0
    utc=utc or (lambda:datetime.now(timezone.utc).isoformat())
    try:
        wire=frame('LOG,1')
        if port.write(wire)!=len(wire):raise IOError('Short LOG enable write')
        port.flush()
        while not seconds or clock()-started<seconds:
            now=clock()
            if now-last_record>=0.5 and now-last_enable>=0.5:
                if port.write(wire)!=len(wire):raise IOError('Short LOG retry write')
                port.flush();last_enable=now
            if now-last_record>=idle_timeout:
                raise TimeoutError('Mileage stream timeout: check USART2 wiring, baudrate and firmware')
            values=decode_record(port.readline(257))
            if values is not None:
                writer.writerow((utc(),*values));count+=1;last_record=clock()
                if count%20==0:destination.flush()
        if not count:raise TimeoutError('No valid mileage records received')
    finally:
        # Preserve the primary read/timeout error when unplugging also prevents
        # LOG,0 from being sent. Flush all rows even if serial cleanup fails.
        primary_error=sys.exc_info()[0] is not None
        cleanup_error=None
        try:
            wire=frame('LOG,0')
            if port.write(wire)!=len(wire):raise IOError('Short LOG disable write')
            port.flush()
        except Exception as error:cleanup_error=error
        try:destination.flush()
        except Exception as error:
            if cleanup_error is None:cleanup_error=error
        if cleanup_error is not None and not primary_error:raise cleanup_error
    return count

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port');p.add_argument('--allow-vcp',action='store_true')
    p.add_argument('--seconds',type=float,default=0)
    p.add_argument('--idle-timeout',type=float,default=5,help='Maximum seconds without a valid CRC record')
    p.add_argument('--output',default='data/mileage_capture.csv')
    a=p.parse_args()
    if not math.isfinite(a.seconds) or a.seconds<0:p.error('Invalid seconds')
    if not math.isfinite(a.idle_timeout) or a.idle_timeout<=0:p.error('Invalid idle timeout')
    root=Path(__file__).resolve().parents[1];output=(root/a.output).resolve()
    if not output.is_relative_to(root):p.error('Output must be inside this project')
    import serial
    from serial.tools import list_ports
    try:device=choose_port(list_ports.comports(),a.port,a.allow_vcp)
    except ValueError as e:p.error(str(e))
    output.parent.mkdir(parents=True,exist_ok=True)
    try:
        with output.open('x',newline='',encoding='utf-8-sig') as dest:
            with serial.Serial(device,115200,timeout=.1,write_timeout=.5) as port:
                print(f'Recording USART2 PD5/PD6: {device} -> {output}',flush=True)
                try:capture(port,dest,a.seconds,idle_timeout=a.idle_timeout)
                except KeyboardInterrupt:pass
    except (OSError,TimeoutError) as e:p.exit(1,str(e)+'\n')
    print(f'Saved: {output}')

if __name__=='__main__':main()
