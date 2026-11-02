"""Send CRC-framed serial motor commands, bounded duration, STOP on every exit."""
import argparse
import math
import time
from motion_command import encode, encode_clear, encode_rpm

def choose_port(ports, requested=None, allow_vcp=False):
    """Select a single USB UART; never silently guess between two adapters."""
    normal, virtual = [], []
    for port in ports:
        text=((port.description or '')+' '+(port.hwid or '')).lower()
        if 'bluetooth' in text:
            continue
        vcp=any(s in text for s in ('stlink','st-link','st link','jlink','j-link','daplink','dap-link','cmsis-dap','virtual com','vcp'))
        usb=vcp or any(s in text for s in ('usb','ch340','ch341','cp210','ftdi'))
        if not usb or (requested and port.device.casefold()!=requested.casefold()):
            continue
        (virtual if vcp else normal).append(port)
    candidates=normal or (virtual if allow_vcp else [])
    if not candidates:
        if virtual:
            raise ValueError('Debugger VCP requires approval and TX/RX wiring to PD6/PD5; then use --allow-vcp')
        raise ValueError('No matching USB debug UART is connected')
    if len(candidates)!=1:
        raise ValueError('Multiple USB UARTs found; select the adapter wired to USART2 with --port')
    return candidates[0].device


def stream(port, wire, duration=3.0, period=.05, *, clock=time.monotonic, sleep=time.sleep):
    if not math.isfinite(duration) or not 0 < duration <= 60:
        raise ValueError('Duration must be 0..60 seconds, exclusive of zero')
    if not math.isfinite(period) or not .02 <= period <= .2:
        raise ValueError('Period must be .02..0.2 seconds')
    deadline = clock()+duration
    next_send = clock()
    try:
        while clock() < deadline:
            now = clock()
            if now >= next_send:
                port.write(wire)
                port.flush()
                next_send = now+period  # Skip missed sends; do not replay a burst.
            waiting = getattr(port, 'in_waiting', 0)
            if waiting:
                port.read(min(waiting, 4096))
            sleep(.005)
    finally:
        port.write(encode(stop=True))
        port.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='Optional current device; default is automatic USB UART detection')
    parser.add_argument('--allow-vcp', action='store_true', help='Only after approving debugger VCP and confirming PD5/PD6 wiring')
    parser.add_argument('--seconds', type=float, default=3)
    parser.add_argument('--period', type=float, default=.05)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--rpm', type=int)
    action.add_argument('--stop', action='store_true')
    action.add_argument('--clear', action='store_true')
    parser.add_argument('--channel', type=int, choices=range(5), default=0)
    parser.add_argument('--vx', type=int, default=0)
    parser.add_argument('--vy', type=int, default=0)
    parser.add_argument('--yaw', type=int, default=0)
    args = parser.parse_args()
    if (args.rpm is not None or args.clear or args.stop) and (args.vx or args.vy or args.yaw):
        parser.error('Do not combine body velocity and RPM/STOP/CLEAR')
    try:
        wire = encode_clear() if args.clear else encode_rpm(args.channel, args.rpm) \
               if args.rpm is not None else encode(args.vx, args.vy, args.yaw, stop=args.stop)
        # Validate before opening the port or sending the first motion frame.
        if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
            raise ValueError('Seconds must be >0 and <=60')
        if not math.isfinite(args.period) or not .02 <= args.period <= .2:
            raise ValueError('Period must be .02..0.2 seconds')
    except ValueError as error:
        parser.error(str(error))
    import serial
    from serial.tools import list_ports
    try:
        args.port=choose_port(list_ports.comports(),args.port,args.allow_vcp)
    except ValueError as error:
        parser.error(str(error))
    print('Debug USART2: PD5 TX / PD6 RX; Pi USART1 must not own motion during a debug move.', flush=True)
    print(f'{args.port} 115200/8N1: {wire.decode().strip()}', flush=True)
    with serial.Serial(args.port, 115200, timeout=.01, write_timeout=.2) as port:
        if args.clear or args.stop or (args.rpm is not None and args.rpm == 0) or \
                (args.rpm is None and not (args.vx or args.vy or args.yaw)):
            port.write(wire)
            port.flush()
            time.sleep(.1)
        else:
            try:
                stream(port, wire, args.seconds, args.period)
            except KeyboardInterrupt:
                pass
    print('发送结束；运动测试退出时已发送STOP。')


if __name__ == '__main__':
    main()
