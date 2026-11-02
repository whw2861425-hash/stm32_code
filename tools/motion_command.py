"""Print one checksummed ASCII motion frame; does not open a serial port."""
import argparse
import binascii
import sys


def frame(payload):
    crc = binascii.crc_hqx(payload.encode('ascii'), 0xFFFF)
    return f'${payload}*{crc:04X}\r\n'.encode('ascii')


def encode_rpm(channel=0, rpm=30):
    """Channel 0..3 is one wheel; 4 is all. Zero stops all wheels."""
    if type(channel) is not int or not 0 <= channel <= 4:
        raise ValueError('Channel must be 0..3 or 4 (all)')
    if type(rpm) is not int or abs(rpm) > 390:
        raise ValueError('RPM must be an integer in -390..390')
    return frame(f'R,{channel},{rpm}')


def encode_clear():
    return frame('CLEAR')


def encode(vx=0, vy=0, yaw=0, *, stop=False):
    """Integer mm/s and mrad/s, matching chassis_command.h limits."""
    if any(type(value) is not int for value in (vx, vy, yaw)):
        raise ValueError("Speeds must be integers in mm/s and mrad/s")
    if stop and (vx or vy or yaw):
        raise ValueError("STOP cannot include nonzero speeds")
    if vx*vx+vy*vy > 150*150 or abs(yaw) > 500:
        raise ValueError("Planar speed must be <=150 mm/s; |yaw| <=500 mrad/s")
    payload = "STOP" if stop else f"V,{vx},{vy},{yaw}"
    return frame(payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vx", type=int, default=0, help="forward mm/s")
    parser.add_argument("--vy", type=int, default=0, help="left mm/s")
    parser.add_argument("--yaw", type=int, default=0, help="counterclockwise mrad/s")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--stop", action="store_true")
    actions.add_argument("--clear", action="store_true", help="clear faults only after stopping")
    actions.add_argument("--rpm", type=int, help="single/all wheel integer RPM")
    parser.add_argument("--channel", type=int, choices=range(5), default=0)
    parser.add_argument("--hex", action="store_true", help="print full wire bytes as hex")
    args = parser.parse_args()
    try:
        if args.clear or args.rpm is not None:
            if args.vx or args.vy or args.yaw:
                raise ValueError('Do not combine body velocity and RPM/CLEAR')
            wire = encode_clear() if args.clear else encode_rpm(args.channel, args.rpm)
        else:
            wire = encode(args.vx, args.vy, args.yaw, stop=args.stop)
    except ValueError as error:
        parser.error(str(error))
    if args.hex:
        print(wire.hex(" ").upper())
    else:
        sys.stdout.buffer.write(wire)


if __name__ == "__main__":
    main()
