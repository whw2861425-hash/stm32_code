"""PC-side Raspberry Pi simulator for the STM32 chassis USART1 link (protocol v3).

Wire requirements (PC -> board, 3.3 V TTL, 921600 8N1, common ground):

    PC adapter TX  -> PA10 (USART1_RX)
    PC adapter RX  -> PA9  (USART1_TX)
    GND            -> GND

Examples
    python tools/pi_sim.py --selftest
    python tools/pi_sim.py --port COM3                   # 3 s hold (NAV, zero speed)
    python tools/pi_sim.py --port COM3 --mode forward --v-y 50 --duration 2
    python tools/pi_sim.py --port COM3 --mode stop

The tool always sends STOP frames first (the firmware requires the board to be
stopped before it trusts a moving command) and always sends STOP again on exit.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time

DEFAULT_ELF = "MDK-ARM/TB6612/TB6612.axf"
DEFAULT_PROBE = "005300515000000556305941"

HEADER = b"\xaa\x55"
TYPE_MOTION = 0x10
TYPE_STATE = 0x11
MOTION_PAYLOAD = 11
STATE_PAYLOAD = 21
MOTION_FRAME = MOTION_PAYLOAD + 6
STATE_FRAME = STATE_PAYLOAD + 6
MODE = {"stop": 0, "nav": 1, "align": 2, "push": 3}
SERVO = {"hold": 0, "up": 1, "down": 2}
MECH = {"hold": 0, "close": 1, "open": 2}
MAX_SPEED = 30000
MAX_GIMBAL = 180


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def encode_motion(seq, mode, v_y_mm_s, v_x_mm_s, omega_mrad_s, servo, mech, gimbal_deg) -> bytes:
    payload = struct.pack("<BBhhhBBB", seq, mode, v_y_mm_s, v_x_mm_s,
                          omega_mrad_s, servo, mech, gimbal_deg)
    assert len(payload) == MOTION_PAYLOAD
    body = bytes([TYPE_MOTION, len(payload)]) + payload
    return HEADER + body + struct.pack("<H", crc16(body))


def decode_state(frame: bytes):
    if len(frame) != STATE_FRAME or frame[0:2] != HEADER or frame[2] != TYPE_STATE:
        return None
    if frame[3] != STATE_PAYLOAD:
        return None
    if crc16(frame[2:2 + STATE_PAYLOAD + 2]) != int.from_bytes(frame[-2:], "little"):
        return None
    seq, x_mm, y_mm, yaw_cdeg, v_y, v_x, omega, mv = struct.unpack("<Biii hhh H", frame[4:25])
    return {"seq": seq, "x_mm": x_mm, "y_mm": y_mm, "yaw_cdeg": yaw_cdeg,
            "v_y": v_y, "v_x": v_x, "omega": omega, "voltage_mv": mv}


def selftest() -> int:
    failures = 0

    def check(name, got, want):
        nonlocal failures
        if got != want:
            failures += 1
            print("FAIL %-28s got %s want %s" % (name, got, want))
        else:
            print("ok   %-28s %s" % (name, want))

    # Vectors captured from the real Raspberry Pi on 2026-11-14 (board accepted them).
    check("stop frame",
          encode_motion(0x3B, 0, 0, 0, 0, 0, 0, 95),
          bytes.fromhex("aa 55 10 0b 3b 00 00 00 00 00 00 00 00 00 5f 42 bc"))
    check("nav frame",
          encode_motion(0x91, 1, 0, 0, 0, 1, 0, 90),
          bytes.fromhex("aa 55 10 0b 91 01 00 00 00 00 00 00 01 00 5a a1 60"))
    state = (HEADER + bytes([TYPE_STATE, STATE_PAYLOAD])
             + struct.pack("<Biii hhh H", 7, 1234, -56, 9000, 50, -20, 15, 11893))
    state += struct.pack("<H", crc16(state[2:2 + STATE_PAYLOAD + 2]))
    check("state size", len(state), STATE_FRAME)
    decoded = decode_state(state)
    check("state roundtrip", decoded and decoded["x_mm"], 1234)
    check("state crc reject", decode_state(state[:-1] + bytes([state[-1] ^ 0xFF])), None)
    print("SELFTEST", "FAILED" if failures else "PASSED")
    return 1 if failures else 0


class Link:
    def __init__(self, port: str, baud: int):
        import serial  # imported late so --selftest works without pyserial hardware
        self.ser = serial.Serial(port, baud, timeout=0)
        self.buffer = bytearray()
        self.frames = 0
        self.crc_errors = 0
        self.last = None
        self.sent = 0
        self.seq = 0
        self.last_seq = None
        self.seq_gaps = 0

    def close(self):
        self.ser.close()

    def send(self, mode, v_y, v_x, omega, servo, mech, gimbal):
        frame = encode_motion(self.seq, mode, v_y, v_x, omega, servo, mech, gimbal)
        self.ser.write(frame)
        self.seq = (self.seq + 1) & 0xFF
        self.sent += 1

    def pump(self):
        chunk = self.ser.read(4096)
        if not chunk:
            return
        self.buffer.extend(chunk)
        while True:
            start = self.buffer.find(HEADER)
            if start < 0:
                del self.buffer[:max(0, len(self.buffer) - 1)]
                return
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 4:
                return
            total = self.buffer[3] + 6
            if total > 70:
                del self.buffer[:1]
                self.crc_errors += 1
                continue
            if len(self.buffer) < total:
                return
            frame = bytes(self.buffer[:total])
            state = decode_state(frame) if frame[2] == TYPE_STATE else None
            if frame[2] == TYPE_STATE and state is None:
                self.crc_errors += 1
            if state:
                if self.last_seq is not None and ((state["seq"] - self.last_seq) & 0xFF) != 1:
                    self.seq_gaps += 1
                self.last_seq = state["seq"]
                self.frames += 1
                self.last = state
            del self.buffer[:total]


class SwdHold:
    """Keep one SWD session open so the timing fault can be cleared and stay cleared.

    Every pyocd attach halts the 1 kHz control ISR long enough to latch
    MOTOR_FAULT_TIMING (4), and rpi_link rejects NAV frames while it is latched.
    Clearing through g_motor_clear_request is the only way to test NAV while a
    debugger is attached; the session must stay open (and must not be polled)
    or the next halt latches the fault again.
    """

    def __init__(self, probe: str, elf: str):
        from pyocd.core.helpers import ConnectHelper
        from elftools.elf.elffile import ELFFile

        with open(elf, "rb") as handle:
            syms = {s.name: s["st_value"] for s in
                    ELFFile(handle).get_section_by_name(".symtab").iter_symbols()
                    if s["st_info"]["type"] == "STT_OBJECT"}
        self.clear_addr = syms["g_motor_clear_request"]
        self.feedback_addr = syms["g_motor_feedback"]
        self.session = ConnectHelper.session_with_chosen_probe(
            blocking=False, unique_id=probe, target_override="stm32h743xx", frequency=200000)
        self.session.open()
        self.target = self.session.target

    def clear(self) -> None:
        self.target.resume()
        time.sleep(0.3)
        self.target.write_memory_block32(self.clear_addr, [1])
        self.target.resume()
        time.sleep(0.3)

    def faults(self) -> int:
        return struct.unpack("<I", bytes(self.target.read_memory_block8(self.feedback_addr + 388, 4)))[0]

    def close(self) -> None:
        try:
            self.target.resume()
        finally:
            self.session.close()


def wait_states(link: Link, seconds: float, label: str) -> bool:
    deadline = time.time() + seconds
    while time.time() < deadline:
        time.sleep(0.02)
        link.pump()
    return link.frames > 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Simulate the Raspberry Pi on the chassis USART1 link")
    parser.add_argument("--selftest", action="store_true")
    parser.add_argument("--port")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--mode", choices=sorted(MODE), default="nav")
    parser.add_argument("--v-y", type=int, default=0, help="forward mm/s")
    parser.add_argument("--v-x", type=int, default=0, help="right mm/s")
    parser.add_argument("--omega", type=int, default=0, help="counterclockwise mrad/s")
    parser.add_argument("--servo", choices=sorted(SERVO), default="hold")
    parser.add_argument("--mech", choices=sorted(MECH), default="hold")
    parser.add_argument("--gimbal", type=int, default=90)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--startup-stop", type=int, default=10)
    parser.add_argument("--clear-faults", action="store_true",
                        help="clear MOTOR_FAULT_TIMING through SWD before sending (keeps the session open)")
    parser.add_argument("--probe", default=DEFAULT_PROBE)
    parser.add_argument("--elf", default=DEFAULT_ELF)
    args = parser.parse_args(argv)

    if args.selftest:
        return selftest()
    if not args.port:
        parser.error("--port is required unless --selftest")
    for name, value in (("v-y", args.v_y), ("v-x", args.v_x), ("omega", args.omega)):
        if not -MAX_SPEED <= value <= MAX_SPEED:
            parser.error("%s must be within +-%d" % (name, MAX_SPEED))
    if not 0 <= args.gimbal <= MAX_GIMBAL:
        parser.error("gimbal must be 0..180")

    mode = MODE[args.mode]
    if mode == MODE["stop"]:
        args.v_y = args.v_x = args.omega = 0

    link = Link(args.port, args.baud)
    print("port %s @ %d" % (args.port, args.baud))
    swd = None
    try:
        if args.clear_faults:
            swd = SwdHold(args.probe, args.elf)
            swd.clear()
            print("timing fault cleared over SWD; session held open", flush=True)
        # 1) STOP first: the firmware only trusts motion after it has seen STOP.
        for _ in range(max(1, args.startup_stop)):
            link.send(MODE["stop"], 0, 0, 0, 0, 0, args.gimbal)
            time.sleep(1.0 / args.rate)
        link.pump()
        if not link.frames:
            print("no state frame yet; waiting 1 s (check PA9 -> adapter RX)", flush=True)
            wait_states(link, 1.0, "startup")

        # 2) drive
        period = 1.0 / args.rate
        deadline = time.time() + args.duration
        report = time.time() + 1.0
        while time.time() < deadline:
            link.send(mode, args.v_y, args.v_x, args.omega,
                      SERVO[args.servo], MECH[args.mech], args.gimbal)
            link.pump()
            if time.time() >= report:
                s = link.last
                if s:
                    print("sent %4d  got %4d  v_y=%+5d v_x=%+5d v=%.2fV  x=%dmm y=%dmm yaw=%+.1fdeg"
                          % (link.sent, link.frames, s["v_y"], s["v_x"],
                             s["voltage_mv"] / 1000.0, s["x_mm"], s["y_mm"], s["yaw_cdeg"] / 100.0),
                          flush=True)
                else:
                    print("sent %4d  got 0 state frames (no RX from board)" % link.sent, flush=True)
                report += 1.0
            time.sleep(period)
    except KeyboardInterrupt:
        print("interrupted; sending STOP")
    finally:
        stop_until = time.time() + 1.0
        while time.time() < stop_until:
            link.send(MODE["stop"], 0, 0, 0, 0, 0, args.gimbal)
            link.pump()
            time.sleep(1.0 / args.rate)
        link.close()
        if swd is not None:
            print("faults after test: 0x%X (a re-latch here is the debugger attach, not the link)"
                  % swd.faults())
            swd.close()

    print("sent %d frames, received %d state frames, crc errors %d, seq gaps %d"
          % (link.sent, link.frames, link.crc_errors, link.seq_gaps))
    if link.last:
        s = link.last
        print("final state: seq=%d x=%dmm y=%dmm yaw=%+.2fdeg v=(%d,%d) omega=%d volt=%.3fV"
              % (s["seq"], s["x_mm"], s["y_mm"], s["yaw_cdeg"] / 100.0,
                 s["v_y"], s["v_x"], s["omega"], s["voltage_mv"] / 1000.0))
    return 0 if link.frames else 2


if __name__ == "__main__":
    sys.exit(main())
