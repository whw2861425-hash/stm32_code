"""Compare vendor C packing (compiled on the host) with the vendor Python reference.

The vendor demo packs pos_des as unsigned and crashes on negative targets, so the reference is patched to signed.
C truncates the float->int conversions while Python rounds, so fixed-point fields may differ by 1 LSB; the C packet's
CRC must still be valid.
"""
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FW = HERE.parent / 'firmware'
DEMO = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / 'servo_demo_reference.py'
CASES = [
    (0, 0, 1, 0.0, 0.0, 0.0, 0.0, 0.0),
    (0, 1, 1, 0.0, 0.0, 0.5, 1.0, 0.1),
    (3, 1, 0, 0.12, -0.8, -1.25, 2.5, 0.25),
    (14, 1, 1, -0.3, 2.0, 12.0, 20.0, 2.0),
    (15, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0),
]


def load_reference():
    src = DEMO.read_text(encoding='utf-8')
    assert "'<hhIhh'" in src
    ref = type(sys)('servo_demo')
    sys.modules.setdefault('serial', type(sys)('serial'))  # pyserial is not needed for the packers
    exec(compile(src.replace("'<hhIhh'", "'<hhihh'"), 'servo_demo', 'exec'), ref.__dict__)
    return ref


def main():
    exe = HERE / 'check_pack.exe'
    subprocess.run(['gcc', '-O1', '-I', str(FW), str(HERE / 'check_pack.c'), str(FW / 's288_protocol.c'),
                    '-o', str(exe)], check=True)
    c_out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split()
    ref = load_reference()
    bad = 0
    unpack = lambda b: struct.unpack('<2sBBhhihh', b[:16])
    for case, got in zip(CASES, c_out):
        want = ref.build_control_packet(*case)
        gotb = bytes.fromhex(got)
        wf, gf = unpack(want), unpack(gotb)
        crc_ok = int.from_bytes(gotb[16:], 'little') == ref.crc32_lookup(gotb[:16])
        close = wf[:3] == gf[:3] and all(abs(a - b) <= 1 for a, b in zip(wf[3:], gf[3:]))
        ok = close and crc_ok
        bad += not ok
        print('OK ' if ok else 'BAD', case, got, 'fields', gf[3:], 'ref', wf[3:], 'crc_ok', crc_ok)
    print('feedback frame decode self-test:')
    fbk = struct.pack('<bbb hh i I H BB', 35, 40, 24, 100, 0, 1000, 0, 0x0123, 0, 0)
    body = bytes([0x01]) + fbk
    frame = b'\xfc\xee' + body + struct.pack('<I', ref.crc32_lookup(body))
    parsed = ref.parse_feedback_packet(frame)
    print(len(frame), parsed)
    assert len(frame) == 26 and parsed and abs(parsed['vol'] - 12.0) < 1e-6
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
