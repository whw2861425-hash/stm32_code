import importlib.util
from pathlib import Path
import subprocess
import sys
import unittest
import binascii

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools" / "motion_command.py"
spec = importlib.util.spec_from_file_location("motion_command", SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MotionCommandTests(unittest.TestCase):
    def test_rpm_and_clear_frames(self):
        for channel in range(5):
            for rpm in (0,30,-30,390,-390):
                wire=module.encode_rpm(channel,rpm)
                payload=f'R,{channel},{rpm}'.encode()
                self.assertEqual(wire,b'$'+payload+b'*'+f'{binascii.crc_hqx(payload,0xffff):04X}'.encode()+b'\r\n')
        self.assertEqual(module.encode_clear(),module.frame('CLEAR'))
        for channel,rpm in ((5,30),(-1,30),(0,391),(0,1.5),(True,30)):
            with self.assertRaises(ValueError): module.encode_rpm(channel,rpm)

    def test_extended_cli(self):
        wire=subprocess.check_output([sys.executable,str(SCRIPT),'--rpm','30','--channel','0'])
        self.assertEqual(wire,module.encode_rpm(0,30))
        wire=subprocess.check_output([sys.executable,str(SCRIPT),'--clear'])
        self.assertEqual(wire,module.encode_clear())
    def test_golden_frames(self):
        vectors = [((100, 0, 0), b"$V,100,0,0*2E8D\r\n"),
                   ((-100, 0, 0), b"$V,-100,0,0*4165\r\n"),
                   ((0, 100, 0), b"$V,0,100,0*794F\r\n"),
                   ((0, -100, 0), b"$V,0,-100,0*5DC7\r\n"),
                   ((0, 0, 300), b"$V,0,0,300*98C5\r\n"),
                   ((0, 0, -300), b"$V,0,0,-300*114F\r\n")]
        for velocity, expected in vectors:
            self.assertEqual(module.encode(*velocity), expected)
        self.assertEqual(module.encode(stop=True), b"$STOP*AF2E\r\n")

    def test_limits(self):
        self.assertTrue(module.encode(90, -120, 500))
        for values in ((151, 0, 0), (91, 120, 0), (0, 0, -501), (0.1, 0, 0)):
            with self.assertRaises(ValueError):
                module.encode(*values)
        with self.assertRaises(ValueError):
            module.encode(1, stop=True)

    def test_cli_raw_bytes_and_hex(self):
        raw = subprocess.check_output([sys.executable, str(SCRIPT), "--vx", "100"])
        self.assertEqual(raw, module.encode(100))
        encoded = subprocess.check_output([sys.executable, str(SCRIPT), "--stop", "--hex"])
        self.assertEqual(encoded.decode().strip(), module.encode(stop=True).hex(" ").upper())

    def test_invalid_cli_prints_no_frame(self):
        result = subprocess.run([sys.executable, str(SCRIPT), "--vy", "151"], capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, b"")


if __name__ == "__main__":
    unittest.main()
