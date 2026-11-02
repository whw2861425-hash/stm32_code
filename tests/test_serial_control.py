import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from serial_control import stream, choose_port
from types import SimpleNamespace
from motion_command import encode,encode_rpm


class FakePort:
    in_waiting=0
    def __init__(self,fail=False): self.writes=[];self.fail=fail
    def write(self,data):
        self.writes.append(data)
        if self.fail and len(self.writes)==2: raise RuntimeError('simulated write failure')
    def flush(self): pass


class SenderTests(unittest.TestCase):
    def run_stream(self,port):
        now=[0.0]
        def sleep(dt): now[0]+=dt
        stream(port,encode_rpm(0,30),.3,.05,clock=lambda:now[0],sleep=sleep)

    def test_periodic_send_and_final_stop(self):
        port=FakePort(); self.run_stream(port)
        self.assertGreaterEqual(port.writes.count(encode_rpm(0,30)),5)
        self.assertEqual(port.writes[-1],encode(stop=True))

    def test_write_error_still_attempts_stop(self):
        port=FakePort(True)
        with self.assertRaises(RuntimeError): self.run_stream(port)
        self.assertEqual(port.writes[-1],encode(stop=True))

    def test_invalid_duration_never_sends(self):
        port=FakePort()
        for duration in (0,-1,61,float('nan')):
            with self.assertRaises(ValueError): stream(port,encode_rpm(),duration)
        self.assertEqual(port.writes,[])

    def test_normal_usb_preferred_over_approved_vcp(self):
        normal=SimpleNamespace(device='normal-device',description='USB CH340',hwid='USB')
        vcp=SimpleNamespace(device='debugger-device',description='STLink Virtual COM',hwid='USB')
        self.assertEqual(choose_port([vcp,normal],allow_vcp=True),'normal-device')

    def test_vcp_requires_approval_and_explicit_choice_selects_runtime_device(self):
        vcp=SimpleNamespace(device='debugger-device',description='STLink Virtual COM',hwid='USB')
        with self.assertRaisesRegex(ValueError,'requires approval'):
            choose_port([vcp])
        self.assertEqual(choose_port([vcp],'debugger-device',True),'debugger-device')

    def test_ambiguous_or_unrelated_devices_are_not_guessed(self):
        a=SimpleNamespace(device='first-device',description='USB CH340',hwid='USB')
        b=SimpleNamespace(device='second-device',description='USB FTDI',hwid='USB')
        with self.assertRaisesRegex(ValueError,'Multiple'):
            choose_port([a,b])
        self.assertEqual(choose_port([a,b],'second-device'),'second-device')
        with self.assertRaisesRegex(ValueError,'No matching'):
            choose_port([a,b],'missing-device')
