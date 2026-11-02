import sys
import unittest
import contextlib
import io
import json
import struct
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from autodebug_servo_test import (AutoDebugConfig, ServoBench,
                                 select_serial_port, stable_level)
import autodebug_servo_test as bench_module


def device(name, description, hwid='USB VID:PID=0000:0000'):
    return SimpleNamespace(device=name, description=description, hwid=hwid)


class ServoBenchChecks(unittest.TestCase):
    def setUp(self):
        self.config = AutoDebugConfig().serial
        self.normal = device('ordinary-device', 'USB-SERIAL CH340')
        self.virtual = device('debugger-device', 'STMicroelectronics STLink Virtual COM Port')

    def test_normal_preferred_even_when_vcp_approved_and_stale_port_is_configured(self):
        self.config.port = 'stale-history-device'
        for approved in (False, True):
            selected = select_serial_port([self.virtual, self.normal], self.config, approved)
            self.assertIs(selected, self.normal)

    def test_vcp_requires_approval(self):
        with self.assertRaisesRegex(ValueError, 'ask the user'):
            select_serial_port([self.virtual], self.config)
        self.assertIs(select_serial_port([self.virtual], self.config, True), self.virtual)

    def test_generic_daplink_is_vcp_and_approved_identity_is_required(self):
        dap=device('generic-debugger','USB serial device','USB VID:PID=0D28:4001 SER=dap')
        dap.serial_number='dap'
        self.virtual.serial_number='approved-probe'
        with self.assertRaisesRegex(ValueError,'ask the user'):
            select_serial_port([dap],self.config)
        selected=select_serial_port([dap,self.virtual],self.config,True,'approved-probe')
        self.assertIs(selected,self.virtual)
        with self.assertRaisesRegex(ValueError,'identity is not connected'):
            select_serial_port([dap],self.config,True,'approved-probe')

    def test_digital_selection_rejects_activation_of_other_channels(self):
        bench=ServoBench.__new__(ServoBench);bench.channels=(1,)
        for channel in (0,2):
            with self.assertRaisesRegex(ValueError,'unselected'):bench.request(channel,1500)

    def test_digital_exercise_only_activates_channel_one(self):
        bench=ServoBench.__new__(ServoBench);bench.channels=(1,)
        bench.s={'g_servo_request_us':0x1000};state=[0,0,0];writes=[];invalid=[0]
        def request(channel,pulse):
            writes.append((channel,pulse));state[channel]=pulse
        def observe(label,expected,seconds=.8):
            self.assertEqual(state,expected);self.assertEqual(expected[0],0);self.assertEqual(expected[2],0)
        def bad_request(address,value):
            self.assertEqual(address,0x1002);self.assertIn(value,(1,499,2501,65535));invalid[0]+=1
        bench.request=request;bench.observe=observe;bench.motor_idle=lambda:None
        bench.output_is=lambda expected:state==expected
        bench.wait=lambda condition:self.assertTrue(condition())
        bench.u32=lambda name:invalid[0];bench.record=lambda *args,**kwargs:None
        bench.t=SimpleNamespace(write16=bad_request,flush=lambda:None)
        bench.exercise_outputs()
        self.assertEqual({channel for channel,pulse in writes if pulse},{1})
        self.assertEqual(invalid[0],4)

    def test_excluded_and_missing_devices_do_not_trigger_fallback(self):
        bluetooth = device('unrelated-device', 'Bluetooth Serial Port')
        for candidates in ([], [bluetooth]):
            with self.assertRaisesRegex(ValueError, 'No eligible'):
                select_serial_port(candidates, self.config, True)

    def test_edge_brackets_are_excluded_and_disabled_is_always_low(self):
        self.assertEqual(stable_level(10, 100, 1500), 1)
        self.assertEqual(stable_level(1500, 1900, 1500), 0)
        self.assertIsNone(stable_level(1499, 1500, 1500))
        self.assertIsNone(stable_level(19900, 100, 1500))
        self.assertIsNone(stable_level(20000, 21000, 1500))
        self.assertEqual(stable_level(19900, 100, 0), 0)

    def test_request_bounds_prevent_outside_range_hardware_writes(self):
        bench = ServoBench.__new__(ServoBench)
        for channel, pulse in ((3, 1500), (0, 500), (1, 2500), (0, 65535)):
            with self.assertRaises(ValueError):
                bench.request(channel, pulse)

    def test_third_output_mapping_and_cleanup_disable_all_three(self):
        bench = ServoBench.__new__(ServoBench)
        bench.s = {'g_servo_request_us': 0x20000100,
                   'g_servo_applied_us': 0x20000120, 'g_rtos_stats': 0x20000200}
        current = [1400, 1500, 1600]
        writes, transmitted = [], []

        def write16(address, value):
            channel = (address - bench.s['g_servo_request_us']) // 2
            current[channel] = value
            writes.append((channel, value))

        def read32(address):
            for channel, (timer, ccr, _, _) in enumerate(bench_module.SERVO_OUTPUTS):
                if address == timer + ccr:
                    return current[channel]
            return 0

        bench.t = SimpleNamespace(write16=write16, flush=lambda: None,
            read_memory_block8=lambda address, size: struct.pack('<3H', *current),
            read32=read32, is_halted=lambda: False)
        bench.monitor = SimpleNamespace(_ser=SimpleNamespace(
            write=transmitted.append, flush=lambda: None))
        bench.motor_idle = lambda: None
        self.assertEqual(bench_module.SERVO_OUTPUTS[2],
                         (bench_module.TIM16, 0x34, 8, 1))
        self.assertTrue(bench.output_is([1400, 1500, 1600]))
        self.assertFalse(bench.output_is([1400, 1500]))
        bench.request(2, 1500)
        self.assertEqual(writes[-1], (2, 1500))
        with patch.object(bench_module.time, 'sleep', return_value=None):
            bench.park()
        self.assertEqual(writes[-3:], [(0, 0), (1, 0), (2, 0)])
        self.assertEqual(bench.final_state['servo_us'], [0, 0, 0])
        self.assertEqual(bench.final_state['ccr_us'], [0, 0, 0])
        self.assertTrue(transmitted[-1].startswith(b'$STOP*'))

    def test_successful_engine_return_saves_capture_and_hashes(self):
        fake_engine = SimpleNamespace(run_closed_loop=lambda project: SimpleNamespace(
            final_status='TEST_PASSED', exit_code=0, report_path=None))
        with tempfile.TemporaryDirectory(dir=bench_module.ROOT / 'tests') as directory:
            output = Path(directory) / 'capture.json'
            with patch.object(sys, 'argv', ['bench', '--output', str(output)]), \
                 patch('serial.tools.list_ports.comports', return_value=[self.normal]), \
                 patch.object(bench_module, 'AutoDebugEngine', return_value=fake_engine), \
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench_module.main(), 0)
            self.assertEqual(output.with_suffix('.bin').read_bytes(), b'')
            self.assertTrue(output.with_suffix('.csv').read_text().startswith('I0,'))
            hashes = json.loads(output.with_suffix('.sha256.json').read_text())
            self.assertIn('tools/autodebug_servo_test.py',
                          {path.replace('\\', '/') for path in hashes})


if __name__ == '__main__':
    unittest.main()
