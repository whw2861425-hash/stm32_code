import binascii
import io
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from record_mileage import decode_record,capture
from motion_command import frame

def row(payload=b'ODOM,1234,0.15,2.85,-0.785398,3.25,-0.8,10,1,1'):
    return payload+f'*{binascii.crc_hqx(payload,0xffff):04X}\r\n'.encode()

class RecordingTests(unittest.TestCase):
    def test_crc_and_values(self):
        self.assertEqual(decode_record(row())[1:3],['0.15','2.85'])
        self.assertIsNone(decode_record(row()[:-5]+b'0000\r\n'))
        self.assertIsNone(decode_record(b'\x00\x80\xff\n'))

    def test_nonfinite_invalid_flags_and_negative_distance_are_rejected(self):
        for payload in (b'ODOM,1,nan,0,0,1,0,1,0,1',b'ODOM,1,0,0,0,-1,0,1,0,1',b'ODOM,1,0,0,0,1,0,1,0,2'):
            self.assertIsNone(decode_record(row(payload)))

    def test_actual_c_producer_row(self):
        line=(Path(__file__).parent/'synthetic_csv_wire.txt').read_bytes()
        values=decode_record(line)
        self.assertIsNotNone(values)
        self.assertEqual([float(values[i]) for i in (1,2,4)],[.15,2.85,3.25])

    def test_capture_enters_and_leaves_csv_without_motion(self):
        clock=[0.0]
        class Port:
            def __init__(self):self.writes=[]
            def write(self,data):self.writes.append(data);return len(data)
            def flush(self):pass
            def readline(self,size):self.assert_size=size;clock[0]+=.1;return row()
        p=Port();dest=io.StringIO()
        count=capture(p,dest,.25,clock=lambda:clock[0],utc=lambda:'test-clock')
        self.assertEqual(count,3)
        self.assertEqual(p.writes,[frame('LOG,1'),frame('LOG,0')])
        self.assertTrue(dest.getvalue().startswith('host_utc,time_ms'))
        self.assertEqual(p.assert_size,257)

    def test_cleanup_on_read_error(self):
        class Port:
            def __init__(self):self.writes=[]
            def write(self,data):self.writes.append(data);return len(data)
            def flush(self):pass
            def readline(self,size):raise OSError('test disconnect')
        p=Port()
        with self.assertRaises(OSError):capture(p,io.StringIO(),1)
        self.assertEqual(p.writes[-1],frame('LOG,0'))

    def test_timeout_after_first_record_and_retry_only_logging_commands(self):
        clock=[0.0]
        class Port:
            writes=[]
            def write(self,data):self.writes.append(data);return len(data)
            def flush(self):pass
            def readline(self,size):
                clock[0]+=.1
                return row() if clock[0]<.15 else b''
        p=Port();dest=io.StringIO()
        with self.assertRaisesRegex(TimeoutError,'Mileage stream timeout'):
            capture(p,dest,0,clock=lambda:clock[0],idle_timeout=1)
        self.assertIn('3.25',dest.getvalue())
        self.assertGreater(p.writes.count(frame('LOG,1')),1)
        self.assertTrue(all(w in (frame('LOG,1'),frame('LOG,0')) for w in p.writes))

    def test_no_rows_is_an_error_even_for_short_capture(self):
        clock=[0.0]
        class Port:
            def write(self,data):return len(data)
            def flush(self):pass
            def readline(self,size):clock[0]+=.1;return b''
        with self.assertRaisesRegex(TimeoutError,'No valid mileage records'):
            capture(Port(),io.StringIO(),.2,clock=lambda:clock[0])

    def test_cleanup_failure_does_not_hide_read_error_and_flushes_csv(self):
        class Port:
            def write(self,data):
                if data==frame('LOG,0'):raise OSError('cleanup failed')
                return len(data)
            def flush(self):pass
            def readline(self,size):raise OSError('original disconnect')
        class Destination(io.StringIO):
            flushed=False
            def flush(self):self.flushed=True;super().flush()
        dest=Destination()
        with self.assertRaisesRegex(OSError,'original disconnect'):capture(Port(),dest,1)
        self.assertTrue(dest.flushed)

    def test_cleanup_failure_is_reported_on_otherwise_successful_capture(self):
        clock=[0.0]
        class Port:
            def write(self,data):return 0 if data==frame('LOG,0') else len(data)
            def flush(self):pass
            def readline(self,size):clock[0]+=.1;return row()
        with self.assertRaisesRegex(OSError,'Short LOG disable write'):
            capture(Port(),io.StringIO(),.1,clock=lambda:clock[0])

    def test_invalid_idle_timeout(self):
        for timeout in (0,-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):capture(None,io.StringIO(),1,idle_timeout=timeout)

if __name__=='__main__':unittest.main()
