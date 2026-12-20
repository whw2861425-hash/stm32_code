from pathlib import Path
import sys, time, struct, json, hashlib, serial
from serial.tools.list_ports import comports
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
out=Path(__file__).resolve().parent
root=out.parents[1]
sys.path.insert(0,str(root/'tools'))
from rpi_link_drive import StateParser,motion_frame
name,action=sys.argv[1:]
assert action in ('read','run','flashrun')
build=out/name
hexfile=build/'TB6612.hex'
h=IntelHex(str(hexfile))
with (build/'TB6612.axf').open('rb') as f:
 e=ELFFile(f)
 sy={s.name:s['st_value'] for s in e.get_section_by_name('.symtab').iter_symbols() if s.name.startswith('g_')}
 seg=[(s['p_paddr'],s.data()) for s in e.iter_segments() if s['p_type']=='PT_LOAD' and 0x08000000<=s['p_paddr']<0x08200000]
assert sum(len(b) for a,b in seg)==len(h)>100000 and all(h.tobinstr(start=a,size=len(b))==b for a,b in seg)
port,=[p for p in comports() if p.vid==0x483 and p.pid==0x374b and p.serial_number=='002700543400000B56315933']
def pwm():return [t.read32(0x40000c34+i*4) for i in range(4)]
def motor():
 b=bytes(t.read_memory_block8(sy['g_motor_feedback'],400))
 w=[struct.unpack_from('<H2xiq18fhbb4x',b,i*96) for i in range(4)]
 return [*struct.unpack_from('<IIB',b,384)[:2],b[396],*[ [round(v[j],3) for v in w] for j in (2,3,8,21)]]
def stat():
 a=struct.unpack('<18I',bytes(t.read_memory_block8(sy['g_rtos_stats'],72)))
 return dict(m=motor(),pwm=pwm(),rtos=a,acc=t.read32(sy['g_rpi_accepted']),online=t.read8(sy['g_rpi_online']),s288=struct.unpack('<12I',bytes(t.read_memory_block8(sy['g_s288_status'],48))),volts=t.read32(sy['g_d24a_voltage_filtered_mv']))
with ConnectHelper.session_with_chosen_probe(unique_id=port.serial_number,blocking=False,target_override='stm32h743xx',connect_mode='attach',options={'frequency':4000000,'resume_on_disconnect':False}) as s:
 t=s.target
 assert t.read32(0x5c001000)&4095==0x450 and not any(pwm())
 if action=='flashrun':
  assert not any(pwm())
  t.halt()
  FileProgrammer(s,chip_erase='sector').program(str(hexfile),file_format='hex')
  t.reset_and_halt()
 for a,b in seg:
  for i in range(0,len(b),2048):
   chunk=b[i:i+2048]
   assert bytes(t.read_memory_block8(a+i,len(chunk)))==chunk,hex(a+i)
 if action=='flashrun':t.resume();time.sleep(2)
 r=dict(verified=len(h),sha=hashlib.sha256(hexfile.read_bytes()).hexdigest(),port=port.device,before=stat(),tests=[])
 print(r,flush=True)
 with serial.Serial(port.device,921600,timeout=.01,write_timeout=.1) as ser:
  parser=StateParser()
  def rx():
   return parser.feed(ser.read(ser.in_waiting),time.monotonic())
  time.sleep(.24)
  frames=rx()
  print('state',len(frames),frames[-1:] ,flush=True)
  assert len(frames)>=5 and frames[-1].stamp_ms!=frames[0].stamp_ms
  if action=='read':sys.exit()
  assert not r['before']['online'] and not any(r['before']['m'][1:3])
  seq=0
  def send(x=0,w=0):
   global seq
   ser.write(motion_frame(seq%256,int(bool(x or w)),0,x,w))
   seq+=1
  def stop():
   for _ in range(6):send();time.sleep(.02)
  try:
   stop()
   assert stat()['acc']>=r['before']['acc']+5 and not any(pwm())
   for x,w in [(0,80),(0,-80),(25,0),(-25,0),(40,0),(-40,0),(0,150),(0,-150)]:
    time.sleep(.22);rx()
    m=motor();assert not any(pwm()) and not m[1]
    z=dict(x=x,w=w,start=m,rows=[],frames=[])
    r['tests'].append(z)
    start=time.perf_counter();nxt=start
    while time.perf_counter()-start<1.45:
     if time.perf_counter()>=nxt:
      send(x,w);nxt=time.perf_counter()+.019
     a=motor();z['rows'].append(a)
     z['frames'].extend(vars(v) for v in rx())
     assert not a[1] and max(map(abs,a[6]))<190 and max(map(abs,a[5]))<45
     time.sleep(.005)
    stop()
    z['end']=motor()
    assert not any(pwm()) and not any(z['end'][1:3]) and len(z['frames'])>40
    print(x,w,z['rows'][-1],flush=True)
  finally:
   stop();time.sleep(.25)
   r.update(after=stat(),crc=parser.crc_errors,errors=parser.length_errors,sent=seq)
   (build/'report.json').write_text(json.dumps(r))
   print(r['after'],r['crc'],r['errors'],seq)
   assert not any(pwm()) and not r['after']['m'][1] and not parser.crc_errors and not parser.length_errors
