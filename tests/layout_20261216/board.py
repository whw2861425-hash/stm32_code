from pathlib import Path
import time,sys,hashlib,struct,json,math,statistics
from datetime import datetime
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer
from serial.tools.list_ports import comports
import serial
out=Path(__file__).resolve().parent
root=out.parents[1]
sys.path[:0]=[str(root/'tools'),str(root/'tests/chassis_lifted_20261206')]
from rpi_link_drive import StateParser,stop_frame
import run_lifted_chassis_test as old
old.WHEEL_NAMES=('A_FL','B_RL','C_RR','D_FR')
build=root/'MDK-ARM/TB6612'
hexfile=build/'TB6612.hex'
sha=hashlib.sha256(hexfile.read_bytes()).hexdigest()
uid='002700543400000B56315933'
def check(ok,msg):
 if not ok: raise RuntimeError(str(msg))
check(sha=='64cc195154ff96a0fd45d87b29bbced25ec2f225ba45955764bb1e5615c6df57','HEX mismatch')
with (build/'TB6612.axf').open('rb') as f:
 elf=ELFFile(f)
 sy={x.name:(x['st_value'],x['st_size']) for x in elf.get_section_by_name('.symtab').iter_symbols() if x.name.startswith('g_')}
 segs=[(x['p_paddr'],x.data()) for x in elf.iter_segments() if x['p_type']=='PT_LOAD' and 0x08000000<=x['p_paddr']<0x08200000]
check(sum(len(x) for _,x in segs)>100000 and all(sy[k][1]==n for k,n in [('g_motor_feedback',400),('g_imu_sample',152),('g_odometry_feedback',88)]),'AXF')
def session():
 return ConnectHelper.session_with_chosen_probe(unique_id=uid,blocking=False,target_override='stm32h743xx',connect_mode='attach',options={'frequency':4000000,'resume_on_disconnect':False})
def verify(t):
 for base,data in segs:
  for i in range(0,len(data),2048):
   b=data[i:i+2048]
   check(bytes(t.read_memory_block8(base+i,len(b)))==b,hex(base+i))
 return sum(len(x) for _,x in segs)
def get(t,k):
 a,n=sy['g_'+k]
 return {1:t.read8,2:t.read16,4:t.read32}[n](a)
def motor(t):return old.read_motor(t,sy)
def idle(m):return not any(m['tim5_ccr']) and not m['mode'] and not m['faults'] and all(not w['target_rpm'] for w in m['wheels'])
def imu(t):
 def read(k,fmt):return struct.unpack(fmt,bytes(t.read_memory_block8(*sy[k])))
 v=read('g_imu_sample','<13d4h9I3B1x')
 o=read('g_odometry_feedback','<3dIB3x5d4I')
 return dict(ms=o[3],acc=v[:3],gx=math.degrees(v[3]),yaw=math.degrees(o[2]),rate=math.degrees(o[7]),flags=o[11],age=o[10],mask=v[26],seq=v[20],errors=get(t,'imu_rx_errors'))
def save(name,r):
 (out/(name+'.json')).write_text(json.dumps(r,indent=2),encoding='utf8')
def flash():
 ports=[p.device for p in comports() if p.serial_number==uid and p.vid==0x483 and p.pid==0x374b]
 check(len(ports)==1,ports)
 r=dict(sha=sha,probe=uid,port=ports[0],date=str(datetime.now()))
 with session() as s:
  t=s.target
  r['id']=hex(t.read32(0x5c001000))
  check(int(r['id'],16)&0xfff==0x450,r)
  check(not any(t.read32(0x40000c34+4*i) for i in range(4)),'PWM not idle')
  print(r,flush=True)
  t.halt()
  FileProgrammer(s,chip_erase='sector').program(str(hexfile),file_format='hex')
  t.reset_and_halt()
  r['verified']=verify(t)
  print('verified',r['verified'],flush=True)
  save('flash',r)
  with serial.Serial(ports[0],921600,timeout=.01,write_timeout=.2) as ser:
   ser.reset_input_buffer()
   t.resume()
   parser=StateParser()
   states=[]; raw=bytearray()
   start=time.monotonic()
   def collect(d):
    end=time.monotonic()+d
    while time.monotonic()<end:
     x=ser.read(ser.in_waiting or 1)
     raw.extend(x)
     states.extend(parser.feed(x,time.monotonic()-start))
   collect(3)
   r['pre']=motor(t)
   r['imu']=imu(t)
   print(r['pre'],r['imu'],len(states),flush=True)
   check(idle(r['pre']) and not get(t,'rpi_online') and len(states)>5,'preflight')
   n=get(t,'rpi_accepted'); w=get(t,'rpi_watchdog_trips')
   for i in range(8):
    ser.write(stop_frame(70+i));collect(.05)
   r['accepted']=get(t,'rpi_accepted')-n
   r['online']=get(t,'rpi_online')
   collect(.35)
   r.update(trips=get(t,'rpi_watchdog_trips')-w,offline=not get(t,'rpi_online'),frames=len(states),crc=parser.crc_errors,length=parser.length_errors,final=motor(t),last=vars(states[-1]))
   (out/'stop.bin').write_bytes(raw)
   save('flash',r)
   print(r)
   check(r['accepted']==8 and r['online'] and r['trips']==1 and r['offline'] and not r['crc'] and not r['length'] and idle(r['final']),'STOP/timeout')
if __name__=='__main__' and sys.argv[1:]==['flash']:flash()


