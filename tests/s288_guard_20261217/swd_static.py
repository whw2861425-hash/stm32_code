from pathlib import Path
import time,sys,hashlib,struct,json,math,statistics
from datetime import datetime
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer


out=Path(__file__).resolve().parent
root=out.parents[1]
sys.path[:0]=[str(root/'tools'),str(root/'tests/chassis_lifted_20261206')]

import run_lifted_chassis_test as old
old.WHEEL_NAMES=('A_FL','B_RL','C_RR','D_FR')
build=root/'MDK-ARM/TB6612'
hexfile=build/'TB6612.hex'
sha=hashlib.sha256(hexfile.read_bytes()).hexdigest()
uid='002700543400000B56315933'
def check(ok,msg):
 if not ok: raise RuntimeError(str(msg))
check(sha=='efe3c9fce0f8bc7a3825b7d9e6d5986f7dc34461a990f6aeff79eec0e96035d3','HEX mismatch')
with (build/'TB6612.axf').open('rb') as f:
 elf=ELFFile(f)
 sy={x.name:(x['st_value'],x['st_size']) for x in elf.get_section_by_name('.symtab').iter_symbols() if x.name in ('start_event','sent_event','start_last_ms','tx_buffer') or x.name.startswith('g_')}
 segs=[(x['p_paddr'],x.data()) for x in elf.iter_segments() if x['p_type']=='PT_LOAD' and 0x08000000<=x['p_paddr']<0x08200000]
check(sum(len(x) for _,x in segs)>100000 and all(sy[k][1]==n for k,n in [('g_motor_feedback',400),('g_imu_sample',152),('g_odometry_feedback',88)]),'AXF')
from intelhex import IntelHex
h=IntelHex(str(hexfile))
check(all(h.tobinstr(start=a,size=len(b))==b for a,b in segs) and len(h)==sum(len(b) for a,b in segs),'hex/axf mismatch')
check(sy['g_s288_status'][1]==96,'status layout')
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
def snapshot(t):
 m=motor(t)
 pins={}
 for name,base,pin in [('K1',0x58021000,3),('K2',0x58020800,5),('D1',0x58020400,2),('D2',0x58021000,8),('D3',0x58021000,10),('D4',0x58021000,12)]:
  pins[name]=[t.read32(base)>>2*pin&3,t.read32(base+12)>>2*pin&3,t.read32(base+16)>>pin&1]
 return dict(motor=m,idle=idle(m),pins=pins,imu=imu(t),servo=[t.read32(a) for a in (0x40001834,0x40001838,0x40000040)],magnet=t.read32(0x58021014)>>14&1,events={k:t.read32(sy[k][0]) for k in ('start_event','sent_event','start_last_ms')},state={k:get(t,k) for k in ('rpi_mode','rpi_online','rpi_accepted','uart1_tx_errors','uart1_tx_timeouts','arm_state') if 'g_'+k in sy})
if __name__=='__main__':
 check(sys.argv[1] in ('flash','read'),'action')
 with session() as s:
  t=s.target
  r=dict(sha=sha,probe=uid,date=str(datetime.now()),chip=hex(t.read32(0x5c001000)))
  check(int(r['chip'],16)&0xfff==0x450,r)
  check(not any(t.read32(0x40000c34+4*i) for i in range(4)),'PWM not idle')
  if sys.argv[1]=='flash':
   t.halt()
   FileProgrammer(s,chip_erase='sector').program(str(hexfile),file_format='hex')
   t.reset_and_halt()
   r['verified']=verify(t)
   print(r,flush=True)
   t.resume()
   time.sleep(3)
  r['samples']=[]
  for i in range(3):
   a=snapshot(t)
   v=struct.unpack('<12I8f2h6B2xf',bytes(t.read_memory_block8(*sy['g_s288_status'])))
   a['s288']=dict(zip('tx rx crc missed uart brr hz ms error warn temp sensor volts pos ex speed torque home cmd vel cdeg target valid mode anchored armed fault reason integral'.split(),v))
   print(a['s288'])
   r['samples'].append(a)
   print({k:v for k,v in a.items() if k!='motor'},flush=True)
   save('swd_'+sys.argv[1],r)
   check(a['idle'] and not a['state']['rpi_mode'],a['motor'])
   time.sleep(.6)

