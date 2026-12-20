from swd_static import *
with session() as s:
 t=s.target
 rows=[]
 for i in range(6):
  a=snapshot(t)
  v=struct.unpack('<12I8f2h6B2xf',bytes(t.read_memory_block8(*sy['g_s288_status'])))
  a['s288']=dict(zip('tx rx crc missed uart brr hz ms error warn temp sensor volts pos ex speed torque home cmd vel cdeg target valid mode anchored armed fault reason integral'.split(),v))
  rows.append(a)
  print(a['idle'],a['state']['rpi_mode'],v[:11],v[20:])
  time.sleep(.5)
 save('monitor',rows)
