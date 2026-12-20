from board import *
with session() as s:
 t=s.target
 check(verify(t)>100000 and idle(motor(t)) and not get(t,'rpi_online'),'idle')
 port,=[p.device for p in comports() if p.serial_number==uid and p.vid==0x483]
 with serial.Serial(port,921600,timeout=.01,write_timeout=.2) as ser:
  ser.reset_input_buffer()
  p=StateParser();raw=bytearray();states=[]
  n=get(t,'rpi_accepted');w=get(t,'rpi_watchdog_trips')
  for i in range(36):
   if 4<=i<24:ser.write(stop_frame(i))
   time.sleep(.05)
   x=ser.read(ser.in_waiting or 1);raw.extend(x);states.extend(p.feed(x,time.monotonic()))
   if i==23:online=get(t,'rpi_online')
  r=dict(frames=len(states),crc=p.crc_errors,length=p.length_errors,accepted=get(t,'rpi_accepted')-n,online=online,trips=get(t,'rpi_watchdog_trips')-w,offline=not get(t,'rpi_online'),idle=idle(motor(t)))
  print(r);save('stop_repeat',r);(out/'stop_repeat.bin').write_bytes(raw)
  check(online and r['offline'] and r['trips']==1 and r['accepted']==20 and r['idle'] and not p.crc_errors and not p.length_errors and len(states)>75,'link')
