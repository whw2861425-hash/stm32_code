from board import *
def record():
 with session() as s:
  t=s.target
  check(verify(t)>100000 and idle(motor(t)) and not get(t,'rpi_online'),'not idle')
  data=[]
  start=time.monotonic()
  print('READY',flush=True)
  try:
   while time.monotonic()-start<50:
    q=imu(t)
    data.append(q)
    time.sleep(.018)
    if len(data)%25==0:
     check(idle(motor(t)) and not get(t,'rpi_online'),'not idle')
     if len(data)>150 and max(abs(x['yaw']-data[0]['yaw']) for x in data)>15 and abs(q['yaw']-data[0]['yaw'])<7 and max(abs(x['gx']) for x in data[-45:])<1.5:break
  finally:
   save('gyro_'+str(int(time.time())),data)
   print('idle',idle(motor(t)))
  for k in ('ms','yaw','gx','rate','age','errors','seq'):
   v=[x[k] for x in data];print(k,v[0],min(v),max(v),v[-1])
  print('acc',[statistics.mean(x['acc'][i] for x in data[:40]) for i in range(3)])
  print('timeline',[(q['ms'],round(q['yaw'],1),round(q['gx'],1)) for q in data[::18] if abs(q['gx'])>2 or abs(q['yaw']-data[0]['yaw'])>8][:36])
if __name__=='__main__':record()
