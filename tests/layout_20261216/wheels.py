from board import *
def run():
 prev=json.loads((out/'flash.json').read_text())
 check(prev['sha']==sha and prev['accepted']==8 and prev['trips']==1 and prev['offline'],'preflight')
 report={'date':str(datetime.now()),'runs':[]}
 with session() as s:
  t=s.target
  check(verify(t)==prev['verified'],'verify')
  m=motor(t)
  print('init',m['voltage_v'],m['faults'],m['time_ms'],imu(t),flush=True)
  check(idle(m) and not get(t,'rpi_online') and 10.5<m['voltage_v']<13,m)
  try:
   for i,name in enumerate(old.WHEEL_NAMES):
    for rpm in [20,-20]:
     a=motor(t)
     check(idle(a) and not get(t,'rpi_online') and 10.5<a['voltage_v']<13,a)
     r=dict(wheel=name,rpm=rpm,before=a,samples=[])
     report['runs'].append(r)
     seq=get(t,'tuning_request_seq')+1
     for key,v in [('tuning_mode',0),('tuning_channel',i),('tuning_rpm',struct.unpack('<I',struct.pack('<f',rpm))[0]),('tuning_request_seq',seq)]:
      addr,n=sy['g_'+key];check(n==4,key);t.write32(addr,v)
     start=time.monotonic()
     while time.monotonic()-start<1.55:
      time.sleep(.065)
      m=motor(t);r['samples'].append(m)
      check(not m['faults'] and get(t,'tuning_ack_seq')==seq and not get(t,'rpi_online') and m['voltage_v']>10.5,m)
      for j,w in enumerate(m['wheels']):
       dc=w['total_count']-a['wheels'][j]['total_count']
       check(w['target_rpm']==(rpm if i==j else 0) and abs(w['pwm_permille'])<250 and abs(w['filtered_rpm'])<45 and (dc*(1 if rpm>0 else -1)>=-12 if j==i else abs(dc)<12 and not w['pwm_permille']),(j,w,dc))
     z=old.stop_and_settle(t,sy,.7)
     r['after']=z
     r['delta']=[w['total_count']-a['wheels'][j]['total_count'] for j,w in enumerate(z['wheels'])]
     r['mean']=round(statistics.mean(q['wheels'][i]['filtered_rpm'] for q in r['samples'][-7:]),2)
     print(name,rpm,r['mean'],r['delta'],z['tim5_ccr'],z['faults'],flush=True)
     check(idle(z) and abs(r['mean']-rpm)<4 and r['delta'][i]*rpm>0,'phase')
     if rpm<0:time.sleep(.55)
   report['passed']=True
  finally:
   t.write32(sy['g_motor_stop_request'][0],1)
   time.sleep(.55)
   report['final']=motor(t);report['imu']=imu(t)
   save('wheels_'+str(int(time.time())),report)
   print('end',report['final']['tim5_ccr'],report['final']['faults'],report['imu'])
   check(idle(report['final']),'final')
if __name__=='__main__' and sys.argv[1:]==['lifted']:run()
