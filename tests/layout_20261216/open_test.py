from board import *
def run():
 with (build/'TB6612.axf').open('rb') as f:
  base,=[x['st_value'] for x in ELFFile(f).get_section_by_name('.symtab').iter_symbols() if x.name=='control' and x['st_size']==744]
 with session() as s:
  t=s.target
  check(verify(t)>100000,'verify')
  m=motor(t);check(idle(m) and 10.5<m['voltage_v']<13 and not get(t,'rpi_online'),m)
  def cfg(i):return bytes(t.read_memory_block8(base+i*16,16))
  def put(i,data):
   seq=get(t,'motor_config_seq')+1
   t.write_memory_block8(sy['g_motor_config_request'][0],list(data))
   t.write32(sy['g_motor_config_channel'][0],i)
   t.write32(sy['g_motor_config_seq'][0],seq)
   time.sleep(.045)
   check(get(t,'motor_config_ack')==seq and cfg(i)[:15]==data[:15],'config')
  orig=[cfg(i) for i in range(4)]
  r=dict(date=str(datetime.now()),sha=sha,config=[struct.unpack('<fffhbx',a) for a in orig],samples=[])
  print(r,flush=True)
  check(all(c[3]==1000 for c in r['config']),'limits')
  try:
   for i,a in enumerate(orig):put(i,a[:12]+struct.pack('<h',100)+a[14:])
   check(idle(motor(t)) and not get(t,'rpi_online'),'busy')
   t.write32(sy['g_test_request'][0],1)
   start=time.monotonic()
   while time.monotonic()-start<12:
    time.sleep(.055)
    m=motor(t);state=get(t,'test_state');ch=get(t,'test_current_motor')
    r['samples'].append([state,ch,m])
    check(not m['faults'] and m['voltage_v']>10.5 and not get(t,'rpi_online') and state!=5 and all(abs(w['pwm_permille'])<=100 and abs(w['filtered_rpm'])<60 for w in m['wheels']),m)
    if state==4:break
   check(state==4,'timeout')
   for k in ['forward','reverse']:r[k]=struct.unpack('<4q',bytes(t.read_memory_block8(*sy['g_test_'+k+'_ticks'])))
   r['flags']=list(t.read_memory_block8(*sy['g_test_result_flags']))
   print(r['forward'],r['reverse'],r['flags'])
  finally:
   z=old.stop_and_settle(t,sy,.6)
   r['final']=z
   if idle(z):
    for i,a in enumerate(orig):put(i,a)
   r['restored']=all(cfg(i)==orig[i] for i in range(4))
   print('end',z['tim5_ccr'],z['faults'],r['restored'])
   save('open_'+str(int(time.time())),r)
   check(idle(z) and r['restored'],'stop')
if __name__=='__main__' and sys.argv[1:]==['lifted']:run()
