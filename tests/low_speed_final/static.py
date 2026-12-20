from pathlib import Path
import sys
assert sys.argv[1:]==['ki35','read']
exec(Path(__file__).with_name('bench.py').read_text().split("  time.sleep(.24)")[0]+"""
  time.sleep(.35)
  old=rx()
  r.update(initial_count=len(old),initial_crc=parser.crc_errors,initial_stamps=[v.stamp_ms for v in old])
  ser.reset_input_buffer()
  parser=StateParser()
  frames=[]
  start=time.monotonic()
  while time.monotonic()-start<5:
   frames.extend(rx());time.sleep(.008)
  r.update(after=stat(),crc=parser.crc_errors,errors=parser.length_errors,received=len(frames),gaps=sum((v.seq-u.seq)%256!=1 for u,v in zip(frames,frames[1:])),first=vars(frames[0]),last=vars(frames[-1]))
  print(r)
  r['frames']=[vars(v) for v in frames]
  (build/'static.json').write_text(json.dumps(r))
  assert not any(pwm()) and not any(r['after']['m'][1:3]) and len(frames)>230 and not r['crc'] and not r['errors']
""")
