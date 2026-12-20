import json,sys,statistics as st
from pathlib import Path
for name in sys.argv[1:]:
 r=json.loads((Path(__file__).parent/name/'report.json').read_text())
 allv=[]
 for z in r['tests']:
  rows=z['rows'];init=z['start']
  for i in range(4):
   target=rows[-1][4][i];sign=1 if target>0 else -1
   def delta(a):return (a[3][i]-init[3][i])*sign
   t=next((a for a in rows if delta(a)>=100),rows[-1])
   end=[a[5][i]*sign for a in rows if a[0]-init[0]>950]
   allv.append([t[0]-init[0],abs(t[6][i]),round(delta(rows[-1])*60000/22569/(rows[-1][0]-init[0])/abs(target),2),round(max(a[5][i]*sign for a in rows),1),round(st.mean(abs(x-abs(target)) for x in end),2)])
  print(name,z['x'],z['w'],*allv[-4:])
 print('mean',*[round(st.mean(v),2) for v in zip(*allv)],'max',*[max(v) for v in zip(*allv)])
