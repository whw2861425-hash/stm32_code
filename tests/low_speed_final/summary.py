import json,statistics as st
from pathlib import Path
for k in ['before','ki25','ki35']:
 r=json.loads((Path(__file__).parent/k/'report.json').read_text())
 print(k,'tx',r['sent'],'ack',r['after']['acc']-r['before']['acc'],'rx',sum(len(z['frames']) for z in r['tests']),'crc',r['crc'])
 for group in [80,25,40,150,0]:
  a=[];b=[];c=[];missing=0;peaks=[]
  for z in r['tests']:
   if group and abs(z['w'] or z['x'])!=group:continue
   s=z['start'];rows=z['rows'];last=rows[-1]
   for i,t in enumerate(last[4]):
    def ratio(row):return (row[3][i]-s[3][i])*60000/22569/t/(row[0]-s[0])
    times=[v[0]-s[0] for v in rows if (v[3][i]-s[3][i])*(1 if t>0 else -1)>=100]
    a.append(times[0] if times else 1450);missing+=not times
    b.append(ratio(last));c.append(ratio(next(v for v in rows if v[0]-s[0]>=500)))
    peaks.append(max(abs(v[5][i]) for v in rows))
  print(group,'t100',round(st.mean(a)),max(a),'miss',missing,'500ms/total',round(st.mean(c),3),round(st.mean(b),3),'peak',max(peaks))
