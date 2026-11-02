import json,math
from pathlib import Path
r=Path(__file__).resolve().parent.parent
def load(n):return json.loads((r/n).read_text(encoding='utf-8-sig'))['result']
base=load('eda_upgrade_pcb_pre_place.json')['lines'];cur=load('eda_upgrade_pcb_second_routed.json')['lines'];removed=set(load('eda_upgrade_pcb_placement.json')['removedCopper']);restore=[]
for l in base:
 if l['primitiveId'] in removed:continue
 ax,ay,bx,by=[l[k] for k in ('startX','startY','endX','endY')];dx,dy=bx-ax,by-ay;length=math.hypot(dx,dy)
 if length<.01:continue
 ux,uy=dx/length,dy/length;intervals=[]
 for q in cur:
  if q['layer']!=l['layer'] or (q.get('net')or'').lower()!=(l.get('net')or'').lower():continue
  cx,cy,ex,ey=[q[k] for k in ('startX','startY','endX','endY')]
  if max(abs((cx-ax)*uy-(cy-ay)*ux),abs((ex-ax)*uy-(ey-ay)*ux))>.3:continue
  s,t=sorted(((cx-ax)*ux+(cy-ay)*uy,(ex-ax)*ux+(ey-ay)*uy));s=max(0,s);t=min(length,t)
  if s<t:intervals.append((s,t))
 end=0
 for s,t in sorted(intervals)+[(length,length)]:
  if s-end>.3:restore.append(dict(net=l['net'],layer=l['layer'],startX=ax+end*ux,startY=ay+end*uy,endX=ax+s*ux,endY=ay+s*uy,lineWidth=l['lineWidth']))
  end=max(end,t)
(r/'eda_upgrade_restore_copper.json').write_text(json.dumps(restore,indent=2),encoding='utf-8')
print('Missing baseline segments',len(restore));print(json.dumps(restore,indent=2))
js='const ls='+json.dumps(restore)+';const added=[];for(const l of ls){added.push(await eda.pcb_PrimitiveLine.create(l.net,l.layer,l.startX,l.startY,l.endX,l.endY,l.lineWidth,false));}return {added,saved:await eda.pcb_Document.save()};'
(r/'tools/eda_upgrade_restore_copper.js').write_text(js,encoding='utf-8')
