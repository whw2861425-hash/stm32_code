"""Plan only: route new passive branches against captured native PCB geometry."""
import json, math, heapq
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

ROOT=Path(__file__).resolve().parent.parent
def read(n): return json.loads((ROOT/n).read_text(encoding='utf-8-sig'))['result']
data=read('eda_upgrade_pcb_routed.json')
remove=set(read('eda_upgrade_pcb_routing.json')['created'])
lines=[x for x in data['lines'] if x['primitiveId'] not in remove]
vias=[]
pads=[dict(p,ref=ref) for ref,ps in data['pins'].items() for p in ps]
components={c['designator']:c for c in data['components']}
STEP=2.; X0,Y0=-1165.,-1140.; W,H=1268,1193
LAYERS=(1,2,15,16)
def pix(p): return (round((p[0]-X0)/STEP),round((p[1]-Y0)/STEP))
def real(p): return (p[0]*STEP+X0,p[1]*STEP+Y0)
def near(v): return round(v,4)
def layer_match(p,l): return p['layer'] in (12,l)
def draw_pad(draw,p,margin):
    shape=p['pad']; w,h=float(shape[1]),float(shape[2]);x,y=p['x'],p['y']
    if shape[0]=='ELLIPSE':
        # All imported round connector pads are circles.
        r=max(w,h)/2+margin; a=pix((x-r,y-r));b=pix((x+r,y+r));draw.ellipse([a,b],fill=1)
    else:
        w=w/2+margin;h=h/2+margin;a=math.radians(p.get('rotation',0));co,si=math.cos(a),math.sin(a)
        poly=[pix((x+dx*co-dy*si,y+dx*si+dy*co)) for dx,dy in [(-w,-h),(w,-h),(w,h),(-w,h)]]
        draw.polygon(poly,fill=1)
def mask(net,layer,width,all_layers=False,omit_ref=None):
    im=Image.new('1',(W,H));dr=ImageDraw.Draw(im);margin=width/2+7
    for p in pads:
        if p['ref']==omit_ref or p.get('net')==net:continue
        if all_layers or layer_match(p,layer):draw_pad(dr,p,margin)
    for l in lines:
        if l.get('net')==net or l['layer'] not in LAYERS:continue
        if all_layers or l['layer']==layer:
            a=pix((l['startX'],l['startY']));b=pix((l['endX'],l['endY']));r=l['lineWidth']/2+margin
            dr.line([a,b],fill=1,width=math.ceil(2*r/STEP)+2)
            for q in (a,b):dr.ellipse((q[0]-r/STEP,q[1]-r/STEP,q[0]+r/STEP,q[1]+r/STEP),fill=1)
    for v in vias:
        if v['net']==net:continue
        r=v['diameter']/2+margin; x,y=v['x'],v['y'];dr.ellipse([pix((x-r,y-r)),pix((x+r,y+r))],fill=1)
    arr=np.asarray(im,dtype=bool).copy();edge=math.ceil((width/2+12)/STEP)
    arr[:edge,:]=True;arr[-edge:,:]=True;arr[:,:edge]=True;arr[:,-edge:]=True
    return arr
def free(arr,p):
    x,y=pix(p);return 0<=x<W and 0<=y<H and not arr[y,x]
def shift(ref,x,y,rotation):
    c=components[ref];a=math.radians(rotation-c['rotation']);co,si=math.cos(a),math.sin(a)
    for p in pads:
        if p['ref']!=ref:continue
        dx,dy=p['x']-c['x'],p['y']-c['y'];p['x'],p['y']=near(x+co*dx-si*dy),near(y+si*dx+co*dy);p['rotation']=p.get('rotation',0)+rotation-c['rotation']
    c['x'],c['y'],c['rotation']=x,y,rotation
    placements[ref]=[x,y,rotation]
def astar(arr,start,end):
    s,t=pix(start),pix(end)
    if arr[s[1],s[0]] or arr[t[1],t[0]]: return None
    if s==t:return [start,end]
    def heur(x,y):
        dx,dy=abs(t[0]-x),abs(t[1]-y);return max(dx,dy)+.414214*min(dx,dy)
    heap=[(heur(*s),0,s)];dist={s:0.};prev={};done=set();limit=350000
    while heap:
        _,g,u=heapq.heappop(heap)
        if u in done:continue
        done.add(u)
        if u==t:
            path=[u]
            while u!=s:u=prev[u];path.append(u)
            path.reverse();out=[list(start)]
            for i in range(1,len(path)-1):
                a,b,c=path[i-1:i+2]
                if (b[0]-a[0],b[1]-a[1])!=(c[0]-b[0],c[1]-b[1]):out.append(list(real(b)))
            out.append(list(end));return out
        if len(done)>limit:break
        x,y=u
        for dx,dy,cost in [(1,0,1),(-1,0,1),(0,1,1),(0,-1,1),(1,1,1.414214),(1,-1,1.414214),(-1,1,1.414214),(-1,-1,1.414214)]:
            nx,ny=x+dx,y+dy
            if nx<0 or nx>=W or ny<0 or ny>=H or arr[ny,nx]:continue
            if dx and dy and (arr[y,nx] or arr[ny,x]):continue
            ng=g+cost
            if ng<dist.get((nx,ny),1e100):dist[nx,ny]=ng;prev[nx,ny]=u;heapq.heappush(heap,(ng+heur(nx,ny),ng,(nx,ny)))
    return None
def add_route(net,layer,path,width):
    if not path:raise RuntimeError('No path for '+net)
    for a,b in zip(path,path[1:]):
        if math.dist(a,b)<.01:continue
        l=dict(net=net,layer=layer,startX=a[0],startY=a[1],endX=b[0],endY=b[1],lineWidth=width)
        lines.append(l);new_lines.append(l)
def route(net,layer,a,b,width=10):
    arr=mask(net,layer,width)
    if not free(arr,a) or not free(arr,b):print('blocked endpoint',net,a,free(arr,a),b,free(arr,b),flush=True)
    path=astar(arr,a,b);add_route(net,layer,path,width)
def add_via(net,p):
    v=dict(net=net,x=p[0],y=p[1],holeDiameter=12,diameter=24);vias.append(v)
def cp(ref,net):
    p=next(p for p in pads if p['ref']==ref and p['net']==net);return [p['x'],p['y']]
placements={};new_lines=[]
# Polarized geometry is native; C4 is ceramic, orient VSERVO pad toward connector.
shift('C4',1185,-835,90)
shift('H14',1235,-1090,0)
for ref,preferred,rot in [('R3',(-620,150),90),('R4',(-1080,220),90),('R5',(1210,220),90),('R6',(550,230),90),('R8',(450,-600),180)]:
    candidates=sorted(((preferred[0]+dx,preferred[1]+dy) for dx in range(-120,121,10) for dy in range(-120,121,10)),key=lambda q:math.dist(q,preferred))
    base=mask('__placement__',1,4,omit_ref=ref)
    chosen=None
    original=(components[ref]['x'],components[ref]['y'],components[ref]['rotation'])
    for x,y in candidates:
        shift(ref,x,y,rot)
        valid=True
        for p in [p for p in pads if p['ref']==ref]:
            check=Image.new('1',(W,H));draw_pad(ImageDraw.Draw(check),p,5)
            if np.any(np.asarray(check,dtype=bool)&base):valid=False;break
        if valid:chosen=(x,y);break
    if not chosen:raise RuntimeError('No placement '+ref)
    print('placed',ref,chosen,flush=True)
# Power first: thicker traces, no common supply with logic 5V.
route('VSERVO',1,cp('H14','VSERVO'),[1185,-995],40)
route('VSERVO',1,[1185,-995],[1185,-895],40)
route('VSERVO',1,cp('C3','VSERVO'),cp('H14','VSERVO'),40)
route('VSERVO',1,cp('C4','VSERVO'),[1185,-895],25)
route('GND',2,cp('H14','GND'),[1285,-995],40)
route('GND',2,[1285,-995],[1285,-895],40)
print('power routed',flush=True)
# Existing plated connectors are targets; added resistor pads reach them through clear vias.
for ref,net,goal,inner in [('R3','PA0',[-756.8,246],15),('R4','PA1',[-856.8,246],15),('R5','PA2',[943.2,246],15),('R6','PA3',[843.2,246],15),('R7','PB14',[798.2,-500],15),('R8','PB15',[798.2,-400],15),('R9','STBY',cp('H15','STBY'),15)]:
    for n,target_layer,target in [(net,inner,goal),('GND',2,None)]:
        start=cp(ref,n);viamask=mask(n,1,24,all_layers=True);topmask=mask(n,1,10);innermask=mask(n,target_layer,10)
        candidates=[]
        for radius in (45,60,80,110,140):
            for angle in range(0,360,30):
                a=math.radians(angle);q=[round((start[0]+radius*math.cos(a))/2)*2,round((start[1]+radius*math.sin(a))/2)*2]
                if free(viamask,q):candidates.append(q)
        if target:candidates.sort(key=lambda q:math.dist(q,start)+math.dist(q,target))
        solved=False
        for q in candidates:
            path=astar(topmask,start,q)
            if not path:continue
            innerpath=astar(innermask,q,target) if target else None
            if target and not innerpath:continue
            add_route(n,1,path,10);add_via(n,q)
            if target:add_route(n,target_layer,innerpath,10)
            solved=True;break
        if not solved:raise RuntimeError('No branch route '+ref+' '+n)
    print('routed',ref,flush=True)
# Other plated endpoints need no extra signal vias.
route('3.3V',15,[-856.8,346],cp('H15','3.3V'))
route('STBY',15,[-756.8,346],cp('H15','STBY'))
# C4 ground reaches the plane through a clear via.
start=cp('C4','GND');vm=mask('GND',1,24,all_layers=True)
for radius in (50,70,90):
    solved=False
    for angle in range(0,360,30):
        a=math.radians(angle);q=[round((start[0]+radius*math.cos(a))/2)*2,round((start[1]+radius*math.sin(a))/2)*2]
        if not free(vm,q):continue
        path=astar(mask('GND',1,25),start,q)
        if path:add_route('GND',1,path,25);add_via('GND',q);solved=True;break
    if solved:break
if not solved:raise RuntimeError('C4 ground route')
route('GND',1,[668.2,751],[898.2,900],10)
route('GND',1,[898.2,900],[898.2,1000],10)
result=dict(removeIds=sorted(remove),placements=placements,lines=new_lines,vias=vias)
(ROOT/'eda_upgrade_route_plan.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print('PLANNED',len(new_lines),'segments',len(vias),'vias',flush=True)
