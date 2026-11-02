import json,io,contextlib,hashlib
from pathlib import Path
r=Path(__file__).resolve().parent.parent
s=json.loads((r/'eda_upgrade_sch_final.json').read_text(encoding='utf-8-sig'))['result']
source=(r/'eda_review_geometry_20261025.py').read_text(encoding='utf-8').replace('eda_components_20261025.json','eda_upgrade_sch_final.json').replace('eda_wires_20261025.json','eda_upgrade_sch_final.json').replace('eda_pins_20261025.json','eda_upgrade_sch_final.json').replace('eda_geometry_connections_20261025.txt','eda_upgrade_sch_connections_final.txt')
ns={'__file__':str(r/'eda_review_geometry_20261025.py')}
with contextlib.redirect_stdout(io.StringIO()):exec(compile(source,'eda_geometry','exec'),ns)
checks=[]
def net(ref,num,expected):
 p=next(p for p in s['pins'][ref] if p['pinNumber']==str(num));names=ns['names'][ns['find'](ns['point'](p))]
 assert expected in names,(ref,num,expected,names)
 checks.append(f'{ref}.{num} includes {expected}')
for ref,pins in {'H1':{1:'3.3V',2:'STBY',3:'PA1',4:'PA0',5:'PC3',6:'PC1',7:'PC2',8:'PC0',9:'PE9',10:'PA6',11:'PE11',12:'PA7'},'H3':{1:'PA4',2:'GND',3:'PA3',4:'PA2',5:'PD11',6:'PD9',7:'PD10',8:'PD8',9:'PB6',10:'PC6',11:'PB7',12:'PC7'},'H6':{1:'PB14',2:'VSERVO',3:'GND'},'H7':{1:'PB15',2:'VSERVO',3:'GND'},'H14':{1:'VSERVO',2:'GND'},'H15':{1:'3.3V',2:'STBY'}}.items():
 for num,value in pins.items():net(ref,num,value)
for ref,value in zip(['R3','R4','R5','R6','R7','R8','R9'],['PA0','PA1','PA2','PA3','PB14','PB15','STBY']):net(ref,1,'GND');net(ref,2,value)
for ref in ['C3','C4']:net(ref,1,'VSERVO');net(ref,2,'GND')
cs={c['designator']:c for c in s['components'] if c.get('designator')}
for ref,supplier,value in [('R1','C17408','100Ω')]+[(f'R{i}','C17414','10kΩ')for i in range(2,10)]+[('C3','C48970554','470uF'),('C4','C5137467','100nF')]:
 assert cs[ref]['supplierId']==supplier,(ref,'supplier')
 assert cs[ref]['otherProperty']['Value']==value,(ref,'value')
 checks.append(ref+' value and exact supplier identity')
assert ns['find']((640,745))!=ns['find']((700,745)),'STBY short remains'
checks.append('STBY jumper is not bypassed')
assert ns['find'](ns['labels']['VSERVO'])!=ns['find'](ns['labels']['5V']),'Servo supply joined to logic 5V'
checks.append('VSERVO separate from logic 5V')
result={'passed':True,'checks':checks,'check_count':len(checks),'scope':'geometry-derived schematic connectivity and BOM identity; not native ERC or physical testing','snapshot_sha256':hashlib.sha256((r/'eda_upgrade_sch_final.json').read_bytes()).hexdigest()}
(r/'eda_upgrade_schematic_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print('Passed',len(checks),'independent schematic checks')
