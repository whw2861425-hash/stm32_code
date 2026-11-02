const doc=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(doc.uuid!=="9105a00101e5f26f")throw Error("Wrong PCB");
const cs=await eda.pcb_PrimitiveComponent.getAll(),refs=Object.fromEntries(cs.map(c=>[c.getState_Designator(),c]));
const pads={};for(const ref of ["R3","R4","R5","R6","R7","R8","R9","C3","C4","H14","H15"]){pads[ref]=(await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(refs[ref].getState_PrimitiveId())).map(p=>JSON.parse(JSON.stringify(p)));}
const created=[];function pt(p){return [Math.round(p.x*10000)/10000,Math.round(p.y*10000)/10000];}function pad(ref,net){const p=pads[ref].find(p=>p.net===net);if(!p)throw Error("Missing pad "+ref+" "+net);return p;}
async function route(net,layer,points,width=10){for(let i=1;i<points.length;i++){const a=points[i-1],b=points[i];if(Math.hypot(a[0]-b[0],a[1]-b[1])<0.001)continue;const l=await eda.pcb_PrimitiveLine.create(net,layer,...a,...b,width,false);created.push(l.getState_PrimitiveId());}}
async function via(net,point){const v=await eda.pcb_PrimitiveVia.create(net,...point,12,24);created.push(v.getState_PrimitiveId());}
for(const [ref,net,signalVia,path,groundVia]of [
 ["R3","PA0",[-600,320],[[-680,320],[-710,290],[-710,246],[-756.8,246]],[-550,200.65]],
 ["R4","PA1",[-1000,325],[[-950,325],[-910,285],[-910,246],[-856.8,246]],[-1050,206.65]],
 ["R5","PA2",[1120,325],[[1070,325],[1030,285],[1030,246],[943.2,246]],[1170,206.65]],
 ["R6","PA3",[680,325],[[730,325],[770,285],[770,246],[843.2,246]],[630,206.65]],
 ["R7","PB14",[530,-1070],[[565,-1035],[615,-985],[615,-945]],[370,-1070]],
 ["R8","PB15",[960,-600],[[945,-600]],[1120,-600]],
 ["R9","STBY",[-470,350],[[-470,420],[-550,500]],[-630,350]]
]){
 await route(net,1,[pt(pad(ref,net)),signalVia]);await via(net,signalVia);await route(net,net.startsWith("PA")?15:net==="STBY"?2:16,[signalVia,...path]);
 await route("GND",1,[pt(pad(ref,"GND")),groundVia]);await via("GND",groundVia);
}
await route("3.3V",1,[[-856.8,346],[-900,389.2],[-900,450],[-850,500],pt(pad("H15","3.3V"))]);
await route("STBY",2,[[-756.8,346],[-700,346],[-550,496],pt(pad("H15","STBY"))]);
await route("VSERVO",1,[pt(pad("H14","VSERVO")),[950,-1040],[995,-995],[1185,-995],[1185,-895]],40);
await route("VSERVO",1,[pt(pad("C3","VSERVO")),[680,-980],[740,-1040],[950,-1040]],40);
await route("VSERVO",1,[pt(pad("C4","VSERVO")),[1185,-995]],25);
await route("GND",1,[pt(pad("C4","GND")),[1245,pt(pad("C4","GND"))[1]]],25);await via("GND",[1245,pt(pad("C4","GND"))[1]]);
await route("GND",2,[pt(pad("H14","GND")),[1285,-1090],[1285,-995],[1285,-895]],40);
await eda.pcb_PrimitiveString.create(3,1000,-1035,"SERVO 5V IN","default",25,4,5,0,false,0,false,false);
await eda.pcb_PrimitiveString.create(3,-600,560,"STBY EN","default",25,4,5,0,false,0,false,false);
return {created,saved:await eda.pcb_Document.save()};
