const doc=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(doc.uuid!=="8a646aa46117f070")throw Error("Wrong schematic");
const cs=await eda.sch_PrimitiveComponent.getAll();const refs=Object.fromEntries(cs.filter(c=>c.getState_Designator()).map(c=>[c.getState_Designator(),c]));
const newPorts=cs.filter(c=>c.getState_ComponentType()==="netport"&&c.getState_Y()<370);
const byPosition=new Map(newPorts.map(c=>[`${Math.round(c.getState_X()*1000)},${Math.round(c.getState_Y()*1000)}`,c]));
for(const ref of ["R3","R4","R5","R6","R7","R8","R9","H14","H15","C3","C4"]){
 const c=refs[ref];const old=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());
 const linked=new Map(old.map(p=>[p.getState_PinNumber(),byPosition.get(`${Math.round(p.getState_X()*1000)},${Math.round(p.getState_Y()*1000)}`)]));
 let x=c.getState_X(),y=/^R/.test(ref)?250:350,rotation=c.getState_Rotation();if(ref==="C3"||ref==="C4")rotation=270;if(ref==="C4")x=875;if(ref==="H15")x=1030;
 await eda.sch_PrimitiveComponent.modify(c.getState_PrimitiveId(),{x,y,rotation});
 const fresh=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());
 for(const pin of fresh){const port=linked.get(pin.getState_PinNumber());if(!port)throw Error("Missing label "+ref);port.setState_X(Math.round(pin.getState_X()*10000)/10000);port.setState_Y(Math.round(pin.getState_Y()*10000)/10000);port.setState_Rotation(/^H/.test(ref)?180:0);await port.done();}
}
// Native V3 creates net-port Name attributes hidden; display names without altering electrical nets.
const fresh=await eda.sch_PrimitiveComponent.getAll();for(const c of fresh.filter(c=>c.getState_ComponentType()==="netport"&&(c.getState_Y()<390||["a782e892fce48227","52eeb17183d69867","8fca66d2cc9edb5e","dba9576f70729265"].includes(c.getState_PrimitiveId())))){
 const isNew=newPorts.some(p=>p.getState_PrimitiveId()===c.getState_PrimitiveId());const isServo=["a782e892fce48227","52eeb17183d69867","8fca66d2cc9edb5e","dba9576f70729265"].includes(c.getState_PrimitiveId());if(!isNew&&!isServo)continue;
 const left=c.getState_Rotation()===180||isServo;const attrs=await eda.sch_PrimitiveAttribute.getAll(c.getState_PrimitiveId());for(const a of attrs){const o=JSON.parse(JSON.stringify(a));if(o.key==="Name")await eda.sch_PrimitiveAttribute.modify(a.getState_PrimitiveId(),{x:c.getState_X()+(left?-(isServo?35:45):45),y:c.getState_Y(),rotation:0,valueVisible:true,keyVisible:false,fontSize:7,alignMode:left?8:2});}
}
await eda.sch_PrimitiveText.create(630,390,"SERVO POWER / STBY JUMPER",0,null,null,9,false,false,false,2);
await eda.sch_PrimitiveText.create(65,295,"10k PULL-DOWNS: PWM / SERVO / STBY",0,null,null,9,false,false,false,2);
return {saved:await eda.sch_Document.save(),drc:await eda.sch_Drc.check(false,false,true)};
