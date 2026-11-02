const d=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(d.uuid!=="8a646aa46117f070")throw Error("Wrong schematic");const bindings=__BINDINGS__;
let cs=await eda.sch_PrimitiveComponent.getAll();let refs=Object.fromEntries(cs.filter(c=>c.getState_Designator()).map(c=>[c.getState_Designator(),c]));
for(const [ref,x]of [["C3",760],["C4",875]]){await eda.sch_PrimitiveComponent.modify(refs[ref].getState_PrimitiveId(),{x,y:350,rotation:270});}
const results=[];
for(const b of bindings){
 const pins=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(refs[b.ref].getState_PrimitiveId());const pin=pins.find(p=>p.getState_PinNumber()===b.number);const x=Math.round(pin.getState_X()*10000)/10000,y=Math.round(pin.getState_Y()*10000)/10000;
 let p=await eda.sch_PrimitiveComponent.get(b.portId);const rot=b.ref.startsWith("R")?0:180;if(p.getState_Rotation()!==rot){p.setState_Rotation(rot);await p.done();p=await eda.sch_PrimitiveComponent.get(b.portId);}
 p.setState_X(x);p.setState_Y(y);await p.done();p=await eda.sch_PrimitiveComponent.get(b.portId);
 if(Math.abs(p.getState_X()-x)>.01||Math.abs(p.getState_Y()-y)>.01)throw Error("Port coordinate mismatch "+b.ref+"."+b.number);
 const attrs=await eda.sch_PrimitiveAttribute.getAll(b.portId);for(const a of attrs){const o=JSON.parse(JSON.stringify(a));if(o.key==="Name")await eda.sch_PrimitiveAttribute.modify(a.getState_PrimitiveId(),{x:x+(rot===180?-45:45),y,rotation:0,valueVisible:true,keyVisible:false,fontSize:7,alignMode:rot===180?8:2});}
 results.push({ref:b.ref,pin:b.number,net:p.getState_Net(),x,y});
}
for(const id of ["a782e892fce48227","52eeb17183d69867","8fca66d2cc9edb5e","dba9576f70729265"]){const p=await eda.sch_PrimitiveComponent.get(id);for(const a of await eda.sch_PrimitiveAttribute.getAll(id)){if(JSON.parse(JSON.stringify(a)).key==="Name")await eda.sch_PrimitiveAttribute.modify(a.getState_PrimitiveId(),{x:p.getState_X()-35,y:p.getState_Y(),rotation:0,valueVisible:true,keyVisible:false,fontSize:7,alignMode:8});}}
return {results,saved:await eda.sch_Document.save()};
