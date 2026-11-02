const d=await eda.dmt_SelectControl.getCurrentDocumentInfo();const project=await eda.dmt_Project.getCurrentProjectInfo();if(d.uuid!=="8a646aa46117f070"||project.friendlyName!=="驱动连接板_绘图前备份")throw Error("Wrong target");
const cs=await eda.sch_PrimitiveComponent.getAll();const byRef=Object.fromEntries(cs.filter(c=>c.getState_Designator()).map(c=>[c.getState_Designator(),c]));
if(byRef.H14||byRef.R3)throw Error("Upgrade components already exist; inspect before retry");
const lib="0819f05c4eef4c71ace90d822a990e87";
const r10={libraryUuid:lib,uuid:"e9c34dedae26495c91dced1a655b8614"};const r100={libraryUuid:lib,uuid:"3140f4b435ed496db8557758bbe577c7"};
const header=byRef.H8.getState_Component();const ceramic=byRef.C1.getState_Component();
async function port(net,x,y){return await eda.sch_PrimitiveComponent.createNetPort("BI",net,x,y,0,false);}
async function make(dev,ref,x,y,rot=0,uid){let c=await eda.sch_PrimitiveComponent.create(dev,x,y,undefined,rot,false,true,true);if(!c)throw Error("Create failed "+ref);c.setState_Designator(ref);if(uid)c.setState_UniqueId(uid);await c.done();return c;}
const result={replaced:[],added:[],ports:[]};
// True library replacements keep designator/unique identity; retain the existing wired nodes.
for(const [ref,dev,targets]of [["R1",r100,[[860,480],[900,480]]],["R2",r10,[[905,470],[905,430]]]]){
 const old=byRef[ref],x=old.getState_X(),y=old.getState_Y(),rot=old.getState_Rotation(),uid=old.getState_UniqueId();
 if(old.getState_Component().uuid===dev.uuid)continue;
 await eda.sch_PrimitiveComponent.delete(old.getState_PrimitiveId());const c=await make(dev,ref,x,y,rot,uid);
 const pins=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());
 for(const pin of pins){const px=Math.round(pin.getState_X()*10000)/10000,py=Math.round(pin.getState_Y()*10000)/10000;const t=targets.slice().sort((a,b)=>Math.hypot(a[0]-px,a[1]-py)-Math.hypot(b[0]-px,b[1]-py))[0];if(Math.hypot(t[0]-px,t[1]-py)>30)throw Error("Unexpected resistor pin geometry");if(Math.hypot(px-t[0],py-t[1])>0.001)await eda.sch_PrimitiveWire.create([px,py,...t]);}
 result.replaced.push(c);
}
for(const id of ["a782e892fce48227","8fca66d2cc9edb5e"]){const c=await eda.sch_PrimitiveComponent.get(id);if(c.getState_Net()!=="5V")throw Error("Unexpected servo supply");c.setState_Net("VSERVO");c.setState_Name("VSERVO");await c.done();}
// Remove only the local STBY/3.3V short; global STBY and D24A 3.3V remain distinct.
const shortPort=await eda.sch_PrimitiveComponent.get("5f94096fdf68299a");if(shortPort.getState_Net()!=="STBY")throw Error("STBY source changed");await eda.sch_PrimitiveComponent.delete(shortPort.getState_PrimitiveId());
for(const [ref,net,x]of [["R3","PWMA",90],["R4","PWMB",210],["R5","PWMC",330],["R6","PWMD",450],["R7","SERVO1",570],["R8","SERVO2",690],["R9","STBY",1020]]){
 const c=await make(r10,ref,x,200,90);const pins=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());const sorted=pins.slice().sort((a,b)=>b.getState_Y()-a.getState_Y());await port(net,sorted[0].getState_X(),sorted[0].getState_Y());await port("GND",sorted[1].getState_X(),sorted[1].getState_Y());result.added.push(c);
}
for(const [ref,dev,x,y,nets,rot]of [["H14",header,650,310,["VSERVO","GND"],0],["H15",header,930,310,["3.3V","STBY"],0],["C3",{libraryUuid:lib,uuid:"d54baaeed4f24c81a14904894411715a"},760,310,["VSERVO","GND"],0],["C4",ceramic,840,310,["VSERVO","GND"],90]]){
 const c=await make(dev,ref,x,y,rot);const pins=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());if(pins.length!==2)throw Error("Unexpected pin count "+ref);for(const pin of pins){const n=Number(pin.getState_PinNumber());await port(nets[n-1],pin.getState_X(),pin.getState_Y());}result.added.push(c);
}
result.saved=await eda.sch_Document.save();return result;
