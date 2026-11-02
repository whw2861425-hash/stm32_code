const d=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(d.uuid!=="8a646aa46117f070")throw Error("Wrong document");
const lib="0819f05c4eef4c71ace90d822a990e87";const output=[];
const cs=await eda.sch_PrimitiveComponent.getAll();if(cs.some(c=>c.getState_Designator()==="H14"))throw Error("Already created, inspect");
for(const c of cs.filter(c=>/^R[3-9]$/.test(c.getState_Designator()||""))){c.setState_UniqueId("upgrade20261025_"+c.getState_Designator());await c.done();}
for(const [ref,uuid,x,y,nets,rot]of [["H14","4a787fa4e41549eab3f7edef3e34b34a",650,310,["VSERVO","GND"],0],["H15","4a787fa4e41549eab3f7edef3e34b34a",930,310,["3.3V","STBY"],0],["C3","d54baaeed4f24c81a14904894411715a",760,310,["VSERVO","GND"],0],["C4","398410752aa043e88420f87053bce895",840,310,["VSERVO","GND"],90]]){
 const c=await eda.sch_PrimitiveComponent.create({libraryUuid:lib,uuid},x,y,undefined,rot,false,true,true);if(!c)throw Error("Create failed "+ref);c.setState_Designator(ref);c.setState_UniqueId("upgrade20261025_"+ref);await c.done();
 const pins=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());for(const pin of pins){await eda.sch_PrimitiveComponent.createNetPort("BI",nets[Number(pin.getState_PinNumber())-1],Math.round(pin.getState_X()*10000)/10000,Math.round(pin.getState_Y()*10000)/10000,0,false);}output.push({c,pins});
}
return {output,saved:await eda.sch_Document.save()};
