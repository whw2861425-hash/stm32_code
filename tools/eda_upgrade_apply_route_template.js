const d=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(d.uuid!=="9105a00101e5f26f")throw Error("Wrong PCB");
const plan=__PLAN__;
const ls=await eda.pcb_PrimitiveLine.getAll(),vs=await eda.pcb_PrimitiveVia.getAll();const ids=new Set(plan.removeIds);
const removeLines=ls.filter(l=>ids.has(l.getState_PrimitiveId())),removeVias=vs.filter(v=>ids.has(v.getState_PrimitiveId()));
if(removeLines.length+removeVias.length!==ids.size)throw Error("Source copper changed; do not replay");
await eda.pcb_PrimitiveLine.delete(removeLines);await eda.pcb_PrimitiveVia.delete(removeVias);
const cs=await eda.pcb_PrimitiveComponent.getAll();const refs=Object.fromEntries(cs.map(c=>[c.getState_Designator(),c]));
for(const [ref,[x,y,rotation]]of Object.entries(plan.placements)){await eda.pcb_PrimitiveComponent.modify(refs[ref].getState_PrimitiveId(),{x,y,rotation});}
const added=[];for(const l of plan.lines){const c=await eda.pcb_PrimitiveLine.create(l.net,l.layer,l.startX,l.startY,l.endX,l.endY,l.lineWidth,false);added.push(c.getState_PrimitiveId());}
for(const v of plan.vias){const c=await eda.pcb_PrimitiveVia.create(v.net,v.x,v.y,v.holeDiameter,v.diameter);added.push(c.getState_PrimitiveId());}
return {added,saved:await eda.pcb_Document.save()};
