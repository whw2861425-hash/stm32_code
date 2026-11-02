const cs=await eda.sch_PrimitiveComponent.getAll();let count=0;
for(const p of cs.filter(c=>c.getState_ComponentType()==="netport")){
 for(const a of await eda.sch_PrimitiveAttribute.getAll(p.getState_PrimitiveId())){
  const o=JSON.parse(JSON.stringify(a));if(o.key!=="Name"||!o.valueVisible||o.y>=0)continue;
  const left=p.getState_Rotation()===180||p.getState_Y()>390;
  await eda.sch_PrimitiveAttribute.modify(a.getState_PrimitiveId(),{x:p.getState_X()+(left?-65:65),y:p.getState_Y()+2});count++;
 }
}return {count,saved:await eda.sch_Document.save(),view:await eda.dmt_EditorControl.zoomToAllPrimitives()};
