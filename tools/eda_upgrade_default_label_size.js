const ports=await eda.sch_PrimitiveComponent.getAll();let count=0;
for(const p of ports.filter(c=>c.getState_ComponentType()==="netport"&&(c.getState_Y()<390||["a782e892fce48227","52eeb17183d69867","8fca66d2cc9edb5e","dba9576f70729265"].includes(c.getState_PrimitiveId())))){
 for(const a of await eda.sch_PrimitiveAttribute.getAll(p.getState_PrimitiveId())){const o=JSON.parse(JSON.stringify(a));if(o.key!=="Name"||o.fontSize!==7)continue;
 const left=p.getState_Rotation()===180||p.getState_Y()>390;
 a.setState_FontSize(null);a.setState_X(p.getState_X()+(left?-80:45));a.setState_Y(p.getState_Y()+2);a.setState_AlignMode(3);a.setState_Rotation(0);await a.done();count++;
 }
}return {count,saved:await eda.sch_Document.save(),view:await eda.dmt_EditorControl.zoomToAllPrimitives()};
