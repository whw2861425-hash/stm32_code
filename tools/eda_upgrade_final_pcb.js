const d=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(d.uuid!=="9105a00101e5f26f")throw Error("Wrong PCB");
const ss=await eda.pcb_PrimitiveString.getAll();const labels=[];for(const s of ss){const o=JSON.parse(JSON.stringify(s));if(o.text==="SERVO 5V IN"){labels.push(await eda.pcb_PrimitiveString.modify(s.getState_PrimitiveId(),{x:1235,y:-1042.5,fontSize:20}));}}
await eda.dmt_EditorControl.zoomToAllPrimitives();return {labels,saved:await eda.pcb_Document.save(),drc:await eda.pcb_Drc.check(false,false,true)};
