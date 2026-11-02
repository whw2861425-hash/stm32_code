const p=await eda.dmt_Project.getCurrentProjectInfo(),d=await eda.dmt_SelectControl.getCurrentDocumentInfo();if(p.friendlyName!=="驱动连接板_绘图前备份"||d.uuid!=="9105a00101e5f26f")throw Error("Wrong target");
const cs=await eda.pcb_PrimitiveComponent.getAll();const byRef=Object.fromEntries(cs.map(c=>[c.getState_Designator(),c]));
const plan={R1:[156.75,-715,180],R2:[71.75,-875,180],R3:[-600,240,90],R4:[-1000,246,90],R5:[1120,246,90],R6:[680,246,90],R7:[450,-1070,0],R8:[1040,-600,180],R9:[-550,350,0],H14:[1000,-1090,0],H15:[-600,500,0],C3:[680,-850,90],C4:[1185,-1060,90]};
for(const [ref,[x,y,rotation]]of Object.entries(plan)){if(!byRef[ref])throw Error("Missing "+ref);await eda.pcb_PrimitiveComponent.modify(byRef[ref].getState_PrimitiveId(),{x,y,rotation});}
const ids=["0d3fd2f9a4c867dd","1a87f9be6154fa9b","3a07781533eede2b","a413542882fd8699","00c4f787797fee28","75d6cc2165afe970","6ddcab392baa2cdf"];
const actual=await eda.pcb_PrimitiveLine.getAll();const selected=actual.filter(c=>ids.includes(c.getState_PrimitiveId()));if(selected.length!==7)throw Error("Copper source changed");await eda.pcb_PrimitiveLine.delete(selected);
return {moved:Object.keys(plan),removedCopper:ids,saved:await eda.pcb_Document.save()};
