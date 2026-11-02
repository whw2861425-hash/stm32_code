const project=await eda.dmt_Project.getCurrentProjectInfo();
const before=await eda.dmt_SelectControl.getCurrentDocumentInfo();
if(project.uuid!=='1904b210c67005776af74adb93c462c7b77318a25098a2308903c994f892fe20'||before.uuid!=='0ef7e727636a14c5')throw Error('Unexpected project/page');
const components=await eda.sch_PrimitiveComponent.getAll();
const wires=await eda.sch_PrimitiveWire.getAll();
const after=await eda.dmt_SelectControl.getCurrentDocumentInfo();
if(after.uuid!==before.uuid||after.parentProjectUuid!==before.parentProjectUuid)throw Error('Context changed');
return {capturedAt:new Date().toISOString(),project,before,after,components,wires};
