const before=await eda.dmt_SelectControl.getCurrentDocumentInfo();
if(before.uuid!=='0ef7e727636a14c5')throw Error('Wrong page');
const components=await eda.sch_PrimitiveComponent.getAll();
const pins={};
for(const c of components.filter(c=>c.getState_Designator()))pins[c.getState_Designator()]=await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId());
return {before,pins,after:await eda.dmt_SelectControl.getCurrentDocumentInfo()};
