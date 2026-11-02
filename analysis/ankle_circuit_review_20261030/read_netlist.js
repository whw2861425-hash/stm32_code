const before=await eda.dmt_SelectControl.getCurrentDocumentInfo();
if(before.uuid!=='0ef7e727636a14c5')throw Error('Wrong page');
return {before,netlist:await eda.sch_Netlist.getNetlist(),after:await eda.dmt_SelectControl.getCurrentDocumentInfo()};
