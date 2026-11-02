const before=await eda.dmt_SelectControl.getCurrentDocumentInfo();
if(before.uuid!=='0ef7e727636a14c5'||before.parentProjectUuid!=='1904b210c67005776af74adb93c462c7b77318a25098a2308903c994f892fe20')throw Error('Wrong page');
const strictPassed=await eda.sch_Drc.check(true,false,false);
const details=await eda.sch_Drc.check(true,false,true);
return {capturedAt:new Date().toISOString(),before,strictPassed,details,after:await eda.dmt_SelectControl.getCurrentDocumentInfo()};
