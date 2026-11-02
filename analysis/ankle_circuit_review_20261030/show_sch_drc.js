if((await eda.dmt_SelectControl.getCurrentDocumentInfo()).uuid!=='0ef7e727636a14c5')throw Error('Wrong page');
return {details:await eda.sch_Drc.check(true,true,true)};
