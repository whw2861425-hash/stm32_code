if((await eda.dmt_SelectControl.getCurrentDocumentInfo()).uuid!=='0ef7e727636a14c5')throw Error('Wrong page');
return {texts:await eda.sch_PrimitiveText.getAll(),attributes:await eda.sch_PrimitiveAttribute.getAll()};
