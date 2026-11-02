if((await eda.dmt_SelectControl.getCurrentDocumentInfo()).uuid!=='0ef7e727636a14c5')throw Error('Wrong page');
const file=await eda.sch_ManufactureData.getSvgFile('ankle_schematic.svg');
if(!file)throw Error('SVG export unavailable');
return {name:file.name,type:file.type,size:file.size,text:await file.text()};
