const p=await eda.dmt_Project.getCurrentProjectInfo();if(p.friendlyName!=="驱动连接板_绘图前备份")throw Error("Wrong project");
const parts={};for(const key of ["C17414","C17408","470uF 16V"]){parts[key]=await eda.lib_Device.search(key,undefined,undefined,undefined,8,1);}return parts;
