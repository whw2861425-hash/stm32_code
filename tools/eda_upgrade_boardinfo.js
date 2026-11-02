return {polylines:await eda.pcb_PrimitivePolyline.getAll(),regions:await eda.pcb_PrimitiveRegion.getAll(),layers:await eda.pcb_Layer.getAllLayers(),drc:await eda.pcb_Drc.check(false,false,true)};
