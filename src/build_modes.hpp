// Part of MapEditor. The workspace survives changes of tool. A mode switch
// swaps only editing preferences, never scene geometry, physics or undo.
 bool construction;
 struct Workspace {
  Paint ink;
  V meters;
  float wall,edge;
  int level,radius,height,align;
  bool density,round,mirrorX,mirrorZ,onSurface,slice,replace,atHeight,strict,autoHeight,keepAxes;
 } workspaces[2];

 void rememberWorkspace(const Scene& s,bool density){
  commitDimensions(s,density);
  rememberTool(density);
  workspaces[construction]={brush,meters,wallMM,s.dims.edge,level,radius,height,alignMode,
    density,round,mirrorX,mirrorZ,onSurface,slice,replace,atHeight,strict,autoHeight,keepAxes};
 }

 void switchWorkspace(const Scene& s,bool parts,bool& density){
  if(parts==construction)return;
  cancel();
  bool selectionTool=tool==SELECT&&selection.active;
  rememberWorkspace(s,density);
  construction=parts;
  // A layer-based selection must keep the same objects even after the
  // layer controls disappear. The mode switch is not a new selection.
  if(selectionTool&&!explicitSet){
   for(int i=0;i<s.n;i++)picked[i]=selected(s,i);
   explicitSet=true;
  }
  tool=selectionTool?SELECT:BRUSH;
  if(!selectionTool)clearSelection();
  screenMode=true;groupTool=handleMode=0;
  propShift={};aligned=flushRow=false;
  const auto& w=workspaces[parts];
  bool saved=w.ink.kg>0;
  radius=saved?w.radius:0;height=saved?w.height:1;
  round=!saved||w.round;mirrorX=saved&&w.mirrorX;mirrorZ=saved&&w.mirrorZ;
  replace=saved&&w.replace;strict=saved&&w.strict;
  slice=!parts&&saved&&w.slice;level=(!parts&&saved)?w.level:0;
  onSurface=parts||!saved||w.onSurface;atHeight=parts&&saved&&w.atHeight;
  alignMode=saved?w.align:0;
  autoHeight=!saved||w.autoHeight;keepAxes=saved&&w.keepAxes;
  density=!saved||w.density;
  if(!saved){
   brush=palette[0].paint;
   brush.kg=densities[0]*paintVolume(brush,s.dims.edge);
   if(parts)memberDefaults(s,BEAM);
   return;
  }
  brush=w.ink;
  if(parts){
   meters=w.meters;wallMM=w.wall;
   resizeBar(s,false);syncSize(s);
  }else if(density&&w.edge!=s.dims.edge){
   float ratio=s.dims.edge/w.edge;
   brush.kg=clamp(brush.kg*ratio*ratio*ratio,.000001f,1.e9f);
  }
  if(brush.recipe){
   if(s.recipes.has(brush.recipe)&&s.recipes.get(brush.recipe).surface.kind==brush.surface.kind){
    auto& r=s.recipes.get(brush.recipe);
    brush.surface=r.surface;
    if(density)brush.kg=clamp(r.rho*paintVolume(brush,s.dims.edge),.000001f,1.e9f);
   }else brush.recipe=0;
  }
 }
 // The eyedropper can sample the other workspace without replacing
 // the active shape, its local dimensions, or the current workspace.
 bool sampleBrush(const Scene& s,int i){
  Paint sample=s.paint(i);
  bool whole=(sample.form==CUBOID)==construction&&!sample.part;
  if(whole){
   brush=sample;brush.shift={};brush.orientation={};brush.mitre={};
   if(construction)syncSize(s);
  }else brush=paintWithMaterial(s,brush,sample);
  return whole;
 }
