// Part of MapEditor. The anchor is an address for old grid tools and map
// files. A continuous position is independent of the address chosen here.
 int anchors[mapVolume];
 bool freePlan,placingFree,movingXZ;
 V grip,moveDelta;
 int moveAxis;
 float gripPosition;
 bool inSlice(const Scene& s,int i)const{
  if(!slice)return true;
  auto box=envelope(s.home[i],s.paint(i));
  return box.center.y-box.half.y+fitTolerance<(level+1)*pitch;
 }
 int replacement;
 bool floatingStamp()const{
  if(tool==STAMP&&(!replace||construction))for(int i=0;i<copied;i++)
   if(clipboard[i].ink.shifted()||clipboard[i].ink.form==CUBOID)return true;
  return false;
 }
 // Rotate in local grid coordinates before fitting the entire selection
 // to the pointer. Relative offsets, gaps and connections stay unchanged.
 void stampItem(int i,Cell base,Cell& dst,Paint& ink)const{
  Cell p=clipboard[i].offset;
  ink=clipboard[i].ink;ink.part=rotatedPart(ink.part,turns);
  for(int r=0;r<turns;r++){
   p={-p.z-footprint(ink).z+1,p.y,p.x};
   ink.yaw();
  }
  dst={base.x+p.x,base.y+p.y,base.z+p.z};
 }
 V stampShift(const Scene& s,Cell base,V cursor)const{
  V lo={},hi={};
  for(int i=0;i<copied;i++){
   Cell c;Paint p;stampItem(i,base,c,p);
   auto b=envelope(position(c,s.phase),p);
   V a=b.center-b.half,z=b.center+b.half;
   lo=i?V{minv(lo.x,a.x),minv(lo.y,a.y),minv(lo.z,a.z)}:a;
   hi=i?V{maxv(hi.x,z.x),maxv(hi.y,z.y),maxv(hi.z,z.z)}:z;
  }
  return cursor-(lo+hi)*.5f+directionOf(normal+1)*(component(hi-lo,normal+1)*(.5f*faceSide));
 }
 bool continuous()const{
  return onSurface&&(placingBar()||(tool==FIXTURE&&object>=5)||
    (tool==BRUSH&&brush.form&&!radius&&height==1&&!mirrorX&&!mirrorZ));
 }
 // A separate memory for each catalogue entry. Metres and millimetres
 // stay stable if the map has a different scale on the next visit.
 struct ToolMemory {Paint ink;V meters;float wall;bool density;};
 ToolMemory tools[TUBE+1];
 void rememberTool(bool byDensity){
  if(placingBar())tools[brush.member.kind]={brush,meters,wallMM,byDensity};
 }
 bool recallTool(const Scene& s,int kind,bool& byDensity){
  auto& memory=tools[kind];
  if(!memory.ink.kg)return false;
  cancel();tool=BRUSH;clearSelection();construction=true;onSurface=true;
  meters=memory.meters;wallMM=memory.wall;brush=memory.ink;
  byDensity=memory.density;
  if(brush.recipe){
   if(s.recipes.has(brush.recipe)&&s.recipes.get(brush.recipe).surface.kind==brush.surface.kind)
    brush.surface=s.recipes.get(brush.recipe).surface;
   else brush.recipe=0;
  }
  resizeBar(s,false);syncSize(s);
  return true;
 }
 void commitDimensions(const Scene& s,bool density){
  if(!placingBar())return;
  float u=s.dims.unit();
  V d=meters-brush.span*u;
  if(dot(d,d)>1.e-13f||(brush.member.profile()&&ab(wallMM-brush.member.wall*1000*u)>.00001f))
   resizeBar(s,density);
 }
 int obstruction;
 int ownerAt(Cell c)const{return inside(c)?anchors[address(c)]-1:-1;}
 void reindex(const Scene& s){
  memset(grid,0,sizeof(grid));memset(anchors,0,sizeof(anchors));
  for(int i=0;i<s.n;i++)indexBlock(s,i,i+1);
 }
 bool freePosition(const Scene& s,V desired,Paint& ink,Cell& target,int ignore=-1)const{
  V origin=envelope({},ink).center;
  Cell base=upper({-40,0,-40},lower({39,63,39},gridCell(desired-origin,s.phase)));
  target=base;
  auto available=[&](Cell c){
   if(!inside(c))return false;
   int i=ownerAt(c);return (i<0||i==ignore)&&!planned[address(c)];
  };
  // Prefer the next vacant layer above a supporting face for simple
  // objects, keeping compact legacy maps compatible whenever possible.
  if(at(base)>=0&&(ignore<0||ownerAt(base)!=ignore)){
   Cell above={base.x,base.y+1,base.z};
   if(available(above)&&at(above)<0)target=above;
  }
  if(!available(target)){
   // Search complete shells, even in a dense stack of very thin plates.
   // Iterate only shell cells, so the cost is linear in occupied anchors.
   bool found=false;
   for(int r=1;r<=79&&!found;r++){
    for(int y=-r;y<=r&&!found;y++)for(int z=-r;z<=r&&!found;z++){
     int step=(y==-r||y==r||z==-r||z==r)?1:2*r;
     for(int x=-r;x<=r;x+=step){
      Cell c={base.x+x,base.y+y,base.z+z};
      if(available(c)){target=c;found=true;break;}
     }
    }
   }
   if(!found)return false;
  }
  ink.shift+=desired-envelope(position(target,s.phase),ink).center;
  return fitsMap(s,position(target,s.phase),ink);
 }
 bool retarget(const Scene& s,int i,Paint& ink,Cell& target)const{
  if(i<0||i>=s.n)return false;
  target=gridCell(s.home[i],s.phase);
  // Preserve the address of an edited object, including bonded cubes.
  return fitsMap(s,s.home[i],ink);
 }
 int colliding(const Scene& s,Cell cell,Paint ink,int ignore=-1)const{
  V p=position(cell,s.phase);
  for(int i=0;i<s.n;i++)if(i!=ignore&&solidsOverlap(p,ink,s.home[i],s.paint(i)))return i;
  return -1;
 }
 void previewFree(const Scene& s,Cell c,Paint ink,int replaceID=-1){
  clearPlan();freePlan=true;add(c,ink);
  if(!inside(c)||!ink.validSpan()||!fitsMap(s,position(c,s.phase),ink)){overflow=true;return;}
  replacement=replaceID;
  obstruction=colliding(s,c,ink,replaceID);
  blocked=obstruction>=0||(ownerAt(c)>=0&&ownerAt(c)!=replaceID);
 }
 void append(Scene& s,Cell c,Paint ink){
  int i=s.n++;s.home[i]=position(c,s.phase);s.name[i]={};picked[i]=0;
  s.set(i,ink);indexBlock(s,i,i+1);
 }
