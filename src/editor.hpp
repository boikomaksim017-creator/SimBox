#pragma once
#include "base.hpp"

struct Region {
 Cell a,b;bool active;
 void set(Cell p,Cell q){a=lower(p,q);b=upper(p,q);active=true;}
 bool has(Cell c)const{return active&&c.x>=a.x&&c.x<=b.x&&c.y>=a.y&&c.y<=b.y&&c.z>=a.z&&c.z<=b.z;}
};
struct ClipboardBlock {Cell offset;Paint ink;};
struct MapHistory {
 static constexpr int limit=32;
 struct Snapshot {Scene data;Options physics;bool withSettings;};
 Snapshot stack[limit];Scene temp;
 int first,cursor,length;
 void clear(){first=cursor=length=0;}
 void mark(const Scene& scene,const Options* settings=nullptr){
  if(cursor==limit){first=(first+1)%limit;--cursor;}
  auto& v=stack[(first+cursor)%limit];
  v.data=scene;v.withSettings=settings!=nullptr;if(settings)v.physics=*settings;
  length=++cursor;
 }
 bool swap(Scene& scene,bool redo,Options& options){
  if(redo?cursor>=length:cursor<=0)return false;
  auto& s=stack[(first+(redo?cursor++:--cursor))%limit];
  temp=scene;scene=s.data;s.data=temp;
  if(s.withSettings){Options o=options;options=s.physics;s.physics=o;}
  return true;
 }
};
enum MapTool {BRUSH,LINE,BOX,FRAME,COAT,ERASE,FILL,PICK,SELECT,STAMP,FIXTURE};
enum FillMode {FACE_FILL,VOLUME_FILL,EMPTY_FILL};
struct MapEditor {
 int object,orientation,wide,tall,depth;
 void chooseObject(int id){
  cancel();tool=FIXTURE;selection.active=false;object=id;
  wide=id==0?1:id<=2?3:id<=4?2:1;
  tall=id==0?1:id<=2?2:id<=4?4:1;depth=1;
 }
 bool aperture()const{return object==2||object==4;}
 bool removeAt(int k)const{return tool==ERASE||(tool==FIXTURE&&inks[k].kg==0);}
 int facing()const{
  if(object<5&&onSurface&&normal!=1){
   int face=normal==0?(faceSide>0?3:1):(faceSide>0?0:2);
   return (face+orientation)&3;
  }
  return orientation;
 }
 void placeObject(const Scene& scene,Cell start){
  const int kinds[]={PANEL,WINDOW_PANE,0,DOOR_LEAF,0,DESK,CHAIR,PLANT,LAMP,SHELVES};
  const int materials[]={4,4,0,2,0,2,2,1,3,2};
  int type=kinds[object],mat=materials[object],dir=facing();
  for(int layer=0;layer<depth;layer++)for(int y=0;y<tall;y++)for(int x=0;x<wide;x++){
   Cell delta={x,y,-layer};
   for(int r=0;r<dir;r++)delta={-delta.z,y,delta.x};
   Paint ink={};
   if(type&&layer==0){
    ink=palette[mat].paint;
    // The thin glass and its supporting frame share one solver cell.
    // Use the frame joint and effective section strength for this assembly.
    if(type==PANEL||type==WINDOW_PANE){
     ink.surface.bond=1.2f;ink.surface.hardness=1.f;
    }
    int mask=(x==0?1:0)|(x+1==wide?2:0)|(y==0?4:0)|(y+1==tall?8:0);
    ink.part=type|(dir<<4)|(mask<<6);
    if(type==DOOR_LEAF&&x+1==wide&&y==(tall-1)/2)ink.part|=1024;
    ink.kg=densities[mat]*partVolume(BLOCK,scene.dims.edge,ink.part);
   }
   add({start.x+delta.x,start.y+y,start.z+delta.z},ink);
  }
 }
 FillMode fillMode;
 bool strict,openContour,paintedDrag;
 float pressX,pressY,planeOffset;
 int faceSide;
 MapHistory history;
 int grid[mapVolume];byte planned[mapVolume];
 Cell plan[MAX_N];Paint inks[MAX_N];
 ClipboardBlock clipboard[MAX_N];
 int amount,copied,turns,tool,level,radius,height,slot;
 bool round,mirrorX,mirrorZ,onSurface,slice,fullHeight,replace;
 bool dragging,strokeChanged,overflow,dirty;
 int normal;bool negative;Cell anchor,tip,last;
 Paint brush;
 V meters;float wallMM;
 bool framing()const{return placingBar()&&brush.member.kind;}
 void syncSize(const Scene& s){
  meters=brush.span*s.dims.unit();wallMM=1000*s.dims.unit()*brush.member.wall;
 }
 void chooseMember(const Scene& s,int kind){
  cancel();tool=BRUSH;selection.active=false;
  constexpr V defaults[]={{},{3.6f,.6f,.3f},{.48f,3,.48f},{3.6f,.18f,2.4f}};
  int mat=kind==BEAM?2:kind<=SLAB?0:3;
  brush=palette[mat].paint;brush.form=CUBOID;
  meters=kind<=SLAB?defaults[kind]:V{3.6f,.6f,.36f};
  brush.member.kind=kind;brush.member.align(kind==COLUMN||kind==SLAB?2:1);
  wallMM=kind>=I_BEAM?20.f:0.f;
  resizeBar(s,false);
  brush.kg=densities[mat]*paintVolume(brush,s.dims.edge);
 }
 void orientMember(int axis,bool quarterTurn){
  auto& r=brush.member;
  float l=component(meters,r.axis()),w=component(meters,r.u),h=component(meters,r.v);
  if(quarterTurn){int prev=r.u;r.u=r.v;r.v=-prev;}
  else r.align(axis);
  meters=directionOf(r.axis())*l+directionOf(axisIndex(r.u))*w+directionOf(axisIndex(r.v))*h;
  cancel();
 }
 bool blocked;
 bool placingBar()const{return tool==BRUSH&&brush.form==CUBOID;}
 void resizeBar(const Scene& s,bool keepDensity,float prev=0){
  if(keepDensity&&prev==0)prev=paintVolume(brush,s.dims.edge);
  float u=s.dims.unit();
  brush.span=meters*(1.f/u);
  brush.span={clamp(brush.span.x,.01f,80*pitch),clamp(brush.span.y,.01f,64*pitch),clamp(brush.span.z,.01f,80*pitch)};
  if(brush.member.profile()){
   brush.member.wall=clamp(wallMM/(1000*u),.0005f,brush.member.maxWall(brush.span));
   wallMM=brush.member.wall*1000*u;
  }
  if(keepDensity&&prev>0)
   brush.kg=clamp(brush.kg/prev*paintVolume(brush,s.dims.edge),.000001f,1.e9f);
 }
 void indexBlock(const Scene& s,int i,int value){
  visitCells(gridCell(s.home[i],s.phase),footprint(s.paint(i)),[&](Cell c){
   grid[address(c)]=value;return true;
  });
 }
 // A selection through either end selects the complete object.
 bool selected(const Scene& s,int i)const{
  Cell c=gridCell(s.home[i],s.phase),end=lastCell(c,footprint(s.paint(i)));
  return selection.active&&c.x<=selection.b.x&&end.x>=selection.a.x&&
   c.y<=selection.b.y&&end.y>=selection.a.y&&c.z<=selection.b.z&&end.z>=selection.a.z;
 }
 Paint repaint(const Scene& s,int i)const{
  Paint p=brush;
  if(s.form[i]==CUBOID||p.form==CUBOID){
   float rho=p.kg/paintVolume(p,s.dims.edge);
   p.form=s.form[i];p.part=s.part[i];p.span=s.span[i];p.member=s.member[i];
   p.kg=clamp(rho*paintVolume(p,s.dims.edge),.000001f,1.e9f);
  }
  return p;
 }
 Region selection;
 void defaults(){
  meters={2.4f,.3f,.3f};brush=palette[1].paint;tool=BRUSH;radius=0;height=1;slot=1;
  round=true;onSurface=true;fullHeight=true;
 }
 void clearPlan(){
  for(int i=0;i<amount;i++)planned[address(plan[i])]=0;
  amount=0;overflow=openContour=blocked=false;
 }
 void cancel(){dragging=false;strokeChanged=false;clearPlan();}
 void reset(const Scene& s){
  cancel();selection.active=false;level=0;slice=false;
  memset(grid,0,sizeof(grid));
  for(int i=0;i<s.n;i++)indexBlock(s,i,i+1);
 }
 int at(Cell c)const{return inside(c)?grid[address(c)]-1:-1;}
 void erase(Scene& s,int i){
  indexBlock(s,i,0);
  s.erase(i);
  if(i<s.n)indexBlock(s,i,i+1);
 }
 void put(Scene& s,Cell c,Paint ink){
  int i=at(c);
  if(i<0){i=s.n++;s.home[i]=position(c,s.phase);}
  else indexBlock(s,i,0);
  s.set(i,ink);indexBlock(s,i,i+1);
 }
 bool undo(Scene& s,bool redo,Options& options){
  if(!history.swap(s,redo,options))return false;
  reset(s);dirty=true;return true;
 }
 void add(Cell c,Paint ink){
  if(!inside(c)){overflow=true;return;}
  if(planned[address(c)])return;
  if(amount>=MAX_N){overflow=true;return;}
  planned[address(c)]=1;plan[amount]=c;inks[amount++]=ink;
 }
 void mirrored(Cell c,int phase){
  add(c,brush);
  Cell other={-c.x-(phase&1),c.y,-c.z-((phase&2)>>1)};
  if(mirrorX)add({other.x,c.y,c.z},brush);
  if(mirrorZ)add({c.x,c.y,other.z},brush);
  if(mirrorX&&mirrorZ)add(other,brush);
 }
 void stamp(Cell c,int phase){
  for(int u=-radius;u<=radius;u++)for(int v=-radius;v<=radius;v++){
   if(round&&u*u+v*v>radius*radius+radius/2)continue;
   for(int h=0;h<height;h++){
    int step=negative?-h:h;
    Cell b=normal==0?Cell{c.x+step,c.y+u,c.z+v}:
           normal==2?Cell{c.x+u,c.y+v,c.z+step}:Cell{c.x+u,c.y+step,c.z+v};
    mirrored(b,phase);
   }
  }
 }
 void path(Cell a,Cell b,int phase){
  int steps=int(maxv(ab(float(b.x-a.x)),maxv(ab(float(b.y-a.y)),ab(float(b.z-a.z)))));
  for(int i=0;i<=steps&&!overflow;i++){
   float t=i/float(maxv(1,steps));
   stamp({rounded(a.x+(b.x-a.x)*t),rounded(a.y+(b.y-a.y)*t),rounded(a.z+(b.z-a.z)*t)},phase);
  }
 }
 void bounds(Cell a,Cell b,Cell& lo,Cell& hi)const{
  lo=lower(a,b);hi=upper(a,b);
  Cell& end=negative?lo:hi;int step=negative?1-height:height-1;
  if(normal==0)end.x+=step;else if(normal==2)end.z+=step;else end.y+=step;
 }
 void rectangle(Cell a,Cell b,int phase){
  Cell lo,hi;bounds(a,b,lo,hi);
  if(!inside(lo)||!inside(hi)){overflow=true;return;}
  for(int y=lo.y;y<=hi.y&&!overflow;y++)for(int x=lo.x;x<=hi.x;x++)for(int z=lo.z;z<=hi.z;z++){
   bool X=x==lo.x||x==hi.x,Y=y==lo.y||y==hi.y,Z=z==lo.z||z==hi.z;
   if(tool==FRAME&&!(normal==1?(X||Z):normal==0?(Y||Z):(X||Y)))continue;
   mirrored({x,y,z},phase);
  }
 }
 void fill(const Scene& s,Cell c){
  if(!inside(c))return;
  bool empty=fillMode==EMPTY_FILL;
  int id=at(c);
  if(empty!=(id<0))return;
  Paint target=empty?brush:s.paint(id);add(c,brush);
  constexpr Cell offsets[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
  for(int k=0;k<amount;k++)for(int j=0;j<6;j++){
   if(fillMode!=VOLUME_FILL&&j/2==(empty?1:normal))continue;
   Cell d=offsets[j],p={plan[k].x+d.x,plan[k].y+d.y,plan[k].z+d.z};
   if(!inside(p)){
    // Abort the entire operation on a leak. Do not pave the whole map.
    if(empty){clearPlan();openContour=true;return;}
    continue;
   }
   if(planned[address(p)]||(slice&&p.y>level))continue;
   int i=at(p);
   if(empty){if(i<0)add(p,brush);continue;}
   if(i<0||s.recipe[i]!=target.recipe||s.surface[i].kind!=target.surface.kind||(strict&&!samePaint(target,s.paint(i))))continue;
   if(fillMode==FACE_FILL&&onSurface){
    Cell out=offsets[2*normal+(faceSide<0)];
    Cell q={p.x+out.x,p.y+out.y,p.z+out.z};
    if(at(q)>=0&&(!slice||q.y<=level))continue;
   }
   add(p,brush);
  }
 }
 void preview(const Scene& s,Cell a,Cell b){
  clearPlan();
  if(placingBar())add(b,brush);
  else if(tool==FIXTURE)placeObject(s,b);
  else if(tool==STAMP){
   for(int i=0;i<copied;i++){
    Cell p=clipboard[i].offset;
    Paint ink=clipboard[i].ink;ink.part=rotatedPart(ink.part,turns);
    for(int r=0;r<turns;r++){
     p={-p.z-footprint(ink).z+1,p.y,p.x};
     ink.yaw();
    }
    add({b.x+p.x,b.y+p.y,b.z+p.z},ink);
   }
  }else if(tool==BOX||tool==FRAME)rectangle(a,b,s.phase);
  else if(tool==FILL)fill(s,b);
  else if(tool!=PICK&&tool!=SELECT)path(a,b,s.phase);
  // A cuboid is indivisible, including under a multi-cell erase or coat.
  // Reserve every cell before changing history or mutating the scene.
  for(int k=0;k<amount&&!overflow;k++){
   int id=at(plan[k]);
   if(tool==ERASE)continue;
   if(id>=0&&s.form[id]==CUBOID){
    if(tool==COAT||tool==FILL){inks[k]=repaint(s,id);continue;}
    if(!(replace&&placingBar()&&equal(plan[k],gridCell(s.home[id],s.phase))))
     blocked=true;
   }
   if(inks[k].form!=CUBOID)continue;
   if(!inks[k].validSpan()||!inside(lastCell(plan[k],footprint(inks[k])))){overflow=true;break;}
   bool fits=visitCells(plan[k],footprint(inks[k]),[&](Cell c){
    int other=at(c);
    return other<0||(placingBar()&&replace&&other==id);
   });
   if(!fits)blocked=true;
  }
 }
 bool action(const Scene& s,int k)const{
  int i=at(plan[k]);
  if(removeAt(k))return i>=0;
  if(tool==FIXTURE)return i<0||((object<5||replace)&&!samePaint(s.paint(i),inks[k]));
  if(tool==FILL&&fillMode==EMPTY_FILL)return i<0;
  if(tool==COAT||tool==FILL)return i>=0&&!samePaint(s.paint(i),inks[k]);
  return i<0||(replace&&!samePaint(s.paint(i),inks[k]));
 }
 int changes(const Scene& s){
  int edits=0,extra=0;
  for(int k=0;k<amount;k++)if(action(s,k)){edits++;if(at(plan[k])<0)extra++;else if(removeAt(k))extra--;}
  if(tool!=ERASE&&s.n+extra>s.limits.blocks)overflow=true;
  return edits;
 }
 bool apply(Scene& s){
  int edits=changes(s);
  if(overflow||blocked||!edits)return false;
  if(!strokeChanged)history.mark(s);
  strokeChanged=dirty=true;s.preset=3;
  for(int k=0;k<amount;k++)if(action(s,k)){
   if(removeAt(k))erase(s,at(plan[k]));
  }
  for(int k=0;k<amount;k++)if(!removeAt(k)&&action(s,k)){
   int i=at(plan[k]);
   if(i>=0&&s.form[i]==CUBOID&&(tool==COAT||tool==FILL))s.set(i,inks[k]);
   else put(s,plan[k],inks[k]);
  }
  return true;
 }
 void select(Cell a,Cell b){
  Cell lo,hi;bounds(a,b,lo,hi);
  if(fullHeight){lo.y=0;hi.y=slice?level:mapHeight-1;}
  lo=upper(lo,{-40,0,-40});selection.set(lo,upper(lo,lower(hi,{39,mapHeight-1,39})));
 }
 int selectionCount(const Scene& s)const{
  int n=0;if(selection.active)for(int i=0;i<s.n;i++)n+=selected(s,i);
  return n;
 }
 bool editSelected(Scene& s,bool remove,bool bondOnly=false){
  if(!selection.active)return false;
  bool changed=false;
  for(int i=s.n-1;i>=0;i--)if(selected(s,i)){
   Paint ink=repaint(s,i);
   if(bondOnly){if(s.form[i])continue;ink=s.paint(i);ink.surface.bond=brush.surface.bond;}
   if(!remove&&samePaint(s.paint(i),ink))continue;
   if(!changed)history.mark(s);
   if(remove)erase(s,i);else s.set(i,ink);
   dirty=changed=true;s.preset=3;
  }
  if(remove)selection.active=false;
  return changed;
 }
 bool translate(Scene& s,Cell d){
  if(!selection.active)return false;
  clearPlan();
  Cell lo={39,63,39},hi={-40,0,-40};
  for(int i=0;i<s.n;i++){
   Cell src=gridCell(s.home[i],s.phase);
   if(!selected(s,i))continue;
   Cell dst={src.x+d.x,src.y+d.y,src.z+d.z};
   Cell size=footprint(s.paint(i));
   if(!visitCells(dst,size,[&](Cell c){int j=at(c);return j<0||selected(s,j);})){
    clearPlan();return false;
   }
   lo=lower(lo,dst);hi=upper(hi,lastCell(dst,size));add(dst,s.paint(i));
  }
  if(!amount)return false;
  history.mark(s);
  for(int i=s.n-1;i>=0;i--)if(selected(s,i))erase(s,i);
  for(int i=0;i<amount;i++)put(s,plan[i],inks[i]);
  selection.set(lo,hi);s.preset=3;dirty=true;clearPlan();return true;
 }
 bool copy(const Scene& s){
  if(!selection.active||!selectionCount(s))return false;
  Cell origin={39,63,39},end={-40,0,-40};
  copied=turns=0;
  for(int i=0;i<s.n;i++){
   Cell c=gridCell(s.home[i],s.phase);if(!selected(s,i))continue;
   origin=lower(origin,c);end=upper(end,lastCell(c,footprint(s.paint(i))));clipboard[copied++]={c,s.paint(i)};
  }
  origin.x+=(end.x-origin.x)/2;origin.z+=(end.z-origin.z)/2;
  for(int j=0;j<copied;j++){
   Cell& c=clipboard[j].offset;c={c.x-origin.x,c.y-origin.y,c.z-origin.z};
  }
  return true;
 }
};
