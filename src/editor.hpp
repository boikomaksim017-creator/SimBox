#pragma once
#include "base.hpp"

struct Region {
 Cell a,b;bool active;
 void set(Cell p,Cell q){a=lower(p,q);b=upper(p,q);active=true;}
 bool has(Cell c)const{return active&&c.x>=a.x&&c.x<=b.x&&c.y>=a.y&&c.y<=b.y&&c.z>=a.z&&c.z<=b.z;}
};
struct ClipboardBlock {Cell offset;Paint ink;ObjectName name;};
struct MapHistory {
 static constexpr int limit=32;
 struct Snapshot {
  Scene data;Options physics;bool withSettings,withSelection;
  byte selected[MAX_N];int reference;
 };
 Snapshot stack[limit];Scene temp;
 int first,cursor,length;
 void clear(){first=cursor=length=0;}
 void mark(const Scene& scene,const Options* settings=nullptr){
  if(cursor==limit){first=(first+1)%limit;--cursor;}
  auto& v=stack[(first+cursor)%limit];
  v.data=scene;v.withSelection=false;v.withSettings=settings!=nullptr;if(settings)v.physics=*settings;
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
#include "assembly.hpp"
#include "editor_free.hpp"
#include "build_modes.hpp"
#include "rotate_selection.hpp"
#include "transform.hpp"
 int groupTool;bool groupStroke;
 bool groupBrush()const{return tool==SELECT&&groupTool>=COAT&&groupTool<=FILL;}
#include "selected_brush.hpp"
#include "edge_snap.hpp"
#include "placement.hpp"
#include "span.hpp"
#include "docking.hpp"
#include "extend.hpp"
#include "brace.hpp"
#include "insert.hpp"
#include "ground_span.hpp"
 int object,orientation,wide,tall,depth;
 V propShift;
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
    if(object>=5)ink.shift=propShift;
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
 Connection clipboardJoints[MAX_CONNECTIONS];
 int copiedJoints;
 // Scratch storage shared by preview, clipboard indexing and group deletion.
 int indices[MAX_N],obstacles,shiftedObstacles;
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
  cancel();tool=BRUSH;clearSelection();construction=true;onSurface=true;
  memberDefaults(s,kind);
 }
 void memberDefaults(const Scene& s,int kind){
  constexpr V defaults[]={{2.4f,.3f,.3f},{3.6f,.6f,.3f},{.48f,3,.48f},{3.6f,.18f,2.4f}};
  int mat=kind==BEAM?2:kind<=SLAB?0:3;
  brush=palette[mat].paint;brush.form=CUBOID;
  meters=kind<=SLAB?defaults[kind]:V{3.6f,.6f,.36f};
  brush.member.kind=kind;if(kind)brush.member.align(kind==COLUMN||kind==SLAB?2:1);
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
 bool blocked,appendStamp;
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
  Cell origin=gridCell(s.home[i],s.phase);
  if(!inside(origin))return;
  anchors[address(origin)]=value;
  if(s.shifted(i))return;
  visitCells(origin,footprint(s.paint(i)),[&](Cell c){
   if(value||grid[address(c)]==i+1)grid[address(c)]=value;
   return true;
  });
 }
 // Logical regions select whole objects through either end. Screen selections
 // can have holes, so their bounding cells alone cannot describe membership.
 Region selection,beforeDrag;
 bool screenMode,explicitSet,wasExplicit,additive;int reference;
 byte picked[MAX_N],savedPick[MAX_N];
 bool selected(const Scene& s,int i)const{
  if(!selection.active)return false;
  if(explicitSet)return picked[i]!=0;
  Cell c=gridCell(s.home[i],s.phase),end=lastCell(c,footprint(s.paint(i)));
  return c.x<=selection.b.x&&end.x>=selection.a.x&&
   c.y<=selection.b.y&&end.y>=selection.a.y&&c.z<=selection.b.z&&end.z>=selection.a.z;
 }
 void clearSelection(){selection.active=explicitSet=false;reference=0;}
 template<class Match> void selectMatching(const Scene& s,Match match){
  Cell lo={39,63,39},hi={-40,0,-40};reference=0;
  for(int i=0;i<s.n;i++){
   picked[i]=match(i);
   if(!picked[i])continue;
   Cell c=gridCell(s.home[i],s.phase);
   lo=lower(lo,c);hi=upper(hi,lastCell(c,footprint(s.paint(i))));
  }
  if(lo.x>hi.x){clearSelection();return;}
  selection.set(lo,hi);explicitSet=true;
 }
 void selectAll(const Scene& s){
  cancel();screenMode=true;
  selectMatching(s,[&](int i){return inSlice(s,i);});
 }
 void beginScreen(const Scene& s,bool adding){
  beforeDrag=selection;wasExplicit=explicitSet;additive=adding;
  for(int i=0;i<s.n;i++)savedPick[i]=selected(s,i);
  dragging=true;paintedDrag=false;
 }
 void screenClick(const Scene& s,int hit){
  selectMatching(s,[&](int i){return (i==hit)!=(additive&&savedPick[i]);});
  reference=hit+1;
 }
 template<class Match> void screenDrag(const Scene& s,Match match){
  paintedDrag=true;
  // Rebuild against the original set on every frame, including when a
  // growing marquee is pulled back or dragged over the press position.
  selectMatching(s,[&](int i){
   return (additive&&savedPick[i])||(inSlice(s,i)&&match(i));
  });
 }
 Paint repaint(const Scene& s,int i,bool materialOnly=false)const{
  // The legacy lattice brush can change a primitive's form. A selected
  // stroke or a transformed object transfers only the material. Measure
  // density on the original brush, before using the target's dimensions.
  if(!materialOnly&&s.form[i]!=CUBOID&&brush.form!=CUBOID&&
     !s.diameter[i]&&!s.turned(i)&&!brush.diameter&&!brush.turned()){
   Paint p=brush;p.shift=s.shift[i];return p;
  }
  return paintWithMaterial(s,s.paint(i),brush);
 }
 static Paint paintWithMaterial(const Scene& s,Paint p,Paint sample){
  p.surface=sample.surface;p.recipe=sample.recipe;
  float source=paintVolume(sample,s.dims.edge),target=paintVolume(p,s.dims.edge);
  p.kg=source==target?sample.kg:clamp(sample.kg/source*target,.000001f,1.e9f);
  return p;
 }
 void defaults(){
  insertJoint=0;cutBolt=false;braceHeightM=braceWidthM=0;edgeSnap={};construction=false;workspaces[0]=workspaces[1]={};
  autoHeight=true;atHeight=false;heightM=0;degrees=15.f;percent=125.f;
  meters={2.4f,.3f,.3f};brush=palette[1].paint;tool=BRUSH;radius=0;height=1;slot=1;
  round=true;onSurface=true;fullHeight=true;screenMode=true;propShift={};fineMM=10;limitKN=100;
 }
 void clearPlan(){
  for(int i=0;i<amount;i++)planned[address(plan[i])]=0;
  amount=0;overflow=openContour=blocked=freePlan=appendStamp=false;obstruction=replacement=-1;
 }
 void cancel(){
  if(dragging&&tool==SELECT&&screenMode){
   selection=beforeDrag;explicitSet=wasExplicit;
   if(explicitSet)memcpy(picked,savedPick,sizeof(picked));
  }
  partCount=partSeed=0;edgeSnap={};dock={};transform.active=false;groupStroke=movingXZ=dragging=placingFree=false;strokeChanged=false;clearPlan();
 }
 void reset(const Scene& s){
  cancel();clearSelection();groupTool=handleMode=0;level=0;slice=false;propShift={};atHeight=false;
  reindex(s);
 }
 int at(Cell c)const{
  if(!inside(c))return -1;
  int i=address(c);return (anchors[i]?anchors[i]:grid[i])-1;
 }
 void erase(Scene& s,int i){
  indexBlock(s,i,0);
  s.erase(i);
  if(i<s.n){indexBlock(s,i,i+1);picked[i]=picked[s.n];}
 }
 void put(Scene& s,Cell c,Paint ink){
  int i=at(c);
  if(i<0){append(s,c,ink);return;}
  indexBlock(s,i,0);
  s.set(i,ink);indexBlock(s,i,i+1);
 }
 void markSelection(const Scene& s){
  history.mark(s);
  auto& v=history.stack[(history.first+history.cursor-1)%MapHistory::limit];
  v.withSelection=true;v.reference=reference;
  for(int i=0;i<s.n;i++)v.selected[i]=selected(s,i);
 }
 bool undo(Scene& s,bool redo,Options& options){
  if(redo?history.cursor>=history.length:history.cursor<=0)return false;
  auto& v=history.stack[(history.first+history.cursor-(redo?0:1))%MapHistory::limit];
  int priorRef=reference,priorMode=handleMode;
  cancel();
  if(v.withSelection)for(int i=0;i<s.n;i++)savedPick[i]=selected(s,i);
  if(!history.swap(s,redo,options))return false;
  reset(s);
  if(v.withSelection){
   if(tool==SELECT){
    selectMatching(s,[&](int i){return v.selected[i];});
    reference=v.reference;screenMode=true;handleMode=priorMode;
   }
   memcpy(v.selected,savedPick,history.temp.n);v.reference=priorRef;
  }
  dirty=true;return true;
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
  if(empty!=(id<0)||(!empty&&!construction&&s.form[id]==CUBOID))return;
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
   if(i<0||(!construction&&s.form[i]==CUBOID)||s.recipe[i]!=target.recipe||s.surface[i].kind!=target.surface.kind||(strict&&!samePaint(target,s.paint(i))))continue;
   if(fillMode==FACE_FILL&&onSurface){
    Cell out=offsets[2*normal+(faceSide<0)];
    Cell q={p.x+out.x,p.y+out.y,p.z+out.z};
    if(at(q)>=0&&(!slice||q.y<=level))continue;
   }
   add(p,brush);
  }
 }
 // The single grid entry for a cell cannot represent every object if
 // rounded reservations overlap, even for an unshifted open profile.
 void gatherObstacles(const Scene& s,bool moving){
  obstacles=shiftedObstacles=0;
  for(int i=0;i<s.n;i++){
   if(moving&&selected(s,i))continue;
   indices[obstacles++]=i;
   if(s.shifted(i)||s.form[i]==CUBOID){
    indices[obstacles-1]=indices[shiftedObstacles];
    indices[shiftedObstacles++]=i;
   }
  }
 }
 bool physicallyFree(const Scene& s,Cell dst,Paint ink,int ignore=-1)const{
  V p=position(dst,s.phase);
  if(ink.shifted()&&!fitsMap(s,p,ink))return false;
  int n=ink.shifted()?obstacles:shiftedObstacles;
  for(int k=0;k<n;k++){
   int i=indices[k];
   if(i!=ignore&&solidsOverlap(p,ink,s.home[i],s.paint(i)))return false;
  }
  return true;
 }
 // Check the final shapes together, before changing history. Repainting
 // can expand a sphere into a cube at the very same fractional position.
 void beginGeometry(const Scene& s){
  Scene& d=history.temp;d.n=s.n;
  for(int i=0;i<s.n;i++){d.home[i]=s.home[i];d.set(i,s.paint(i));indices[i]=0;}
 }
 bool checkGeometry(int existing){
  const Scene& d=history.temp;
  bool fits=sweep.pairs(d,[&](int a,int b){
   if((!indices[a]&&!indices[b])||!solidsOverlap(d,a,b))return true;
   obstruction=a>=existing?-1:indices[a]&&b<existing?b:a;
   return false;
  });
  if(!fits)blocked=true;
  return fits;
 }
 void checkPlanGeometry(const Scene& s){
  beginGeometry(s);Scene& d=history.temp;
  for(int k=0;k<amount;k++)if(action(s,k)){
   int i=appendStamp?-1:at(plan[k]);
   if(i<0){
    if(d.n>=s.limits.blocks){overflow=true;return;}
    i=d.n++;d.home[i]=position(plan[k],s.phase);
   }
   indices[i]=1;d.set(i,inks[k]);
  }
  checkGeometry(s.n);
 }
 void preview(const Scene& s,Cell a,Cell b,const V* cursor=nullptr){
  clearPlan();
  if(placingBar()&&!replace&&brush.shifted()){previewFree(s,b,brush);return;}
  if(placingBar())add(b,brush);
  else if(tool==FIXTURE)placeObject(s,b);
  else if(tool==STAMP){
   if(s.jointCount+copiedJoints>MAX_CONNECTIONS){overflow=true;return;}
   appendStamp=floatingStamp();
   V delta=appendStamp&&cursor?stampShift(s,b,*cursor):V{};
   for(int i=0;i<copied;i++){
    Cell dst;Paint ink;stampItem(i,b,dst,ink);
    ink.shift+=delta;
    if(appendStamp){
     V home=position(dst,s.phase);
     if(!ink.validSpan()||!fitsMap(s,home,ink)){overflow=true;return;}
     // Keep the entire stamp rigid. Move only the storage address if
     // rotation or a neighbouring object has taken the preferred one.
     if(!inside(dst)||ownerAt(dst)>=0||planned[address(dst)]){
      V center=envelope(home,ink).center;
      if(!freePosition(s,center,ink,dst)){overflow=true;return;}
     }
    }
    add(dst,ink);
   }
   if(overflow||amount!=copied){overflow=true;return;}
   if(appendStamp){checkPlanGeometry(s);return;}
  }else if(tool==BOX||tool==FRAME)rectangle(a,b,s.phase);
  else if(tool==FILL)fill(s,b);
  else if(tool!=PICK&&tool!=SELECT)path(a,b,s.phase);
  // A wide grid stroke can reach the reservation of a free-standing
  // part even when the pointer itself is over an ordinary cube.
  if(!construction&&(tool==ERASE||tool==COAT)){
   int kept=0;
   for(int k=0;k<amount;k++){
    int i=at(plan[k]);
    if(i>=0&&s.form[i]==CUBOID){planned[address(plan[k])]=0;continue;}
    plan[kept]=plan[k];inks[kept]=inks[k];kept++;
   }
   amount=kept;
  }
  // Reserve every cell before changing history or mutating the scene.
  bool placing=tool!=ERASE&&tool!=COAT&&(tool!=FILL||fillMode==EMPTY_FILL);
  bool checkShapes=tool==STAMP&&replace;
  if(placing&&amount)gatherObstacles(s,false);
  for(int k=0;k<amount&&!overflow;k++){
   int id=at(plan[k]);
   if(tool==ERASE)continue;
   // Never attach a copied joint to an existing piece skipped by the stamp.
   if(tool==STAMP&&copiedJoints&&id>=0){blocked=true;break;}
   if(id>=0&&(tool==COAT||tool==FILL)){
    inks[k]=repaint(s,id);checkShapes|=inks[k].form!=s.form[id];continue;
   }
   if(id>=0&&s.form[id]==CUBOID){
    if(!(replace&&placingBar()&&equal(plan[k],gridCell(s.home[id],s.phase))))
     blocked=true;
   }
   if(inks[k].form==CUBOID&&(!inks[k].validSpan()||!inside(lastCell(plan[k],footprint(inks[k]))))){
    overflow=true;break;
   }
   if(placing&&!removeAt(k)&&action(s,k)&&!physicallyFree(s,plan[k],inks[k],id))blocked=true;
   if(inks[k].form!=CUBOID)continue;
   bool fits=visitCells(plan[k],footprint(inks[k]),[&](Cell c){
    int other=at(c);
    return other<0||(placingBar()&&replace&&other==id);
   });
   if(!fits)blocked=true;
  }
  if(checkShapes&&!overflow&&!blocked)checkPlanGeometry(s);
 }
 bool action(const Scene& s,int k)const{
  if(appendStamp)return true;
  if(freePlan)return replacement<0||!samePaint(s.paint(replacement),inks[k]);
  int i=at(plan[k]);
  if(removeAt(k))return i>=0;
  if(tool==FIXTURE)return i<0||((object<5||replace)&&!samePaint(s.paint(i),inks[k]));
  if(tool==FILL&&fillMode==EMPTY_FILL)return i<0;
  if(tool==COAT||tool==FILL)return i>=0&&!samePaint(s.paint(i),inks[k]);
  return i<0||(replace&&!samePaint(s.paint(i),inks[k]));
 }
 int changes(const Scene& s){
  int edits=0,extra=0;
  for(int k=0;k<amount;k++)if(action(s,k)){
   edits++;
   if(appendStamp||(freePlan?replacement<0:at(plan[k])<0))extra++;
   else if(removeAt(k))extra--;
  }
  if(tool!=ERASE&&s.n+extra>s.limits.blocks)overflow=true;
  return edits;
 }
 bool apply(Scene& s){
  int edits=changes(s);
  if(overflow||blocked||!edits)return false;
  if(!strokeChanged)history.mark(s);
  strokeChanged=dirty=true;s.preset=3;
  if(freePlan){
   if(replacement<0)append(s,plan[0],inks[0]);
   else{
    s.set(replacement,inks[0]);reindex(s);pruneJoints(s);
   }
   return true;
  }
  for(int k=0;k<amount;k++)if(action(s,k)){
   if(removeAt(k))erase(s,at(plan[k]));
  }
  for(int k=0;k<amount;k++)if(!removeAt(k)&&action(s,k)){
   int i=at(plan[k]);
   if(appendStamp)append(s,plan[k],inks[k]);
   else if(i>=0&&s.form[i]==CUBOID&&(tool==COAT||tool==FILL))s.set(i,inks[k]);
   else put(s,plan[k],inks[k]);
   if(tool==STAMP&&k<copied)s.name[at(plan[k])]=clipboard[k].name;
  }
  if(s.jointCount)pruneJoints(s);
  if(tool==STAMP&&amount==copied)for(int k=0;k<copiedJoints;k++){
   Connection c=clipboardJoints[k];
   c.a=at(plan[c.a]);c.b=at(plan[c.b]);yawFastener(s,c,turns);
   s.joints[s.jointCount++]=c;
  }
  return true;
 }
 void select(Cell a,Cell b){
  explicitSet=false;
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
  if(remove){
   if(!selectionCount(s))return false;
   markSelection(s);
   // Compact once even when deleting thousands of interconnected pieces.
   int n=0;
   for(int i=0;i<s.n;i++){
    if(selected(s,i)){indices[i]=-1;continue;}
    if(n!=i){s.home[n]=s.home[i];s.set(n,s.paint(i));s.name[n]=s.name[i];}
    indices[i]=n++;
   }
   int count=0;
   for(int k=0;k<s.jointCount;k++){
    Connection c=s.joints[k];int a=indices[c.a],b=indices[c.b];
    if(a>=0&&b>=0){c.a=a;c.b=b;s.joints[count++]=c;}
   }
   s.jointCount=count;s.n=n;
   reindex(s);
   clearSelection();dragging=false;dirty=true;s.preset=3;
   return true;
  }
  blocked=false;obstruction=-1;
  bool checkShapes=false;
  if(!bondOnly)for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint p=repaint(s,i);
   if(p.form==s.form[i])continue;
   if(!checkShapes)beginGeometry(s);
   checkShapes=true;indices[i]=1;history.temp.set(i,p);
  }
  if(checkShapes&&!checkGeometry(s.n))return false;
  bool changed=false;
  for(int i=s.n-1;i>=0;i--)if(selected(s,i)){
   Paint ink=repaint(s,i);
   if(bondOnly){if(s.form[i])continue;ink=s.paint(i);ink.surface.bond=brush.surface.bond;}
   if(samePaint(s.paint(i),ink))continue;
   if(!changed)markSelection(s);
   s.set(i,ink);
   dirty=changed=true;s.preset=3;
  }
  if(changed&&s.jointCount)pruneJoints(s);
  return changed;
 }
 bool translate(Scene& s,Cell d){
  if(!selection.active)return false;
  clearPlan();gatherObstacles(s,true);
  Cell lo={39,63,39},hi={-40,0,-40};
  for(int i=0;i<s.n;i++){
   Cell src=gridCell(s.home[i],s.phase);
   if(!selected(s,i))continue;
   Cell dst={src.x+d.x,src.y+d.y,src.z+d.z};
   Cell size=footprint(s.paint(i));
   if(!visitCells(dst,size,[&](Cell c){int j=at(c);return j<0||selected(s,j);})||
      !physicallyFree(s,dst,s.paint(i))){
    clearPlan();return false;
   }
   lo=lower(lo,dst);hi=upper(hi,lastCell(dst,size));add(dst,s.paint(i));
  }
  if(!amount)return false;
  markSelection(s);
  // Keep body IDs stable so internal connections survive the translation.
  for(int i=0;i<s.n;i++)if(selected(s,i))indexBlock(s,i,0);
  int k=0;
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   s.home[i]=position(plan[k++],s.phase);indexBlock(s,i,i+1);
  }
  if(s.jointCount)pruneJoints(s);
  selection.set(lo,hi);s.preset=3;dirty=true;clearPlan();return true;
 }
 bool copy(const Scene& s){
  if(!selection.active||!selectionCount(s))return false;
  Cell origin={39,63,39},end={-40,0,-40};
  copied=copiedJoints=turns=0;
  for(int i=0;i<s.n;i++){
   if(!selected(s,i)){indices[i]=-1;continue;}
   Cell c=gridCell(s.home[i],s.phase);indices[i]=copied;
   origin=lower(origin,c);end=upper(end,lastCell(c,footprint(s.paint(i))));clipboard[copied++]={c,s.paint(i),s.name[i]};
  }
  for(int k=0;k<s.jointCount;k++){
   Connection c=s.joints[k];int a=indices[c.a],b=indices[c.b];
   if(a>=0&&b>=0){c.a=a;c.b=b;clipboardJoints[copiedJoints++]=c;}
  }
  origin.x+=(end.x-origin.x)/2;origin.z+=(end.z-origin.z)/2;
  for(int j=0;j<copied;j++){
   Cell& c=clipboard[j].offset;c={c.x-origin.x,c.y-origin.y,c.z-origin.z};
  }
  return true;
 }
#include "object_tools.hpp"
};

// A marquee is a rectangle in perspective, not a region on the ground.
// Its four slopes are the screen bounds relative to the optical axis,
// divided by the focal length in pixels. All geometry is in solver units.
struct ScreenMarquee {
 static constexpr float nearZ=.12f,farZ=300;
 V eye,right,up,forward,plane[6];
 float lowX,highX,lowY,highY;
 ScreenMarquee(V p,V r,V u,V d,float x0,float x1,float y0,float y1):
  eye(p),right(r),up(u),forward(d),lowX(minv(x0,x1)),highX(maxv(x0,x1)),
  lowY(minv(y0,y1)),highY(maxv(y0,y1)){
  plane[0]=r-d*lowX;plane[1]=d*highX-r;
  plane[2]=u-d*lowY;plane[3]=d*highY-u;
  plane[4]=d;plane[5]=d*(-1);
 }
 float distance(V point,int k)const{
  return dot(plane[k],point)+(k==4?-nearZ:k==5?farZ:0.f);
 }
 bool sphere(V delta,float radius)const{
  float x=dot(delta,right),y=dot(delta,up),z=dot(delta,forward);
  // Closest point to the centre is inside, on a side, or on an edge.
  float xs[]={0,lowX,highX},ys[]={0,lowY,highY};
  for(float a:xs)for(float b:ys){
   float depth=clamp((a*x+b*y+z)/(1+a*a+b*b),nearZ,farZ);
   V offset={x-clamp(x,lowX*depth,highX*depth),y-clamp(y,lowY*depth,highY*depth),z-depth};
   if(dot(offset,offset)<=radius*radius)return true;
  }
  return false;
 }
 bool piece(ProfileBox box,int form)const{
  V c=box.center-eye,h=box.half;
  bool inside=true;
  for(int k=0;k<6;k++){
   V n=plane[k];float d=distance(c,k);
   if(d+ab(n.x)*h.x+ab(n.y)*h.y+ab(n.z)*h.z<0)return false;
   if(d<0)inside=false;
  }
  if(inside)return true;
  // Clip each face to the marquee. Corner tests alone miss a strip through
  // a large plate, while a projected bounding rectangle can hit empty sky.
  V corners[8];
  for(int k=0;k<8;k++){
   V v={k&1?h.x:-h.x,k&2?h.y:-h.y,k&4?h.z:-h.z};
   if(k&2){if(form==PRISM)v.x=0;if(form==PRISM_X)v.z=0;}
   corners[k]=c+v;
  }
  return clipped(corners);
 }
 bool clipped(const V* corners)const{
  constexpr int faces[][4]={{0,1,3,2},{4,5,7,6},{0,1,5,4},{2,3,7,6},{0,2,6,4},{1,3,7,5}};
  for(auto& face:faces){
   // Clipping a convex quad by six planes adds at most six vertices.
   V a[10],b[10];V* src=a;V* dst=b;int n=4;
   for(int i=0;i<4;i++)src[i]=corners[face[i]];
   for(int k=0;k<6&&n;k++){
    int out=0;
    for(int i=0;i<n;i++){
     V u=src[i],v=src[(i+1)%n];
     float du=distance(u,k),dv=distance(v,k);
     if(du>=0)dst[out++]=u;
     if((du<0&&dv>0)||(du>0&&dv<0))dst[out++]=u+(v-u)*(du/(du-dv));
    }
    V* tmp=src;src=dst;dst=tmp;n=out;
   }
   if(n)return true;
  }
  return false;
 }
 bool hits(const Scene& s,int i)const{
  if(s.mitre[i].any()){
   V vertices[8];mitreCorners(s.paint(i),s.pose(i),vertices);
   for(auto& p:vertices)p=p-eye;
   return clipped(vertices);
  }
  if(s.form[i]==SPHERE)return sphere(s.center(i)-eye,s.side(i)*.5f);
  Profile geometry=occupiedBoxes(s.home[i],s.paint(i));
  for(int k=0;k<geometry.count;k++)if(piece(geometry.boxes[k],s.turned(i)?CUBOID:s.form[i]))return true;
  return false;
 }
};
