#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>
static Scene s,loaded;
static MapEditor m;
static Options options;
static MapFile file;
static bool near(V a,V b){return len(a-b)<.00001f;}
static void reset(){
 options.defaults();s.make(3);s.dims={1,1};m.defaults();m.reset(s);m.history.clear();
 m.alignMode=0;m.keepAxes=m.dockPoint=m.dockWeld=false;
}
static Paint box(V size,int kind=BEAM,Q q={}){
 Paint ink=palette[2].paint;
 ink.form=CUBOID;ink.orientation=storedRotation(q.w||q.x||q.y||q.z?q:Q{0,0,0,1});
 ink.span=size;ink.member.kind=kind;ink.member.align(kind==SLAB||kind==COLUMN?2:1);
 if(ink.member.profile())ink.member.wall=.04f;
 return ink;
}
static int put(Paint ink,V p){
 Cell cell;
 assert(m.freePosition(s,p,ink,cell)&&m.colliding(s,cell,ink)<0);
 m.append(s,cell,ink);return s.n-1;
}
static void selectFirst(int count){
 m.tool=SELECT;m.selectMatching(s,[&](int i){return i<count;});m.reference=1;
}
static void allFaces(){
 Q q=spin(axisTurn({0,1,0},.6f),axisTurn({0,0,1},.43f));
 for(int i=-3;i<=3;i++)if(i)for(int j=-3;j<=3;j++)if(j){
  reset();
  put(box({1,.4f,.3f},BEAM,axisTurn({1,0,0},-.48f)),{-3,6,0});
  put(box({1.2f,1,.6f},COLUMN,q),{2,6,0});
  selectFirst(1);
  m.toggleDock(m.FACE_DOCK);m.dockWeld=true;
  auto a=m.pickedFace(s,0,i,0,s.center(0)),b=m.pickedFace(s,1,j,0,s.center(1));
  m.dock.source=a;
  assert(!m.previewDock(s,b)&&m.dock.ready);
  assert(m.history.cursor==0&&!s.jointCount);
  assert(m.commitDock(s)&&m.history.cursor==1&&s.jointCount==1&&m.selected(s,0));
  auto c=m.pickedFace(s,0,i,0,s.center(0));
  assert(near(c.center,b.center)&&near(c.normal+b.normal,{}));
  V p;assert(!solidsOverlap(s,0,1)&&jointContact(s,0,1,p)&&near(p,b.center));
  assert(file.encode(s,options));file.unpack(loaded,options);
  assert(loaded.jointCount==1&&jointContact(loaded,0,1,p));
  assert(m.undo(s,false,options)&&m.selected(s,0)&&!s.jointCount);
  assert(m.undo(s,true,options)&&m.selected(s,0)&&s.jointCount==1);
 }
}
static void group(){
 reset();
 put(box({1,.4f,.3f}),{-3,5,0});put(box({1,.4f,.3f}),{-4,5,0});
 Q q=axisTurn({0,0,1},.35f);
 put(box({2,.4f,.4f},BEAM,q),{2,5,0});
 selectFirst(2);assert(m.connectSelected(s)==1);
 auto a=m.pickedFace(s,0,1,0,s.center(0)+V{0,.02f,0});
 auto b=m.pickedFace(s,2,-1,0,s.center(2)+rotate(q,{0,.06f,0}));
 m.toggleDock(m.FACE_DOCK);m.dock.source=a;m.dockPoint=true;
 assert(!m.previewDock(s,b)&&m.commitDock(s));
 assert(m.selectionCount(s)==2&&near(s.center(0)-s.center(1),rotate(q,{1,0,0})));
 assert(near(s.center(0)+rotate(q,{.5f,.02f,0}),b.point)&&s.jointCount==1);
 assert(m.undo(s,false,options));
 put(box({.3f,.3f,.3f}),b.center+rotate(q,{-1.6f,0,0}));
 m.toggleDock(m.FACE_DOCK);m.dock.source=a;
 assert(m.previewDock(s,b)&&m.blocked&&!m.commitDock(s)&&m.history.cursor==1);
 assert(s.jointCount==1&&near(s.center(0),{-3,5,0}));
 m.cancel();assert(!m.dock.mode&&!m.dock.show);
}
static void gap(){
 reset();Q q=axisTurn({0,0,1},.5f);
 auto beam=box({3,.32f,.22f},I_BEAM,q);
 V a={0,5,0},n=rotate(q,{0,1,0});
 put(beam,a);put(beam,a+n*.45f);
 selectFirst(2);assert(m.closeGap(s));
 V f;assert(near(s.center(1)-s.center(0),n*.32f)&&jointContact(s,0,1,f));
 assert(!solidsOverlap(s,0,1)&&m.undo(s,false,options));
}
static void rows(Q q){
 reset();
 float u=s.dims.unit();
 Paint slab=box(V{3.6f,.18f,2.4f}*(1/u),SLAB,q);
 V start={1.23f,6,.45f};put(slab,start);slab.orientation={};
 for(int axis=1;axis<=3;axis+=2)for(int sign=-1;sign<=1;sign+=2){
  V step=directionOf(axis)*(sign*component(slab.span,axis)),error=directionOf(4-axis)*(.27f/u);
  Paint p=slab;Cell cell;
  V hit=start+rotate(q,step*.5f+error);
  assert(m.placeFree(s,0,axis-1,sign,hit,cell,p)&&m.flushRow&&m.aligned);
  assert(near(envelope(position(cell,s.phase),p).center,start+rotate(q,step)));
  m.alignMode=2;p=slab;
  assert(m.placeFree(s,0,axis-1,sign,hit,cell,p)&&!m.flushRow);
  assert(near(envelope(position(cell,s.phase),p).center,start+rotate(q,step+error)));
  m.alignMode=0;
 }
 V step=rotate(q,{0,0,slab.span.z});
 slab.orientation=s.orientation[0];
 put(slab,start+step+rotate(q,{.136f,0,0}));
 selectFirst(2);assert(!m.lineUpSlabs(s,0));
 assert(near(s.center(0),start)&&near(s.center(1),start+step)&&!solidsOverlap(s,0,1));
 assert(m.undo(s,false,options)&&!near(s.center(1),start+step));
 if(ab(q.y)>.01f||q.w==1.f){
  reset();put(slab,{0,m.floorPlane+.5f*slab.span.y,0});slab.orientation={};
  Cell cell;V cursor=step+rotate(q,{.14f,0,.03f});
  assert(m.placeFree(s,-1,1,1,cursor,cell,slab)&&m.flushRow);
  assert(near(envelope(position(cell,s.phase),slab).center,s.center(0)+step));
 }
}
int main(){
 allFaces();group();gap();rows({0,0,0,1});rows(axisTurn({0,1,0},.56f));rows(axisTurn({1,0,0},.41f));
 puts("Face docking: 36 face pairs, point anchors, group weld, collision rollback, profile gap and slab rows PASS");
}
