#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include "../src/world_loads.hpp"
#include <cassert>

static Scene scene;
static LoadPath loads;
static MapEditor m;
static Options options;
static void reset(float edge=1.f){
 scene.make(3);scene.dims.edge=edge;m.defaults();m.reset(scene);m.history.clear();
}
static void support(V center,V span,Q q={}){
 Paint ink=palette[0].paint;ink.form=CUBOID;ink.span=span;ink.orientation=q;
 ink.kg=densities[0]*paintVolume(ink,scene.dims.edge);
 Cell cell;assert(m.freePosition(scene,center,ink,cell));
 assert(m.colliding(scene,cell,ink)<0);
 m.append(scene,cell,ink);
}
static Paint place(int axis,int kind,bool reverse=false){
 m.chooseMember(scene,kind);float volume=paintVolume(m.brush,scene.dims.edge);
 m.orientMember(axis,false);m.resizeBar(scene,true,volume);
 Paint p=m.brush;Cell c;
 int a=0,b=0;
 assert(!m.spanBeam(scene,reverse,1-int(reverse),p,c,&a,&b));
 assert(rotate(scene.rotation(reverse),directionOf(a)).y>0);
 assert(rotate(scene.rotation(1-int(reverse)),directionOf(b)).y>0);
 assert(scene.n==2&&!m.history.cursor);
 assert(p.member==m.brush.member);
 for(int i=1;i<=3;i++)if(i!=axis)assert(component(p.span,i)==component(m.brush.span,i));
 assert(ab(p.kg/paintVolume(p,scene.dims.edge)-densities[p.surface.kind])<.01f);
 m.previewFree(scene,c,p);assert(!m.blocked&&!m.overflow&&m.apply(scene));
 assert(scene.n==3&&!solidsOverlap(scene,0,2)&&!solidsOverlap(scene,1,2));
 return p;
}
static void fail(int a=0,int b=1){
 Paint p=m.brush;Cell c={-5,17,3};
 assert(m.spanBeam(scene,a,b,p,c));
 assert(equal(c,{-5,17,3})&&samePaint(p,m.brush)&&!m.history.cursor);
}
static void stepped(float edge,float angle){
 reset(edge);
 Q q=axisTurn({0,1,0},angle);
 V x=rotate(q,{1,0,0});
 float y=m.floorPlane;
 support(V{0,y+1,0}-x*2,{.6f,2,.8f},q);
 support(V{0,y+2,0}+x*2,{.4f,4,.8f},q);
 V a=x*(-2.3f)+V{0,y+2,0},b=x*1.8f+V{0,y+4,0};
 for(int axis=1;axis<=3;axis++)for(int rev=0;rev<=1;rev++){
  Paint p=place(axis,rev?I_BEAM:BEAM,rev);
  V along=rotate(p.rotation(),directionOf(axis));
  V normal=rotate(p.rotation(),directionOf(axis==2?3:2));
  V bottom=scene.center(2)-normal*(component(p.span,axis==2?3:2)*.5f);
  assert(len(along-unit(b-a)*(rev?-1.f:1.f))<.00001f);
  assert(ab(dot(bottom-a,normal))<fitTolerance&&ab(dot(bottom-b,normal))<fitTolerance);
  assert(normal.y>0&&component(p.span,axis)>len(b-a));
  Pose poses[]={scene.pose(0),scene.pose(1),scene.pose(2)};
  loads.solveAttached(scene,poses,9.81f,nullptr,0);
  assert(!loads.overflow&&!loads.excluded&&!loads.unbalanced&&loads.item[2].supports==2);
  assert(loads.item[0].incoming>0&&loads.item[1].incoming>0);
  assert(ab(float(loads.ground-loads.weight))<.01f);
  // Lever arms must use the true downhill edges, not post centre lines.
  float expected=dot(scene.center(2)-a,x)/dot(b-a,x);
  assert(ab(float(loads.item[1].incoming/loads.item[2].own)-expected)<.00001f);
  poses[2].p.y+=.08f;
  loads.solveAttached(scene,poses,9.81f,nullptr,1);
  assert(!loads.item[0].incoming&&!loads.item[1].incoming&&!loads.item[2].balanced);
  assert(m.undo(scene,false,options)&&scene.n==2);
 }
}
static void coplanar(){
 reset();
 Q q=spin(axisTurn({0,1,0},.36f),axisTurn({0,0,1},.49f));
 V mid={0,4,0},along=rotate(q,{1,0,0}),normal=rotate(q,{0,1,0});
 support(mid-along*2,{.48f,.12f,.6f},q);
 support(mid+along*2,{.48f,.12f,.6f},q);
 Paint p=place(1,CHANNEL);
 assert(len(rotate(p.rotation(),{0,1,0})-normal)<.00001f);
 V contact;
 assert(jointContact(scene,2,0,contact)&&jointContact(scene,2,1,contact));
 reset();
 support({0,1,0},{.4f,1,.4f});
 support({3,1,2},{.4f,1,.4f});
 p=place(3,BEAM);
 assert(len(rotate(p.rotation(),{0,0,1})-unit({3,0,2}))<.00001f);
 assert(jointContact(scene,2,0,contact)&&jointContact(scene,2,1,contact));
}
static void example(){
 reset();
 float u=scene.dims.unit();
 for(int i=0;i<2;i++){
  float h=(i?3.f:1.6f)/u;
  support({(i?2.f:-2.f)/u,m.floorPlane+.5f*h,0},{.6f/u,h,.6f/u});
 }
 place(1,BEAM);
 Pose poses[]={scene.pose(0),scene.pose(1),scene.pose(2)};
 loads.solveAttached(scene,poses,9.81f,nullptr,0);
 assert(!loads.overflow&&!loads.excluded&&!loads.unbalanced&&loads.item[2].supports==2);
 assert(ab(float(loads.ground-loads.weight))<.01f);
 printf("4 m span: left %.2f kN, right %.2f kN, beam %.2f kN, total %.2f kN\n",
  .001*loads.item[0].incoming,.001*loads.item[1].incoming,.001*loads.item[2].own,.001*loads.ground);
}
static void blocked(){
 reset();
 support({0,1,0},{.5f,1,.5f});support({3,2,0},{.5f,3,.5f});
 support({1,2,0},{.4f,2,1});
 m.chooseMember(scene,BEAM);fail();fail(0,0);fail(0,3);
 assert(scene.n==3);
 reset();
 support({0,1,0},{.5f,1,.5f});support({3,2,2},{.5f,3,.5f});
 m.chooseMember(scene,BEAM);fail(); // isolated point contact
}
int main(){
 options.defaults();
 stepped(1,0);stepped(.592f,.613f);stepped(.45f,-1.7f);
 coplanar();blocked();example();
 puts("Span beam: unequal posts, yaw, pitched faces, profiles, gaps and collision rejection PASS");
}
