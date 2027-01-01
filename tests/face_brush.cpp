#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene scene;
static MapEditor m;
static Options options;
static V stock={.13f,5.63f,-.41f};
static Q q;

static Paint part(V span,int kind=BEAM,int axis=1){
 Paint p=palette[3].paint;
 p.form=CUBOID;p.span=span;p.member.kind=kind;p.member.align(axis);
 if(p.member.profile())p.member.wall=.04f;
 p.kg=densities[3]*paintVolume(p,scene.dims.edge);
 return p;
}
static void put(V center,Paint p){
 Cell cell;
 assert(m.freePosition(scene,center,p,cell));
 assert(m.colliding(scene,cell,p)<0);
 m.append(scene,cell,p);
}
static void start(Paint p){
 m.history.clear();scene.make(3);m.reset(scene);m.defaults();
 m.keepAxes=false;m.alignMode=0;
 p.orientation=q;
 put(stock,p);
}
static V point(V local){return stock+rotate(q,local);}
static bool near(V a,V b){return len(a-b)<.00001f;}
static V place(int signedAxis,V cursor,Paint p){
 Cell cell;
 int n=scene.n;
 m.clearPlan();
 assert(m.placeFree(scene,0,axisIndex(signedAxis)-1,signedAxis>0?1:-1,point(cursor),cell,p));
 assert(m.aligned&&p.turned());
 m.previewFree(scene,cell,p);
 assert(m.amount==1&&samePaint(m.inks[0],p)&&!m.blocked&&!m.overflow);
 V contact;
 assert(m.apply(scene)&&scene.n==n+1&&!solidsOverlap(scene,0,n));
 assert(jointContact(scene,0,n,contact)&&near(contact,m.snapMark));
 assert(near(rotate(scene.rotation(n),{1,2,3}),rotate(q,{1,2,3})));
 V c=envelope(scene.home[n],p).center;
 assert(m.undo(scene,false,options)&&scene.n==n);
 return rotate(unturn(q),c-stock);
}
static void allFaces(){
 Paint beam=part({2.8f,.42f,.66f}),plate=part({.72f,.1f,.42f},SLAB,2);
 start(beam);
 // Roll, pitch and yaw together. No dominant world axis is sufficient,
 // including on the side that normally triggers automatic roof lifting.
 for(int i=-3;i<=3;i++)if(i){
  V ref=directionOf(i)*(.5f*component(beam.span,i));
  V p=place(i,ref,plate);
  assert(near(p,ref+directionOf(i)*(.5f*component(plate.span,i))));
 }
 m.alignMode=1;
 assert(near(place(2,{1.27f,.21f,.31f},plate),{0,.26f,0}));
 m.alignMode=2;
 assert(near(place(2,{.023f,.21f,.031f},plate),{.023f,.26f,.031f}));
 m.alignMode=0;
 assert(near(place(2,{.023f,.21f,.031f},plate),{0,.26f,0}));
 assert(near(place(2,{1.4f,.21f,.33f},part({.24f,.46f,.28f},COLUMN,2)),{1.28f,.44f,.19f}));
 // A turned grid cube offers its physical face, excluding the grid seam.
 start(palette[0].paint);
 assert(near(place(-1,{-blockSide*.5f,0,0},beam),{-blockSide*.5f-1.4f,0,0}));
}
static void profiles(){
 Paint web=part({2,.8f,.4f},I_BEAM),bar=part({.18f,.18f,.32f},BEAM,3);
 start(web);
 m.alignMode=2;
 assert(near(place(3,{.1f,0,.02f},bar),{.1f,0,.18f}));
 assert(near(place(-2,{.1f,.36f,.11f},part({.1f,.1f,.08f})),{.1f,.31f,.11f}));
 // Over-tall bar goes through the flanges although it touches the web.
 Cell cell;
 auto tall=part({.18f,.724f,.32f},BEAM,3);
 assert(!m.placeFree(scene,0,2,1,point({.1f,0,.02f}),cell,tall));
 m.previewFree(scene,cell,tall);
 assert(m.blocked&&!m.apply(scene)&&scene.n==1);
 // The channel's centre of mass and the centre of its stock differ.
 auto channel=part({2,.8f,.4f},CHANNEL);
 start(channel);m.alignMode=1;
 assert(near(place(1,{1,.39f,.08f},channel),{2,0,0}));
 auto tube=part({2,.8f,.4f},TUBE);
 start(tube);m.alignMode=1;
 auto small=part({.4f,.06f,.06f});
 assert(!m.placeFree(scene,0,0,1,point({1,.38f,0}),cell,small)&&!m.aligned);
}
static void worldAxes(){
 q=storedRotation(axisTurn({0,1,0},.8f));
 start(part({2,.5f,.5f}));
 m.keepAxes=true;
 Cell cell;
 auto column=part({.15f,1,.15f},COLUMN,2);
 assert(m.placeFree(scene,0,1,1,point({0,.25f,0}),cell,column));
 assert(!column.turned()&&m.aligned);
 assert(near(envelope(position(cell,scene.phase),column).center,stock+V{0,.75f,0}));
}
int main(){
 options.defaults();
 q=storedRotation(axisTurn(unit({1,3,-2}),1.43f));
 allFaces();profiles();worldAxes();
 puts("Rotated brush: six faces, exact placement, I web, channel, tube void, overlap, world axes PASS");
}
