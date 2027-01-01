#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Cell anchor;
static Paint preview;
static float u;

static void reset(float edge){
 s.make(3);s.dims.edge=edge;u=s.dims.unit();
 m.reset(s);m.defaults();m.alignMode=0;
}
static Paint part(V span,int axis=2,int kind=SLAB){
 Paint p=palette[0].paint;p.form=CUBOID;p.span=span*(1.f/u);
 p.member.kind=kind;p.member.align(axis);
 return p;
}
static V point(V xyz){return xyz*(1.f/u)+V{0,m.floorPlane,0};}
static int put(Paint p,V center){
 Cell c={};
 assert(m.freePosition(s,point(center),p,c));
 assert(m.colliding(s,c,p)<0);
 m.append(s,c,p);return s.n-1;
}
static ProfileBox place(Paint p,V cursor,int hit=-1,int axis=1,int side=1,bool ok=true){
 m.clearPlan();anchor={};preview=p;
 bool free=m.placeFree(s,hit,axis,side,point(cursor),anchor,preview);
 assert(free==ok);
 m.previewFree(s,anchor,preview);
 assert(free==(!m.overflow&&!m.blocked));
 auto b=envelope(position(anchor,s.phase),preview);
 return {(b.center-V{0,m.floorPlane,0})*u,b.half*u};
}
static void near(float v,float expected){assert(ab(v-expected)<.00001f);}

static void roof(float scale){
 reset(scale);
 Paint slab=part({3.6f,.18f,2.4f});
 int floor=put(slab,{0,.09f,0});
 int north=put(part({2.6f,2.4f,.18f},3),{.26f,1.38f,-1.11f});
 int south=put(part({3.6f,2.4f,.18f},3),{0,1.38f,1.11f});
 int east=put(part({.18f,2.4f,2.04f},1),{1.71f,1.38f,0});
 int adjacent=put(slab,{-3.6f,2.67f,0});
 // Looking through the opening at the floor places the new roof on
 // all three walls, leaving it flush with the previous slab.
 auto p=place(slab,{0,.18f,0},floor);
 near(p.center.y-p.half.y,2.58f);near(p.center.x,0);assert(m.aligned);
 // Also when looking directly at the edge of the existing roof.
 p=place(slab,{-1.8f,2.67f,0},adjacent,0,1);
 near(p.center.y,2.67f);near(p.center.x,0);
 // A 25 mm overlap at the side of the bay must dock horizontally
 // instead of jumping to an unintended second layer.
 p=place(slab,{-.025f,1.8f,-1.02f},north,2,1);
 near(p.center.y,2.67f);near(p.center.x,0);
 m.alignMode=2;
 place(slab,{-.025f,1.8f,-1.02f},north,2,1,false);
 // Exact cursor mode retains both in-plane coordinates and overhang.
 p=place(slab,{.0817f,.18f,.4123f},floor);
 near(p.center.x,.0817f);near(p.center.z,.4123f);near(p.center.y,2.67f);
 m.autoHeight=false;
 place(slab,{0,.18f,0},floor,1,1,false);
 m.autoHeight=true;m.atHeight=true;m.heightM=1.5f;
 p=place(part({.4f,.18f,.4f}),{0,1.5f,0});
 near(p.center.y-p.half.y,1.5f);assert(!m.aligned);
 int n=s.n;
 place(slab,{0,1.5f,0},floor,1,1,false);
 assert(m.blocked&&!m.apply(s)&&s.n==n);
 m.heightM=2.58f;
 p=place(slab,{0,2.58f,0});assert(m.aligned&&m.apply(s));
 near(p.center.y,2.67f);V seam;
 assert(jointContact(s,n,north,seam)&&jointContact(s,n,south,seam));
 assert(jointContact(s,n,east,seam)&&jointContact(s,n,adjacent,seam));
 for(int i=0;i<n;i++)assert(!solidsOverlap(s,i,n));
 m.cancel();
}
static void ground(float scale){
 reset(scale);
 auto slab=part({3.6f,.18f,2.4f});
 for(int j=0;j<20;j++){
  float x=.00315f*j,z=1.3423f-.00127f*j;
  auto p=place(slab,{x,0,z});
  near(p.center.x,x);near(p.center.y,.09f);near(p.center.z,z);
  assert(!m.aligned);
 }
 // An unrelated hanging plate and a distant column cannot lift the slab.
 put(slab,{0,6,0});
 put(part({.4f,5,.4f},2,COLUMN),{2.35f,2.5f,0});
 near(place(slab,{}).center.y,.09f);
 // A narrower column and a taller wall both support the footprint.
 put(part({.3f,2,.3f},2,COLUMN),{-.9f,1,0});
 put(part({.18f,3.27f,2.4f},1),{1.71f,1.635f,0});
 auto p=place(slab,{});
 near(p.center.y-p.half.y,3.27f);
 // Free mode still refuses a one millimetre penetration.
 m.atHeight=true;m.heightM=3.269f;
 place(slab,{},-1,1,1,false);assert(m.blocked&&!m.aligned);
 m.heightM=3.27f;place(slab,{});assert(m.aligned);
 m.cancel();m.atHeight=false;
 put(part({3.6f,.2f,.15f},1,BEAM),{0,3.37f,0});
 near(place(slab,{}).center.y,3.56f);
 // Even near the far edge of a matching floor, avoid recentering a
 // full-size slab by half its span. Landing on a top face is a stack.
 reset(scale);
 int floor=put(slab,{0,.09f,0});
 p=place(slab,{1.79f,.18f,.37f},floor);
 near(p.center.x,1.79f);near(p.center.z,.37f);near(p.center.y,.27f);
}
static void capToggle(float scale){
 reset(scale);
 Paint slab=part({3.6f,.18f,2.4f});
 int post=put(part({.4f,2,.4f},2,COLUMN),{0,1,0});
 int wall=put(part({.18f,3.27f,2.4f},1),{5,1.635f,0});
 m.brush=slab;
 assert(!m.ignoreCap(s,post,1,1));
 near(place(slab,{0,1.3f,.2f},post,2,1).center.y,2.09f);
 m.autoHeight=false;
 assert(m.ignoreCap(s,post,1,1)&&m.ignoreCap(s,wall,1,1));
 assert(!m.ignoreCap(s,post,2,1)&&!m.ignoreCap(s,wall,1,-1));
 near(place(slab,{0,1.3f,.2f},post,2,1).center.y,1.3f);
 near(place(slab,{4.91f,2.25f,0},wall,0,-1).center.y,2.25f);
 place(slab,{},-1,1,1,false);
 // A pinned floor level may line up with a neighbouring slab. Neither
 // aligning to it nor hovering over a post may change the typed height.
 put(slab,{0,2.09f,-2.4f});
 m.atHeight=true;m.heightM=2.f;
 auto p=place(slab,{.27f,2,0},post);
 near(p.center.x,0);near(p.center.y,2.09f);assert(m.flushRow);
 m.alignMode=2;p=place(slab,{.27f,2,0},post);
 near(p.center.x,.27f);assert(!m.flushRow);
 m.alignMode=0;m.heightM=1.999f;
 place(slab,{.27f,1.999f,0},post,1,1,false);
 assert(m.blocked&&!m.flushRow);
}
int main(){
 capToggle(1);capToggle(blockSide);
 roof(blockSide);roof(1);ground(blockSide);ground(1);
 puts("Free coordinates, coplanar roof docking, three supports, absolute height and overlap rejection PASS");
}
