#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/world_bearing.hpp"
#include "../src/simulation.hpp"
#include <cassert>

static Scene scene;
static Pose poses[MAX_N];
static LoadPath loads;
static FrameRest rest;
static float degree[MAX_N];
static void near(double a,double b){
 assert(std::abs(a-b)<.00003*maxv(1.,std::abs(b)));
}
static int part(V mid,V size,Q q,float kg,int kind=0,int axis=1){
 int i=scene.n;
 scene.add(0,0,0,kg);
 scene.form[i]=CUBOID;scene.span[i]=size;scene.orientation[i]=q;
 if(kind){
  auto& m=scene.member[i];m.kind=kind;m.align(axis);
  if(m.profile())m.wall=.025f;
 }
 scene.shift[i]=mid-scene.center(i);
 poses[i]=scene.pose(i);
 return i;
}
static void weld(int a,int b){
 V p;assert(jointContact(scene,a,b,p));
 scene.joints[scene.jointCount++]={a,b,80};
}
static void seats(float yawAngle,int kind){
 scene.make(3);
 Q yaw=axisTurn({0,1,0},yawAngle),rot=spin(yaw,axisTurn({0,0,1},.4f));
 auto place=[&](float x,float y){return rotate(yaw,{x,y,0});};
 // Identify a real support dependency that sorting by min Y would reverse.
 // Only the high column has a separate cap. Insert the beam first.
 float c=float(cos(.4)),s=float(sin(.4));
 float left=3+(-2*s-.1f)/c,right=3+(2*s-.1f)/c;
 int beam=part(place(0,3),{5.2f,.2f,.4f},rot,100,kind);
 int cap=part(place(2.2f,right-.12f),{.4f,.24f,.6f},yaw,20);
 int a=part(place(-1.8f,(left+.004f)/2),{.4f,left-.004f,.6f},yaw,40,COLUMN,2);
 int b=part(place(2.2f,(right-.24f+.004f)/2),{.4f,right-.24f-.004f,.6f},yaw,40,COLUMN,2);
 int load=part(place(1,3+(s+.2f)/c),{.5f,.2f,.3f},rot,400,SLAB,2);
 loads.solve(scene,poses,10);
 auto& r=loads.item;
 assert(!loads.overflow&&!loads.excluded&&!loads.unbalanced);
 assert(loads.shapes[cap].bottom>loads.shapes[beam].bottom);
 assert(r[beam].supports==2&&r[load].supports==1);
 near(loads.links[r[load].begin].area,.15);
 near(r[beam].incoming,4000);near(r[beam].sent,5000);
 near(r[a].incoming,1500);near(r[cap].incoming,3500);
 near(r[b].incoming,3700);near(loads.ground,6000);
 for(int i=r[beam].begin;i<r[beam].end;i++){
  const auto& t=loads.links[i];
  assert(t.area==0);
  near(t.jointY,t.below==a?left:right);
 }
 // The limiting friction coefficient is tan(.4) = .42279. Losing
 // traction at a single seat must release the complete stack.
 Options opt;opt.defaults();opt.friction=.43f;
 rest.prepare(loads,scene,opt,poses,degree);
 assert(rest.active(beam)&&rest.active(a)&&rest.active(load));
 scene.surface[a].friction=.5f;
 rest.prepare(loads,scene,opt,poses,degree);
 assert(!rest.active(beam)&&!rest.active(a)&&!rest.active(load));
 scene.surface[a].friction=.58f;
 opt.friction=.42f;
 rest.prepare(loads,scene,opt,poses,degree);
 assert(!rest.active(beam)&&!rest.active(a)&&!rest.active(load));
 // An actual gap below an inclined face, despite overlapping AABBs.
 poses[load].p.y+=.045f;
 loads.solve(scene,poses,10);
 near(r[beam].incoming,0);near(loads.ground,2000);
 auto gap=BearingGap::find(loads,scene.n,load);
 assert(!gap.touching&&gap.below==beam);near(gap.distance,.045);
 poses[beam].p.y+=.015f;
 loads.solve(scene,poses,10);
 assert(!r[beam].connected);near(loads.ground,1000);
}
static Simulation sim;
static void dynamics(){
 scene.make(3);
 Q q=axisTurn({0,0,1},.4f);
 float c=float(cos(.4)),s=float(sin(.4));
 float left=3+(-2*s-.1f)/c,right=3+(2*s-.1f)/c;
 int a=part({-1.8f,(left+.004f)/2,0},{.4f,left-.004f,.6f},{},500,COLUMN,2);
 int b=part({ 2.2f,(right+.004f)/2,0},{.4f,right-.004f,.6f},{},500,COLUMN,2);
 int beam=part({0,3,0},{5.2f,.2f,.4f},q,100,BEAM);
 Options opt;opt.defaults();opt.duration=2;sim.detect();
 assert(sim.begin(scene,opt)&&sim.rest.active(beam)&&!sim.body[beam].pinned);
 while(sim.busy)assert(sim.step());
 for(int i=0;i<scene.n;i++)assert(len(sim.now[i].p-poses[i].p)<.00001f);
 sim.stop();
 // An impact on one support must immediately release all three bodies.
 assert(sim.begin(scene,opt));sim.release(a,{0,0,10});assert(sim.step());
 assert(!sim.rest.active(a)&&!sim.rest.active(b)&&!sim.rest.active(beam));
 while(sim.busy)assert(sim.step());
 assert(len(sim.now[beam].p-poses[beam].p)>.1f);
 sim.stop();
 opt.friction=0;
 assert(sim.begin(scene,opt)&&!sim.rest.active(beam));
 while(sim.busy)assert(sim.step());
 assert(len(sim.now[beam].p-poses[beam].p)>.1f);
 sim.stop();
 opt.defaults();opt.flex=1;
 assert(sim.begin(scene,opt)&&sim.n>scene.n);
 for(int i=0;i<sim.n;i++)assert(!sim.rest.active(i));
 assert(sim.step());sim.stop();
 // Losing the high seat leaves the beam off balance even with friction.
 opt.defaults();scene.shift[b].y-=.05f;
 assert(sim.begin(scene,opt)&&!sim.loads.item[beam].balanced&&!sim.rest.active(beam));
 sim.stop();
}
static void attached(){
 scene.make(3);
 Q q=axisTurn({0,0,1},.31f);
 int beam=part({0,1.7f,0},{4.2f,.25f,.4f},q,100,BEAM);
 int a=part({-1.5f,1.404f,.5f},{.4f,2.8f,.6f},{},70,COLUMN,2);
 int b=part({ 1.5f,1.404f,.5f},{.4f,2.8f,.6f},{},70,COLUMN,2);
 // A vertical side face cannot transmit compression under vertical load.
 loads.solve(scene,poses,10);near(loads.ground,1400);
 assert(!loads.item[beam].connected);
 weld(a,beam);weld(beam,b);
 double breaks[]={.5,.75};
 auto& r=loads.item;
 loads.solveAttached(scene,poses,10,breaks,.1);
 assert(r[beam].jointSupport&&r[beam].supports==2);
 near(r[a].incoming,500);near(r[b].incoming,500);near(loads.ground,2400);
 loads.solveAttached(scene,poses,10,breaks,.51);
 near(r[a].incoming,0);near(r[b].incoming,1000);near(loads.ground,2400);
 loads.solveAttached(scene,poses,10,breaks,.75);
 near(loads.ground,1400);assert(!r[beam].connected);
 loads.solveAttached(scene,poses,10,breaks,0);
 near(r[a].incoming,500);near(r[b].incoming,500);
}
static void voids(){
 scene.make(3);
 Q q=spin(axisTurn({0,1,0},.35f),axisTurn({0,0,1},.28f));
 int tube=part({0,1,0},{1,2,1},q,50,TUBE,2);
 int block=part(poses[tube].p+rotate(q,{0,1.1f,0}),{.2f,.2f,.2f},q,25);
 int n=0;
 loads.solve(scene,poses,10);
 loads.patches(block,tube,[&](const FacePatch&){n++;});
 assert(n==0);
 scene.span[block]={1.1f,.2f,1.1f};
 loads.solve(scene,poses,10);
 double area=0;
 loads.patches(block,tube,[&](const FacePatch& t){area+=t.area;});
 near(area,1-.95*.95);
 // One tipped corner on a slab cannot support a cube.
 scene.make(3);
 part({0,.104f,0},{3,.2f,3},{},40);
 q=axisTurn(unit({1,1,2}),.54f);
 V size={.4f,.4f,.4f};
 int cube=part({0,.204f+fitExtents(q,size*.5f).y,0},size,q,20);
 loads.solve(scene,poses,10);assert(!loads.item[cube].connected);
 near(loads.ground,400);
}
int main(){
 seats(0,BEAM);seats(.73f,I_BEAM);attached();voids();dynamics();
 puts("Inclined bearings, projected reactions, contact heights, weld break, line and point contacts, friction and impact release PASS");
}
