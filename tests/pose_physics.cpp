#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

static Simulation sim;
static Scene s;
static Options options;
static void reset(){
 s.make(3);options.defaults();options.duration=1;options.drag=0;options.gravity=10;
}
static int box(V center,V span,Q q,int kind=0){
 int i=s.n;s.add(0,0,0,20);
 s.form[i]=CUBOID;s.span[i]=span;s.orientation[i]=q;s.member[i].kind=kind;
 if(kind)s.member[i].align(kind==SLAB?2:1);
 if(kind>=I_BEAM)s.member[i].wall=.02f;
 s.shift[i]=center-s.center(i);
 return i;
}
static void sameRotation(Q a,Q b){
 Q d=spin(a,unturn(b));
 assert(len({d.x,d.y,d.z})<.0001f);
}
static void freeBodies(){
 reset();
 Q yaw=axisTurn({0,1,0},.6f);
 s.add(0,0,0);s.orientation[0]=yaw;
 s.add(1,0,0);
 s.add(7,12,0);s.diameter[2]=1.4f;s.orientation[2]=yaw;s.part[2]=1;
 s.add(-7,12,0);s.form[3]=SPHERE;s.diameter[3]=2.4f;
 s.add(-14,12,0);s.form[4]=PRISM;s.diameter[4]=1.6f;
 s.add(17,12,0);s.orientation[5]=axisTurn(unit({1,3,-2}),.74f);
 assert(sim.begin(s,options));
 assert(!sim.body[0].pinned&&sim.body[1].pinned&&!sim.structure.count);
 assert(sim.body[2].form==CUBOID&&sim.body[2].radii.y==.7f);
 assert(sim.body[3].cellScale<1/2.4f&&sim.body[4].radii.x==.8f);
 auto hit=sim.sweepBall(s.center(3)+V{0,3,0},{0,-4,0},0,.1f);
 assert(ab(hit.fraction-.425f)<.0001f);
 for(int k=0;k<6;k++)assert(sim.step());
 Pose replay[6];assert(sim.cache.sample(.052,options.rate,replay));
 sameRotation(replay[5].q,s.rotation(5));
 assert(replay[5].p.y<s.center(5).y);
 sameRotation(sim.cache.at(0)[0].q,yaw);
}
static void weld(bool flex){
 reset();options.flex=flex;
 V center={.26f,8,-.4f};Q q=axisTurn(unit({1,2,3}),.75f);
 box(center,{2.4f,.42f,.42f},q,BEAM);
 box(center+rotate(q,{1.45f,0,0}),{.5f,.28f,.28f},spin(q,axisTurn({1,0,0},.34f)));
 s.joints[s.jointCount++]={0,1,500};
 assert(sim.begin(s,options));
 assert((sim.n>2)==flex);
 if(flex){
  int tip=sim.scene.joints[0].a;
  assert(tip==sim.n-1);
  assert(len(sim.now[tip].p-center-rotate(q,{.9f,0,0}))<.00001f);
 }
 for(int k=0;k<12;k++)assert(sim.step());
 assert(sim.connections.broken==0);
 for(int i=0;i<sim.n;i++){
  // Gravity translates the whole assembly, without a spurious joint torque.
  V d=sim.now[i].p-sim.scene.center(i);
  assert(ab(d.x)<.0001f&&d.y<-.05f&&ab(d.z)<.0001f);
  sameRotation(sim.now[i].q,sim.scene.rotation(i));
 }
}
static void slab(){
 reset();options.flex=1;
 V center={1,7,2};Q q=axisTurn(unit({2,-1,3}),.87f);
 box(center,{1.5f,.15f,1.5f},q,SLAB);
 assert(sim.begin(s,options)&&sim.n==4);
 for(int i=0;i<sim.n;i++){
  V d=rotate(unturn(q),sim.now[i].p-center);
  assert(ab(ab(d.x)-.375f)<.00001f&&ab(d.y)<.00001f&&ab(ab(d.z)-.375f)<.00001f);
  assert(sim.body[i].adjacent[4]); // local diagonal, despite the tilted plane
 }
}
static void profile(){
 reset();options.flex=1;
 V center={1,7,2};Q q=axisTurn(unit({1,3,-2}),.84f);
 box(center,{2.4f,.3f,.4f},q,ANGLE);
 assert(sim.begin(s,options)&&sim.n==4);
 V massCenter={};
 for(int i=0;i<sim.n;i++){
  assert(sim.body[i].sections==2);
  V d=rotate(unturn(q),sim.now[i].p-center);
  assert(ab(d.x-(-.9f+.6f*i))<.00001f&&ab(d.y)<.00001f&&ab(d.z)<.00001f);
  massCenter+=sim.now[i].p*sim.body[i].kg;
 }
 assert(len(massCenter*(1/s.kg[0])-s.center(0))<.00001f);
}
static void attached(){
 reset();Q yaw=axisTurn({0,1,0},.86f);
 V center={.3f,1.004f,.2f};
 box(center,{.4f,2,.4f},yaw);
 box(center+rotate(yaw,{1,0,0}),{1.6f,.2f,.4f},yaw,BEAM);
 s.joints[s.jointCount++]={0,1,500};
 Pose pose[]={s.pose(0),s.pose(1)};
 sim.loads.solveAttached(s,pose,10,nullptr,0);
 auto& r=sim.loads.item[1];
 assert(r.balanced&&r.jointSupport);
 auto e=sim.loads.links[r.begin];
 V expected=center+rotate(yaw,{.2f,0,0});
 assert(len(V{e.x,e.jointY,e.z}-expected)<.00001f);
}
static void bearing(){
 reset();Q yaw=axisTurn({0,1,0},.77f);
 box({0,.104f,0},{4,.2f,.5f},yaw,SLAB);
 box({0,.404f,0},{.3f,.4f,.3f},{});
 // Inside the rotated plate's world bounds, but entirely off the actual plate.
 box({1,.404f,1},{.2f,.4f,.2f},{});
 assert(sim.begin(s,options));
 sim.rest.update(sim.body,sim.n);
 assert(sim.rest.active(0)&&sim.rest.active(1)&&!sim.rest.active(2));
 assert(!sim.loads.excluded&&!sim.loads.item[2].connected);
 assert(ab(float(sim.loads.item[0].incoming)-200)<.001f);
 assert(ab(sim.loads.links[sim.loads.item[1].begin].area-.09f)<.00001f);
}
int main(){
 sim.detect();
 freeBodies();weld(false);weld(true);slab();profile();attached();bearing();sim.stop();
 puts("Rotated free bodies, resized colliders, welded poses, tilted mesh and bearing patches PASS");
}
