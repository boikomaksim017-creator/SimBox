#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

static Scene s;
static Pose pose[MAX_N];
static LoadPath loads;
static void check(double actual,double expected){
 assert(std::abs(actual-expected)<.0001*maxv(1.,std::abs(expected)));
}
static int member(int kind,V center,V size,int axis,float kg){
 int i=s.n;
 s.add(0,0,0,kg);
 s.form[i]=CUBOID;s.span[i]=size;s.member[i].kind=kind;
 s.member[i].align(axis);
 if(s.member[i].profile())s.member[i].wall=.1f;
 assert(s.paint(i).validSpan());
 s.home[i]+=center-s.center(i);
 pose[i]={center,{0,0,0,1}};
 return i;
}

// Column heads at y=2.004. Two parallel beams each span a pair of columns.
// The slab still covers both beam widths when shifted by a metre.
static void frame(bool reverse){
 s.make(3);
 int slab=-1,beam[2],foot[2][2];
 for(int j=0;j<7;j++){
  int id=reverse?6-j:j,side=id%2;
  float x=side?2.f:-2.f;
  if(id<4){
   float z=id<2?-1.5f:1.5f;
   foot[side][id/2]=member(COLUMN,{x,1.004f,z},{.5f,2,.5f},2,40);
  }else if(id<6)beam[side]=member(BEAM,{x,2.254f,0},{.5f,.5f,4},3,100);
  else slab=member(SLAB,{0,2.604f,0},{7,.2f,4},2,800);
 }
 auto verify=[&](float offset,float gravity){
  pose[slab].p.x=offset;
  loads.solve(s,pose,gravity);
  assert(loads.item[slab].balanced&&loads.item[slab].supports==2);
  check(loads.item[slab].own,800*gravity);
  check(loads.item[slab].sent,800*gravity);
  for(int side=0;side<2;side++){
   double reaction=800*gravity*(2+(side?offset:-offset))/4;
   const auto& b=loads.item[beam[side]];
   assert(b.balanced&&b.supports==2);
   check(b.incoming,reaction);
   check(b.sent,reaction+100*gravity);
   for(int i:foot[side]){
    const auto& c=loads.item[i];
    assert(c.balanced&&c.supports==0);
    check(c.incoming,(reaction+100*gravity)/2);
    check(c.ground,c.incoming+40*gravity);
   }
  }
  check(loads.ground,1160*gravity);
 };
 verify(0,10);verify(1,10);
 s.dims.edge=blockSide*.5f;
 verify(-1,5); // Fixed masses, SI gravity and a different length scale.
 loads.solve(s,pose,0);
 check(loads.ground,0);
 for(int i=0;i<s.n;i++){
  const auto& a=loads.item[i];
  check(a.own,0);check(a.sent,0);check(a.incoming,0);check(a.ground,0);
 }
 verify(0,10);
 pose[slab].p.y+=.15f;
 loads.solve(s,pose,10);
 check(loads.item[slab].sent,0);
 for(int i:beam)check(loads.item[i].incoming,0);
 check(loads.ground,3600);
}

static void lever(){
 s.make(3);
 int beam=member(I_BEAM,{0,2.254f,0},{.5f,.5f,4},3,100);
 int left=member(COLUMN,{0,1.004f,-1.5f},{.5f,2,.5f},2,40);
 int right=member(COLUMN,{0,1.004f,1.5f},{.5f,2,.5f},2,40);
 member(SLAB,{0,2.604f,.75f},{.5f,.2f,.5f},2,400);
 loads.solve(s,pose,10);
 // 4 kN applied at 3/4 span, plus the 1 kN beam at midspan.
 check(loads.item[beam].incoming,4000);
 check(loads.item[left].incoming,1500);
 check(loads.item[right].incoming,3500);
 check(loads.ground,5800);
 // Move a column away. The free beam cannot hang from one end.
 pose[right].p.x+=2;
 loads.solve(s,pose,10);
 assert(!loads.item[beam].balanced);
 check(loads.item[right].incoming,0);
 for(int i=0;i<s.n;i++)assert(loads.item[i].incoming>=0&&loads.item[i].ground>=0);
 // Even with all the original contacts, a suspended stack has no foundation.
 pose[right].p.x-=2;
 for(int i=0;i<s.n;i++)pose[i].p.y+=1;
 loads.solve(s,pose,10);
 check(loads.ground,0);
 for(int i=0;i<s.n;i++){
  check(loads.item[i].incoming,0);
  check(loads.item[i].sent,0);
 }
}

static void bore(){
 s.make(3);
 int tube=member(TUBE,{0,1.004f,0},{1,2,1},2,80);
 int slab=member(SLAB,{0,2.104f,0},{.2f,.2f,.2f},2,10);
 loads.solve(s,pose,10);
 check(loads.item[tube].incoming,0);
 check(loads.item[slab].sent,0);
 check(loads.ground,800);
 // A wider slab spans the bore and bears on all four walls of one tube.
 s.span[slab]={1.2f,.2f,1.2f};
 loads.solve(s,pose,10);
 assert(loads.item[slab].balanced&&loads.item[slab].supports==1);
 check(loads.item[tube].incoming,100);
 check(loads.ground,900);
}
#include "load_balance.hpp"
static Simulation w;
static void rest(){
 s.make(3);
 int a=member(COLUMN,{-1.5f,1.004f,0},{.5f,2,.5f},2,40);
 int b=member(COLUMN,{ 1.5f,1.004f,0},{.5f,2,.5f},2,40);
 int beam=member(BEAM,{0,2.254f,0},{4,.5f,.5f},1,100);
 int slab=member(SLAB,{.75f,2.604f,0},{.5f,.2f,.5f},2,400);
 Options opt;opt.defaults();opt.duration=2;opt.gravity=10;
 s.dims.edge=blockSide*.5f;
 w.detect();
 for(int pass=0;pass<2;pass++){
  opt.disk=pass!=0;
  assert(w.begin(s,opt)&&w.rest.active(beam)&&!w.body[slab].pinned);
  while(w.busy)assert(w.step());
  for(int i=0;i<s.n;i++)assert(len(w.now[i].p-pose[i].p)<.0001f);
  for(int f=0;f<=120;f+=30){
   auto p=w.cache.at(f);assert(p);
   auto samples=w.cache.readings(p);
   check(samples[a].pascals*ProbeTrack::area(s,a),1900);
   check(samples[b].pascals*ProbeTrack::area(s,b),3900);
   // The beam transfers 5000 N overall. Its highest patch pressure
   // comes from the 4000 N slab on a 0.25 m by 0.25 m seat.
   check(w.loads.item[beam].sent,5000);
   check(samples[beam].pascals,4000/(.25*.25));
   check(samples[slab].pascals*ProbeTrack::area(s,slab),4000);
  }
  w.stop();
 }
 // A disturbed support releases its whole stack to the dynamic contacts.
 assert(w.begin(s,opt));w.release(b,{12,0,0});assert(w.step());
 assert(!w.rest.active(a)&&!w.rest.active(beam)&&!w.rest.active(slab));
 while(w.busy)assert(w.step());
 assert(len(w.now[b].p-pose[b].p)>.5f&&len(w.now[beam].p-pose[beam].p)>.1f);
 w.stop();
}
int main(){
 checkLoadBalance();rest();
 frame(false);frame(true);lever();bore();
 puts("Slab, beam and column load paths, eccentric reactions, gaps and tube bore PASS");
}
