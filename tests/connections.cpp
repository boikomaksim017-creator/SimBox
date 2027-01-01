#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>

static Simulation sim;
static Scene s;
static Options o;
static MapFile file;

static int part(Cell c,V size,int kind,float kg,V shift={}){
 int i=s.n;s.add(c.x,c.y,c.z,kg);
 s.form[i]=CUBOID;s.span[i]=size;s.shift[i]=shift;
 s.member[i].kind=kind;
 if(kind)s.member[i].align(kind==COLUMN||kind==SLAB?2:1);
 if(kind>=I_BEAM)s.member[i].wall=.02f;
 return i;
}
static void reset(){
 s.make(3);o.defaults();o.duration=1;o.gravity=10;o.drag=0;
}
static void run(){while(sim.busy)assert(sim.step());}

static void cantilever(){
 // Only the weld can support a sideways beam. Include the moment of
 // the weight, reverse the pair and change the map scale and substeps.
 for(int pass=0;pass<2;pass++){
  reset();s.add(0,0,0);
  int i=part({1,0,0},{2.4f,.3f,.3f},BEAM,140,{-.004f,.146f,0});
  s.joints[s.jointCount++]={pass?i:0,pass?0:i,6};
  if(pass){o.sub=5;s.dims.edge=blockSide*.5f;}
  assert(sim.begin(s,o));
  auto& r=sim.connections;run();
  assert(r.brokenAt[0]<0&&r.broken==0);
  assert(len(sim.now[i].p-s.center(i))<.0001f);
  assert(ab(r.peak[0]-1.4f*root(1.f+4.f*4.f))<.001f);
  assert(sim.previous.total==1&&sim.previous.failed==0&&sim.previous.id<0);
  assert(sim.previous.kg==s.kg[0]+s.kg[i]);
  s.joints[0].limit=5;
  assert(sim.begin(s,o));run();
  assert(r.broken==1&&r.brokenAt[0]>0&&r.brokenAt[0]<.01);
  assert(r.demand[0]>5&&r.peak[0]==r.demand[0]);
  assert(sim.now[i].p.y<s.center(i).y-.1f);
  assert(sim.previous.total==1&&sim.previous.failed==1&&!sim.previous.id);
  // A new bake restores the original connection, never the broken state.
  assert(sim.begin(s,o)&&!r.broken&&r.brokenAt[0]<0&&r.peak[0]==0);
  s.shift[i].x+=.01f;
  assert(!sim.begin(s,o)); // gap
 }
}

static void compression(){
 reset();
 // The slab sends 3 kN to the beam. The beam and slab together send
 // 4 kN to each column, even though no body has any initial velocity.
 int a=part({-2,0,0},{.4f,1.8f,.4f},COLUMN,500);
 int b=part({2,0,0},{.4f,1.8f,.4f},COLUMN,500);
 int beam=part({-2,3,0},{3,.6f,.4f},I_BEAM,500);
 int slab=part({-1,4,0},{1.8f,.17f,.5f},SLAB,300);
 s.joints[s.jointCount++]={a,beam,3.8f};
 s.joints[s.jointCount++]={beam,b,4.2f};
 s.joints[s.jointCount++]={slab,beam,3.1f};
 assert(sim.begin(s,o)&&sim.rest.active(slab));run();
 auto& r=sim.connections;
 assert(r.broken==1&&r.brokenAt[0]>=0&&r.brokenAt[1]<0&&r.brokenAt[2]<0);
 assert(ab(r.peak[0]-4)<.001f&&ab(r.peak[1]-4)<.001f&&ab(r.peak[2]-3)<.001f);
 // Bearing contact still carries compression after a seam breaks.
 assert(len(sim.now[slab].p-s.center(slab))<.0001f);
 assert(sim.previous.failed==1&&sim.previous.kg==1300);
 // A welded stack of ordinary rectangular pieces works without a profile.
 reset();
 a=part({0,0,0},{.6f,.6f,.6f},PLAIN,100);
 b=part({0,1,0},{.3f,.6f,.3f},PLAIN,150);
 s.joints[s.jointCount++]={a,b,1};
 assert(sim.begin(s,o)&&sim.rest.active(b));run();
 assert(r.broken==1&&ab(r.peak[0]-1.5f)<.001f);
}

static void freeFall(){
 reset();
 int a=part({0,12,0},{.6f,.3f,.4f},CHANNEL,300);
 int b=part({1,12,0},{1.2f,.3f,.4f},BEAM,600);
 s.joints[s.jointCount++]={a,b,.01f};
 assert(sim.begin(s,o));run();
 auto& r=sim.connections;
 assert(!r.broken&&r.peak[0]<.01f&&sim.now[a].p.y<s.center(a).y-4);
 // The entire incident momentum stays in the scene after the break.
 assert(sim.begin(s,o));
 sim.body[b].vx=4;
 assert(sim.step()&&r.broken==1&&sim.body[b].vx>3.99f&&ab(sim.body[a].vx)<.01f);
 // Equal and opposite constraint impulses, including torques.
 s.joints[0].limit=10000;
 assert(sim.begin(s,o));
 sim.body[b].vz=1;
 assert(sim.step()&&!r.broken);
 assert(ab(300*sim.body[a].vz+600*sim.body[b].vz-600)<.1f);
 assert(len(vector3(sim.body[a].omega)-vector3(sim.body[b].omega))<.001f);
 run();
 V d=sim.now[b].p-sim.now[a].p;
 assert(len(d-rotate(sim.now[a].q,s.center(b)-s.center(a)))<.002f);
}

static void impact(){
 // Two identical consoles and falling weights. Both connections hold
 // the static loads. The weaker one fails on impact, not at t=0.
 reset();o.defaults();o.duration=2;o.iterations=o.sub=4;
 for(int k=0;k<2;k++){
  int x=k?3:-7;
  s.add(x,0,0,500);
  int a=part({x,1,0},{.55f,3,.55f},COLUMN,1000,{0,-.008f,0});
  int b=part({x+1,5,0},{2.4f,.3f,.3f},BEAM,140,{-.025f,.292f,0});
  part({x+3,8,0},{.5f,.5f,.5f},PLAIN,140);
  s.joints[s.jointCount++]={a-1,a,1500};
  s.joints[s.jointCount++]={a,b,k?1000.f:100.f};
 }
 assert(sim.begin(s,o));run();
 auto& r=sim.connections;
 assert(r.broken==1&&r.brokenAt[1]>.45&&r.brokenAt[1]<.6);
 assert(r.peak[1]>100&&r.peak[3]<1000);
 assert(sim.now[2].p.y<.5f&&sim.now[6].p.y>3.4f);
 assert(sim.cache.massAt(.25,o.rate).failed==0&&sim.cache.massAt(1,o.rate).failed==1);
}

static void restore(){
 reset();s.add(0,0,0);
 int a=part({0,1,0},{.55f,3,.55f},COLUMN,1000,{0,-.008f,0});
 int b=part({1,5,0},{2.4f,.3f,.3f},BEAM,140,{-.025f,.292f,0});
 s.joints[s.jointCount++]={0,a,500};
 s.joints[s.jointCount++]={a,b,3};
 assert(sim.begin(s,o));
 while(sim.tick<12)assert(sim.step());
 auto& r=sim.connections;
 assert(r.broken==1&&r.brokenAt[1]>0&&r.brokenAt[0]<0);
 auto& log=sim.lattice.debris.log;
 assert(log.count==1&&log.cues[0].kind==WELD&&log.cues[0].time==r.brokenAt[1]);
 double when=r.brokenAt[1];float force=r.peak[1];
 Recovery save={};save.inspect(true);save.discard();
 assert(save.save(sim,file,s,o));run();
 Pose finalPose=sim.now[b];float peak=r.peak[0];
 s.make(0);assert(sim.begin(s,o));
 assert(!log.count);
 Recovery boot={};assert(boot.inspect(true)&&boot.restore(sim,file,s,o));
 assert(sim.tick==12&&r.broken==1&&r.brokenAt[1]==when&&r.peak[1]==force);
 run();
 assert(peak==r.peak[0]&&r.broken==1);
 assert(log.count==1&&log.cues[0].type==FASTENER_BREAK&&log.cues[0].time==when);
 assert(!memcmp(&finalPose,&sim.now[b],sizeof(Pose)));
 boot.discard();
}

int main(){
 sim.detect();
 cantilever();compression();freeFall();impact();restore();
 sim.stop();
 puts("Structural joints: moment, load transfer, rupture, free flight and checkpoint PASS");
}
