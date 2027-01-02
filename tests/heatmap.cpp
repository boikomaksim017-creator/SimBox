#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/heatmap.hpp"
#include <cassert>
#include <cmath>

using Map=HeatMap;
static Map map;
static Simulation sim;
static Scene& s=sim.scene;
static Options options;
static Pose poses[4];
static Probe probes[4];
static NodeShape cells[4];

static void near(double actual,double expected){
 assert(std::abs(actual-expected)<1.e-5*maxv(1.,std::abs(expected)));
}
static double read(int metric,double t,bool segmented=false){
 map.metric=metric;
 assert(map.bodies(s,sim,options,poses,cells,probes,t,segmented,false));
 map.setBounds(s,sim.cache.bounds,options.rate);
 return map.bodyValues[0];
}
static void scales(){
 map.reset();
 for(int i=0;i<Map::COUNT;i++){
  auto item=Map::item(i);
  assert(item.title[0]);
  map.metric=i;map.scale={0,256,true};
  for(int j=0;j<=16;j++)near(map.fraction(map.tick(j/16.)),j/16.);
  near(map.fraction(-100),0);near(map.fraction(500),1);
 }
 map.scale={};map.scale.add(Map::missing);assert(!map.scale.any);
 map.scale.add(42);near(map.fraction(42),0);
 Q grey=map.color(Map::missing),first=map.color(42);
 assert(grey.x!=first.x&&grey.w==1&&first.w==1);
}
static void seek(bool disk){
 s.make(3);s.dims.edge=blockSide*.5f;s.add(0,0,0);
 options.defaults();options.disk=disk;options.duration=1;sim.opt=s.inWorld(options);
 auto& cache=sim.cache;
 assert(cache.init(options,1,nullptr));
 Pose p={{-2,5,-1},{0,0,0,1}};
 Probe start={0,0,{90,-120,0}};assert(cache.put(&p,{},nullptr,&start));
 p.p={1,1,-1};Probe peak={120,4000,{-30,0,0}};assert(cache.put(&p,{},nullptr,&peak));
 p.p.x=0;Probe stop={0,0,{0,0,4}};assert(cache.put(&p,{},nullptr,&stop));
 map.reset();map.prepare(s,sim,options,false);
 assert(!map.available[Map::LAUNCH]&&!map.available[Map::DIAMETER]);
 assert(!map.available[Map::INCOMING]&&!map.available[Map::TORN]);
 map.metric=Map::SPEED;map.cycle(-1);assert(map.metric==Map::WEIGHT);
 map.cycle(1);assert(map.metric==Map::SPEED);
 auto sample=[&](double frame){
  double t=frame/options.rate;
  assert(cache.sample(t,options.rate,poses,cells,probes));return t;
 };
 // Pose changes by 30 m/s on X but the solver recorded 4 m/s on Z.
 double t=sample(2);near(read(Map::SPEED,t),4);near(map.scale.hi,150);
 near(read(Map::PRESSURE,t),0);near(map.scale.hi,4000);
 near(read(Map::VX,t),0);near(map.scale.lo,-90);near(map.scale.hi,90);
 map.perFrame=true;near(read(Map::SPEED,t),4);near(map.scale.hi,4);
 map.perFrame=false;
 t=sample(1);near(read(Map::ENERGY,t),120);near(read(Map::PRESSURE,t),4000);
 near(read(Map::TRAVEL,t),2.5);near(read(Map::SPEED,t),30);
 t=sample(.5);near(read(Map::ENERGY,t),0);near(map.scale.hi,120);
 near(read(Map::POS_X,t),-.25);near(map.scale.lo,-1);near(map.scale.hi,.5);
 near(read(Map::TRAVEL,t),1.25);near(map.scale.hi,2.5);
 near(read(Map::SPEED,t),150);near(read(Map::VY,t),-120);
 t=sample(0);near(read(Map::TRAVEL,t),0);
 cache.clear();
 // Reusing a cache must forget the peak from the previous recording.
 assert(cache.init(options,1,nullptr)&&cache.put(&p,{}));
 t=sample(0);near(read(Map::SPEED,t),0);near(map.scale.hi,0);
 near(read(Map::PRESSURE,t),0);near(map.scale.hi,0);cache.clear();
}
static void flights(){
 Event e={{0,2,0},{1,0,0},0,0,.1f,4,30,1,.2f};
 near(Map::ballValue(Map::DIAMETER,e),.2);
 near(Map::ballValue(Map::MASS,e),4);
 near(Map::ballValue(Map::VOLUME,e)*Map::ballValue(Map::DENSITY,e),4);
 near(Map::ballValue(Map::DELAY,e),.1);near(Map::ballValue(Map::LAUNCH,e),30);
 assert(Map::ballValue(Map::FRICTION,e)==Map::missing);
 e.ball.contact=1;e.ball.friction=.35f;near(Map::ballValue(Map::FRICTION,e),.35);
 // Three short impulses. The first has left the 1/60 s window at the third.
 options.defaults();options.gravity=10;options.drag=0;options.unitScale=.5f;
 Flight path={};path.reset();
 FlightPoint p={{0,2,0},{},e.delay};
 assert(path.record(p));
 p.time=.11;p.normalImpulse=8;assert(path.record(p));
 p.time=.12;p.normalImpulse=7;assert(path.record(p));
 p.time=.13;p.normalImpulse=5;assert(path.record(p));
 p.time=.20;p.normalImpulse=200;assert(path.record(p));
 map.boundsForBall(e,path,options,.15);
 double peak=path.pressure(.12,options,.2f,4);
 near(peak,15*.5*60/(.01*3.14159265));
 near(map.flightBounds[Map::PRESSURE].hi,peak);
 assert(path.pressure(.13,options,.2f,4)<peak);
 path.reset();
 // Neither the apex nor the greatest displacement occurs at an endpoint.
 options.unitScale=1;e.delay=0;p={{0,2,0},{1,3,0},0};
 assert(path.record(p));map.boundsForBall(e,path,options,.5);
 near(map.flightBounds[Map::POS_Y].hi,2.45);
 assert(map.flightBounds[Map::TRAVEL].hi>=len(path.sample(.4,options).p-p.p)-1.e-6);
 path.reset();
}
static void materials(){
 options.defaults();options.flex=1;
 s.make(3);s.dims.edge=blockSide*.5f;
 s.add(0,0,0,125);s.add(1,0,0,1);
 s.form[0]=CUBOID;s.span[0]={2,.4f,.4f};s.surface[0]=palette[3].paint.surface;
 s.member[0].kind=TUBE;s.member[0].align(1);s.member[0].wall=.02f;
 s.form[1]=SPHERE;s.diameter[1]=.5f;
 map.prepare(s,sim,options,false);
 assert(map.available[Map::WALL]&&map.available[Map::YIELD]&&map.available[Map::DIAMETER]);
 near(read(Map::WALL,0),10);assert(map.bodyValues[1]==Map::missing);
 assert(read(Map::DIAMETER,0)==Map::missing);near(map.bodyValues[1],.25);
 near(read(Map::VOLUME,0),.2*.2-.18*.18);
 near(read(Map::DENSITY,0),125/(.2*.2-.18*.18));
 near(read(Map::SIZE_X,0),1);near(read(Map::SIZE_Z,0),.2);
 near(read(Map::WEIGHT,0),125*options.gravity);
 near(read(Map::YOUNG,0),materialLaw(s.surface[0]).E);
 assert(map.bodyValues[1]==Map::missing);
}
static void supports(){
 options.defaults();options.gravity=10;s.make(3);
 for(int i=0;i<2;i++){
  s.add(0,0,0,i?100:10);s.form[i]=CUBOID;s.span[i]={1,1,1};
  V p={0,.504f+i,0};s.shift[i]=p-s.center(i);poses[i]=s.pose(i);
 }
 map.prepare(s,sim,options,false);assert(map.available[Map::GROUND]);
 near(read(Map::GROUND,0),1100);near(read(Map::INCOMING,0),1000);
 near(read(Map::SHARE,0),100);near(read(Map::BALANCE,0),1);
 poses[1].p.y+=1;near(read(Map::INCOMING,.5),0);
 near(read(Map::GROUND,.5),100);near(map.scale.hi,1100);
 s.joints[0]={0,1,100};s.jointCount=1;sim.connections.brokenAt[0]=.5;
 near(read(Map::TORN,.5),1);near(read(Map::TORN,.49),0);
 near(read(Map::JOINTS,.49),1);near(read(Map::JOINTS,.5),0);
 sim.mesh.firstJoint=0;sim.mesh.source[0]=sim.mesh.source[1]=0;
 near(read(Map::CUTS,.5,true),1);near(map.bodyValues[1],1);
 near(read(Map::CUTS,.49,true),0);
}
static void nodes(){
 options.defaults();options.nodes=true;
 s.make(3);s.add(0,0,0);s.add(1,0,0);
 map.prepare(s,sim,options,false);
 assert(map.available[Map::FRAGMENTS]&&!map.available[Map::SUPPORTS]);
 auto& d=sim.lattice.debris;
 d.used=3;d.parts[0].owner=1;d.parts[1].owner=d.parts[2].owner=0;
 d.track.visible=2;d.track.view[0].id=2;d.track.view[1].id=1;
 cells[0].broken=NodeShape::rubble|5;
 near(read(Map::INTACT,1),26);near(read(Map::LOST,1),2);
 near(read(Map::FRAGMENTS,1),2);near(map.bodyValues[1],0);
 d.track.visible=0;cells[0].broken=0;
 near(read(Map::INTACT,0),28);near(read(Map::FRAGMENTS,0),0);
 near(map.scale.hi,2);
}
int main(){
 scales();seek(false);seek(true);materials();supports();nodes();flights();
 puts("Heat maps: frame and replay ranges, RAM/disk seeks, flight bounds, pressure, materials, loads and breaks PASS");
}
