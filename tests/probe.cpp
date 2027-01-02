#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation sim;
static Scene scene;
static Options options;
static void check(float actual,double expected){
 if(!(ab(actual-float(expected))<maxv(.001f,.002f*float(expected)))){
  fprintf(stderr,"Probe %.8g expected %.8g\n",actual,expected);assert(false);
 }
}
static Probe at(int frame,int id=0){
 auto p=sim.cache.at(frame);assert(p);return sim.cache.readings(p)[id];
}
static void patches(){
 // A slab with 2 x 1 footprint on a 1 x 1 seat. Four corners carry
 // 20 units together. The same pressure is observed on both sides.
 Particle b[2]={};
 for(auto& a:b){
  a.form=CUBOID;a.kg=10;a.radii={1,.1f,.5f};orient(a,{0,0,0,1});
 }
 b[0].y=1.2f;b[1].y=1;b[1].x=1;
 auto& seats=sim.bearings;seats.count=0;seats.beginSample(2);
 seats.patch(b,0,1,pos(b[0])-pos(b[1]),{0,1,0},.016f,.5f);
 assert(seats.count==4);
 for(int i=0;i<4;i++)seats.points[i].load=5;
 seats.measure(b);check(seats.intensity[0],20);check(seats.intensity[1],20);
 seats.count=0;seats.beginSample(2);
 b[0].y=1.004f;orient(b[0],axisTurn({0,0,1},1.57079633f));
 seats.ground(b,0,.016f,.5f);assert(seats.count==4);
 for(int i=0;i<4;i++)seats.points[i].load=5;
 seats.measure(b);check(seats.intensity[0],100);
 // Only the two vertices along the low edge touch the horizontal seat.
 orient(b[0],{0,0,0,1});orient(b[1],axisTurn({0,0,1},.25f));
 b[0].y=.1f;b[1].x=0;
 b[1].y=.2f+ab(b[1].axis[0].y)+.1f*ab(b[1].axis[1].y);
 seats.count=0;seats.debris=true;
 seats.patch(b,0,1,pos(b[0])-pos(b[1]),{0,-1,0},.016f,.5f);
 assert(seats.count==2);
 seats.count=0;b[1].y+=.01f;
 seats.patch(b,0,1,pos(b[0])-pos(b[1]),{0,-1,0},.016f,.5f);
 assert(!seats.count);seats.debris=false;
}
int main(){
 patches();
 // A separating correction must not inject kinetic energy into loose
 // debris. Existing motion remains untouched if contacts dissipate energy.
 sim.opt.defaults();sim.opt.flex=0;sim.n=2;
 Particle pair[2]={},out[2]={};
 for(int i=0;i<2;i++){
  pair[i].kg=5;pair[i].struck=1-i;out[i]=pair[i];
  out[i].vx=i?2.f:-2.f;
 }
 sim.guardContacts(pair,out);assert(!out[0].vx&&!out[1].vx);
 pair[0].vx=2;out[0].vx=1;
 sim.guardContacts(pair,out);assert(out[0].vx==1);
 sim.detect();
 // Two scales, all four solvers, static gravity and a dynamic contact.
 for(int model=0;model<4;model++){
  options.defaults();options.nodes=model>0;options.impact.enabled=model?model-1:0;
  options.disk=model%2;options.detail.scan=0;options.duration=1;
  scene.make(3);scene.add(0,0,0,20);
  scene.dims.edge=model%2?.28f:.56f;
  assert(sim.begin(scene,options));while(sim.busy)assert(sim.step());
  check(at(5).joules,0);check(at(5).pascals,20*9.81/(scene.dims.edge*scene.dims.edge));
  sim.stop();
  scene.make(3);scene.add(0,4,0,20);
  options.air.vacuum=1;
  assert(sim.begin(scene,options));while(sim.busy)assert(sim.step());
  check(len(at(12).velocity),.2*9.81);
  check(at(12).pascals,0);check(at(12).joules,.5*20*.2*.2*9.81*9.81);
  float highest=0;
  for(int j=25;j<=52;j++)highest=maxv(highest,at(j).pascals);
  assert(highest>500);check(at(12).pascals,0);
  sim.stop();
  printf("Probe model %d, support, flight, floor and seek PASS\n",model);
 }
 Particle body={};body.kg=10;body.omega={0,0,2};
 check(float(ProbeTrack::rigidEnergy(body)),.5*10*4*blockSide*blockSide/6);
 body.form=SPHERE;check(float(ProbeTrack::rigidEnergy(body)),.5*10*4*blockSide*blockSide/10);
 // A 10 N s impulse averaged over 1/60 s on a 0.2 m sphere.
 options.defaults();Flight path={};path.reset();FlightPoint hit={};
 assert(path.record(hit));hit.time=.101;hit.normalImpulse=10;
 assert(path.record(hit));check(path.pressure(.1,options,.2f,10),0);
 check(path.pressure(.11,options,.2f,10),600/(.01*3.14159265));
 check(path.pressure(.12,options,.2f,10),0);path.reset();
 // Use real CCD to check the hit key and the target's recording window.
 options.duration=1;options.gravity=0;options.air.vacuum=1;
 scene.make(3);scene.add(0,2,0,20);
 scene.events[0]={{0,1.5f,3},{0,0,-1},0,0,.2f,10,20,1,.2f};scene.count=1;
 assert(sim.begin(scene,options));while(sim.busy)assert(sim.step());
 const auto& flight=sim.flights[0];assert(flight.first>0);
 const auto& key=flight.keys[flight.first];assert(key.normalImpulse>0&&key.target==0);
 int frame=int(key.time*options.rate)+1;
 check(at(frame-1).pascals,0);assert(at(frame).pascals>0&&at(frame).joules>0);
 assert(flight.pressure(key.time,sim.opt,.2f,10)>0);
 sim.stop();
 puts("Rotational kinetic energy, impulse units, CCD pressure and timing PASS");
}
