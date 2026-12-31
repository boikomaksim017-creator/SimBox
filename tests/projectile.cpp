#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation w;
static Scene s;
static Options o;
static auto& flight=w.flights[0];
static void run(){
 assert(w.begin(s,o));
 assert(!flight.count&&flight.impactKey()<0);
 while(w.busy){
  bool survey=w.scanning;
  assert(w.step());
  if(survey&&!w.scanning)assert(!flight.count&&flight.impactKey()<0);
 }
 assert(w.cache.frames==o.frames());
}
int main(){
 w.detect();s.make(3);s.add(0,5,0);s.count=1;
 Event& e=s.events[0];
 e={{.48f,s.home[0].y,7},{0,0,-1},0,0,.25f,3,300,1,.20f};
 o.defaults();o.duration=1;o.rate=10;o.gravity=o.drag=0;
 for(int nodes=0;nodes<2;nodes++){
  o.nodes=nodes;o.disk=nodes;
  // The shot traverses many blocks between two frames. The centre
  // line misses the target for both diameters. Only the rim can hit.
  e.diameter=.20f;run();assert(flight.count==1&&flight.first<0);
  assert(len(flight.sample(.24,o).p-e.p)<1.e-6f);
  assert(ab(flight.sample(.26,o).p.z-4)<.0001f);
  e.diameter=.64f;run();assert(flight.first==1);
  auto hit=flight.keys[flight.first];
  float edge=.48f-blockSide*.5f;
  float z=blockSide*.5f+root(.32f*.32f-edge*edge);
  assert(ab(float(hit.time-.25)*e.speed-(7-z))<.003f);
  assert(hit.v.x>0&&hit.v.z>-e.speed);
  auto rewind=flight.sample(hit.time-.001,o).p;
  assert(rewind.z>z&&len(flight.sample(hit.time,o).p-hit.p)<.0001f);
  assert(len(rewind-flight.sample(hit.time-.001,o).p)<1.e-6f);
 }
 // Test the equal and opposite impulses before the structural solve.
 o.nodes=false;o.disk=false;e.diameter=.36f;e.speed=20;e.p.x=0;
 assert(w.begin(s,o));auto state=launch(e);V before=state.v*e.mass;
 auto contact=w.sweepBall(state.p,{0,0,-9},.45f,e.ballRadius());
 assert(contact.id==0);
 w.ballResponse(e,state,contact);
 assert(len(before-state.v*e.mass-vel(w.body[0])*s.kg[0])<.001f);
 e.p={4,2,0};e.dir={1,0,0};o.gravity=9.81f;o.drag=.2f;
 run();assert(flight.first<0&&flight.ground>0);
 auto ground=flight.keys[flight.ground];
 assert(ground.v.y>0&&ab(ground.p.y-e.ballRadius()-.004f)<.001f);
 assert(flight.sample(.5,o).p.x<9&&flight.sample(.5,o).p.y<2);
 e.delay=2;run();assert(!flight.count);
 e.diameter=3.1f;assert(!w.begin(s,o));
 e.diameter=.049f;assert(!w.begin(s,o));
 printf("Projectile: fast edge CCD, mass, bounce, delayed shot, two passes, seek PASS\n");
 w.stop();
}
