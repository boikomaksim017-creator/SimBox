#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation w;
static Scene s;
static Options o;
static auto& flight=w.flights[0];
static Pose poses[MAX_N];
static NodeShape cells[MAX_N];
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
 // The old retry loop advanced through a still-intact face when all
 // six retries referred to the very same unmoved wall.
 s.make(3);
 for(int x=-3;x<=3;x++)for(int y=0;y<9;y++)for(int z=-2;z<=2;z++)s.add(x,y,z);
 o.defaults();o.duration=1;o.nodes=true;o.detail.depth=0;o.detail.fatigue=0;
 o.rate=10;s.count=1;
 e={{0,3.3f,21},{0,0,-1},0,0,0,50,200,1,.20f};
 float sizes[]={.20f,2.f,3.f};
 for(float diameter:sizes){
  e.diameter=diameter;run();
  assert(flight.first==1&&w.lattice.fractures>=28&&w.structure.broken>0&&w.moving>0);
  assert(!w.lattice.debris.live);
  auto hit=flight.keys[flight.first];
  assert(hit.resume>=hit.time&&hit.resume-hit.time<.0042);
  assert(len(flight.sample((hit.time+hit.resume)*.5,o).p-hit.p)<.00001f);
  int front=(3*9+5)*5+4;double released=w.cache.release[front].time;
  assert(released>=hit.time&&released-hit.time<.0042);
  assert(w.cache.sample(hit.time-.00001,o.rate,poses,cells)&&!cells[front].broken);
  assert(w.cache.sample(released+.00001,o.rate,poses,cells)&&(cells[front].broken&NodeShape::rubble));
  auto after=cells[front];
  assert(w.cache.sample(hit.time-.00001,o.rate,poses,cells)&&!cells[front].broken);
  assert(w.cache.sample(released+.00001,o.rate,poses,cells)&&!memcmp(&after,&cells[front],sizeof(after)));
  printf("L0 concrete: %.2f m, %d struts, %d joints, release %.6f s, contact %.6f s\n",
   double(diameter),w.lattice.fractures,w.structure.broken,released,hit.time);
 }
 // An intact reinforced wall must stop the same projectile. Allow 4 cm
 // of elastic deflection but never entry into the next layer.
 for(int i=0;i<s.n;i++)s.set(i,palette[3].paint);
 o.strength=5;e.diameter=.20f;
 run();assert(flight.first>0&&!w.lattice.fractures);
 for(int k=0;k<=2000;k++)assert(flight.sample(k*.0005,o).p.z>1.496f+e.ballRadius()-.04f);
 // A weak projectile does not get a guaranteed fracture. The damage
 // threshold still depends on mass, material and incident velocity.
 for(int i=0;i<s.n;i++)s.set(i,palette[0].paint);
 e.mass=1;e.speed=5;e.p.z=2.1f;o.strength=1;
 run();assert(flight.first>0&&!w.structure.broken&&!w.lattice.fractures);
 // At low recording rates the new pieces must appear in the same
 // substep as the source disappears, even in a disk-backed recording.
 e.mass=50;e.speed=200;e.p.z=21;e.diameter=.36f;
 o.disk=true;o.detail=Detail::standard();o.detail.limit=256;
 run();assert(flight.first>0&&w.lattice.debris.live);
 auto& d=w.lattice.debris;
 for(int k=0;k<200;k++){
  double time=k/1000.;
  assert(w.cache.sample(time,o.rate,poses,cells)&&d.sample(time,o.rate));
  double kg[MAX_N]={};
  for(int j=0;j<d.track.visible;j++){
   auto& f=d.parts[d.track.view[j].id];kg[f.owner]+=f.mass;
  }
  for(int i=0;i<s.n;i++)assert(ab(float(kg[i])-((cells[i].broken&NodeShape::rubble)?s.kg[i]:0.f))<.001f);
 }
 printf("Projectile: fast edge CCD, mass, bounce, delayed shot, two passes, seek PASS\n");
 w.stop();
}
