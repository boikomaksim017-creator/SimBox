#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
#include <initializer_list>

static Simulation w;
static Scene s;
static Options o;
static auto& d=w.lattice.debris;
static auto& f=w.flights[0];
static Pose poses[MAX_N];
static NodeShape cells[MAX_N];

static void run(){
 assert(w.begin(s,o));
 while(w.busy)assert(w.step());
 assert(w.cache.frames==o.frames());
 if(o.adaptive()){
  assert(d.substep==o.duration*o.clockHz());
  assert(d.energy.peakHz<=o.clockHz());
  assert(d.energy.steps>=o.duration*o.baseHz()&&d.energy.steps<=d.substep);
 }
}
static void wall(){
 s.make(3);
 for(int z=0;z<3;z++)for(int x=-2;x<=2;x++)for(int y=0;y<6;y++)s.add(x,y,-z);
 s.events[0]={{0,2.1f,5},{0,0,-1},0,0,.2f,0,200,1,1,4};s.count=1;
}
int main(){
 w.detect();o.defaults();o.duration=1;o.nodes=true;o.detail.depth=0;o.gravity=o.drag=0;
 s.make(3);s.add(0,5,0);
 assert(!o.adaptive()&&o.refinement()==1);
 o.impact={1,4,5000,1};assert(o.clockHz()==3840);
 run();
 assert(d.energy.steps==240&&!d.energy.retries&&!d.energy.clamps);
 assert(ab(w.scene.kg[0]-2400*volume(BLOCK,blockSide))<.001f&&s.kg[0]==48);
 o.impact.enabled=0;run();assert(w.scene.kg[0]==48);
 o.impact.enabled=1;o.impact.byDensity=0;
 o.impact.customHz=16001;assert(!w.begin(s,o));o.impact.customHz=3840;
 s.form[0]=SPHERE;assert(!w.begin(s,o));s.form[0]=BLOCK;
 // Sustained self-weight: contact iterations alternate with the seams.
 // Counting each projection as an impact would dissipate more than the
 // work of gravity, even though no shot has been launched.
 s.make(3);
 for(int y=0;y<20;y++)for(int x=0;x<3;x++)s.add(x,y,0);
 o.gravity=9.81f;o.drag=.12f;o.detail.fatigue=0;o.impact.byDensity=1;run();
 auto energy=d.energy;
 printf("Loaded wall: gravity %.3f, contacts %.3f, residual %.3f J\n",energy.gravity,energy.contacts,energy.residual());
 assert(energy.gravity>0&&ab(float(energy.contacts))<energy.gravity);
 assert(!energy.launch&&!energy.balls&&!energy.clamps);
 s.make(3);s.add(0,5,0);
 o.gravity=o.drag=0;o.detail.fatigue=1;o.impact.byDensity=0;
 // Free flight must not raise the lattice frequency. Check the physical
 // energy at a non-unit scale and the uncoupled recording frequency.
 s.dims.edge=blockSide*.5f;
 s.count=1;s.events[0]={{3,6,0},{1,0,0},0,0,.15f,0,200,1,1,4};
 o.rate=37;run();
 assert(f.count==1&&d.energy.steps==240&&d.energy.peakHz==240);
 assert(ab(float(d.energy.launch*.25-82205008.))<40&&d.energy.residual()==0);
 // Even a very fast direct hit on an unanchored block must exchange
 // momentum exactly before external forces and seam projection.
 wall();assert(w.begin(s,o));
 auto shot=w.scene.events[0];auto ball=launch(shot);
 BallHit hit;hit.id=15;hit.point=s.home[15]+V{0,0,.296f};hit.normal={0,0,1};
 V before=ball.v*shot.mass;
 w.ballResponse(shot,ball,hit);
 V after=ball.v*shot.mass;
 for(V v:w.lattice.state[hit.id].v)after+=v*(s.kg[hit.id]/8.f);
 assert(len(before-after)<.3f);
 assert(w.lattice.requiredHz()>1920);
 int neighbor=s.n/3+hit.id;
 assert(w.lattice.advance(w.structure,w.compute.cpu,w.body,w.now));
 assert(w.structure.broken>0&&len(vel(w.body[neighbor]))>.01f);
 w.stop();
 float speeds[4];int lost[4];
 for(int profile=0;profile<4;profile++){
  o.impact.profile=profile;run();
  auto& e=d.energy;
  assert(f.first==1&&e.retries>0&&e.peakHz>o.baseHz());
  assert(e.launch>82.e6&&e.launch<83.e6&&e.balls>0&&e.balls<e.launch);
  assert(e.contacts>0&&e.fracture>0&&e.chips>0);
  assert(e.residual()==e.residual()&&ab(float(e.residual()))<.25*e.launch);
  assert(w.cache.release[15].time>=f.keys[1].time);
  assert(w.cache.release[15].time-f.keys[1].time<=1./e.peakHz+.000001);
  if(!profile)assert(e.clamps>0&&e.clipping>0);
  if(profile>=2)assert(!e.clamps&&!e.clipping);
  speeds[profile]=len(f.sample(1,o).v);lost[profile]=w.lattice.fractures;
  printf("Nodes+ %d Hz: %d steps, %d clamps, %.3f m/s, %d struts, %.2f%% residual\n",
   e.peakHz,e.steps,e.clamps,speeds[profile],lost[profile],100*e.residual()/e.launch);
 }
 // Compare bulk response, not the exact final order of falling fragments.
 assert(ab(speeds[3]-speeds[2])<.08f*speeds[3]);
 assert(ab(float(lost[3]-lost[2]))<=.25f*lost[3]);
 o.rate=60;run();
 assert(speeds[3]==len(f.sample(1,o).v)&&lost[3]==w.lattice.fractures);
 // Snapshot interpolation must not expose a retired parent and its
 // children at once. Exercise rescan, disk, irregular frames and rewind.
 s.make(3);s.add(0,5,0);s.count=1;
 s.events[0]={{0,3.3f,4},{0,0,-1},0,0,.12f,0,200,1,1,4};
 o.hz=67;o.rate=41;o.disk=true;o.detail.depth=1;o.impact.byDensity=1;run();
 double release=w.cache.release[0].time;
 assert(release>0&&d.used>=8&&d.track.frames==o.frames());
 assert(d.parts[0].born==int(release*o.clockHz()+.5));
 for(double t:{release-.00001,release+.00001,release-.00001,release+.00001}){
  assert(w.cache.sample(t,o.rate,poses,cells)&&d.sample(t,o.rate));
  assert(bool(cells[0].broken&NodeShape::rubble)==(t>release));
  assert(d.track.visible==(t>release?8:0));
 }
 w.stop();
 puts("Nodes+ selection, momentum, convergence and replay PASS");
}
