#include <initializer_list>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
#include <type_traits>
static_assert(std::is_trivially_default_constructible_v<Simulation>);
static_assert(std::is_aggregate_v<FlightPages>);

// Reproduce the suspended deck using only normal editor events.
// Keep the west pier and remove the other three near their bases.
static Scene bridge;
static Simulation world;
static Pose sample[MAX_N];

static void charges(){
 bridge.make(2);
 for(float x : {-4.2f,4.2f,13.5f})
  bridge.events[bridge.count++]={{x,1.5f,1.5f},{},36.f,4.7f,.25f,0,0,0};
}
static float eastHeight(double seconds){
 assert(world.cache.sample(seconds,world.opt.rate,sample));
 int count=0;float sum=0;
 for(int i=0;i<bridge.n;i++){
  V p=bridge.home[i];
  if(p.x>6&&p.y>9){sum+=sample[i].p.y;count++;}
 }
 assert(count>0);return sum/count;
}
static void run(Options opt){
 assert(world.begin(bridge,opt));while(world.busy)assert(world.step());
}
static void contacts(){
 Particle a={},b={};
 orient(a,{0,0,0,1});
 orient(b,{0,0,.38268343f,.92387953f});
 Axis normal;float depth;
 // A rotated corner reaches beyond the old spherical approximation.
 assert(overlap3(a.axis,b.axis,ax(.66f,0,0),&normal,&depth));
 assert(depth>.045f&&depth<.065f);
 assert(!overlap3(a.axis,b.axis,ax(.75f,0,0),&normal,&depth));
 assert(extent3(b.axis,ax(0,1,0))>.41f);
}
static void bearingContacts(){
 // One small eccentric kick, without a weld or a resting-stack shortcut.
 // The footprint carries one vertical impulse and balances the couple.
 world.n=1;
 auto& a=world.body[0];a={};a.form=CUBOID;a.radii={1,1,1};
 a.kg=20000;a.y=1.004f;a.vy=-.04f;a.omega.z=.007f;
 orient(a,axisTurn({0,1,0},.26f));
 world.hash(world.body);
 auto& b=world.bearings;
 b.solve(world.body,1,world.grid,.004f,0);
 assert(b.count==4&&ab(a.normalImpulse-800)<.01f);
 assert(len(vel(a))<1.e-6f&&len(vector3(a.omega))<1.e-6f);
 for(int i=0;i<4;i++)assert(b.points[i].load>0);
 // At half a degree the high edge is well clear of the floor.
 // Allow only the actual low edge to carry a reaction.
 orient(a,axisTurn({0,0,1},.009f));
 Axis r;a.y=floorReach(&a,&r)+.004f;a.vy=-.04f;
 world.hash(world.body);
 b.solve(world.body,1,world.grid,.004f,0);
 assert(b.count==2&&a.omega.z<0);
 // An unloaded patch cannot pull a lifting body back down.
 orient(a,{0,0,0,1});a.y=1.004f;a.vy=.02f;a.omega={};a.normalImpulse=0;
 b.solve(world.body,1,world.grid,.004f,.6f);
 assert(a.vy==.02f&&a.normalImpulse==0);
 world.n=0;
}
static void tetherMasonry(){
 bridge.make(3);
 for(int k=0;k<4;k++)bridge.add(k,2,0);
 bridge.joints[0]={0,3,100,ROPE,10,3,3};bridge.jointCount=1;
 world.structure.build(bridge,1);
 assert(world.structure.count==3);
}
static float freeResponse(int sub,int side){
 // A sub-threshold hit excites an intact, symmetric stack. It must move
 // through equilibrium, reverse direction and settle without losing blocks.
 bridge.make(3);
 for(int y=0;y<10;y++)for(int x=-1;x<=1;x++)for(int z=-1;z<=1;z++)
  bridge.add(float(x),float(y),float(z));
 bridge.events[bridge.count++]={{side*1.1f,5.25f,0},{},2.4f,2.1f,.25f,0,0,0};
 Options o;o.defaults();o.duration=6;o.sub=sub;run(o);
 float low=0,high=0,tail=0;int roof=85;
 for(int k=0;k<world.cache.frames;k++){
  float x=world.cache.at(k)[roof].p.x;
  if(k<=15)assert(ab(x)<.00001f);
  if(k>300)tail=maxv(tail,ab(x));
  low=minv(low,x);high=maxv(high,x);
 }
 printf("Flex intact: side %d, sub %d, min/max %.5f/%.5f m, tail %.5f m, released %d\n",
  side,sub,low,high,tail,world.moving);fflush(stdout);
 assert(!world.moving&&low<-.004f&&high>.004f&&tail<.45f*maxv(-low,high));
 assert(world.cache.at(24)[roof].p.x*side<0);
 return maxv(high,-low);
}
static int overload(float joint,float load){
 // Identical eccentric beams. Only the supporting face is weakened.
 bridge.make(3);
 bridge.add(0,0,0);bridge.add(-1,1,0);bridge.add(0,1,0);bridge.add(1,1,0,load*blockKg);
 bridge.surface[0].bond=joint;
 bridge.events[bridge.count++]={{.9f,.9f,0},{},.1f,.5f,.05f,0,0,0};
 Options o;o.defaults();o.duration=3;
 assert(world.begin(bridge,o));
 auto& face=world.structure.joints[world.structure.link[2][3]];
 float demand=face.demand;
 int lost=0;
 while(world.busy){assert(world.step());if(world.moving&&!lost)lost=world.tick;}
 printf("Flex overload: mass %.2f, bond %.2f, initial load %.3f, first release tick %d, damage %.3f\n",load,joint,demand,lost,face.damage);fflush(stdout);
 if(joint<1){
  assert(demand>1&&lost>2&&face.damage>=1&&face.broken&&world.linksLost==1);
  assert(world.now[3].p.y<bridge.home[3].y-.2f);
 }else assert(!lost&&demand<1&&!face.broken);
 return lost;
}
// Rebuilding connectivity must not pull the roof back to the edit pose.
// A lateral pulse is followed by local loss of support during the swing.
static void continuity(bool changeCourse,int sub){
 bridge.make(1);
 bridge.events[bridge.count++]={{1.8f,12.15f,2.7f},{},1.6f,5.35f,.65f,0,0,0};
 Options o;o.defaults();o.duration=2;o.sub=sub;
 assert(world.begin(bridge,o));
 int roof=bridge.n-1;
 while(world.tick<o.hz*sub*11/10)assert(world.step());
 int oldRoot=world.owner[roof];assert(oldRoot>=0);
 int from=world.structure.broken;
 V x=world.now[roof].p,v=vel(world.body[roof]);
 assert(len(x-bridge.home[roof])>.015f&&len(v)>.001f);
 if(changeCourse){
  for(int i=0;i<bridge.n;i++){
   V p=bridge.home[i];
   if(p.y>4.8f&&p.y<5.4f&&p.x>1.7f)world.release(i,{2,0,0});
  }
 }else world.release(0,{-2,0,0});
 world.recheck=true;
 assert(world.step());
 int root=world.owner[roof];assert(root>=0);
 int to=world.structure.broken;
 V step=world.now[roof].p-x;
 float dt=1.f/(o.hz*sub),error=len(step-v*dt);
 printf("Recoil: broken %d->%d, root %d->%d, sub %d, displacement %.6f m, step %.6f m, prediction error %.7f m, speed %.4f -> %.4f m/s\n",
   from,to,oldRoot,root,sub,len(x-bridge.home[roof]),len(step),error,len(v),len(vel(world.body[roof])));fflush(stdout);
 assert(to>from);
 if(changeCourse)assert(root==oldRoot);else assert(root!=oldRoot);
 assert(error<.002f/sub);
}
// Scan the entire interval, including the two adjacent 60 Hz samples
// around 1.44 s. A frozen roof or one that detached early cannot pass.
static void traceSide(float x,float y,float power,float radius){
 bridge.make(1);bridge.events[bridge.count++]={{x,y,2.7f},{},power,radius,.65f,0,0,0};
 Options o;o.defaults();o.duration=2;assert(world.begin(bridge,o));
 int roof=bridge.n-50;float peak=0,swing=0;int frame=0;int from=0,to=0,changes=0;
 while(world.busy){
  V p=world.now[roof].p,v=vel(world.body[roof]);int level=world.structure.broken;
  assert(world.step());
  assert(!world.body[roof].live);
  int next=world.structure.broken;
  V recorded=world.cache.at(world.tick)[roof].p;
  assert(len(recorded-world.now[roof].p)<1.e-6f);
  float jump=len(recorded-p-v*(1.f/60));
  if(world.tick>60){
   swing=maxv(swing,len(recorded-bridge.home[roof]));
   if(next>level)changes++;
  }
  if(world.tick==61||world.tick==86||world.tick==87||world.tick==108)
   printf("Recoil frame %d: broken %d->%d, deflection %.5f m, step %.5f m, speed %.4f m/s\n",
    world.tick,level,next,len(recorded-bridge.home[roof]),len(recorded-p),len(vel(world.body[roof])));

  if(world.tick>40&&jump>peak){peak=jump;frame=world.tick;from=level;to=next;}
 }
 printf("Recoil scan: x=%.1f y=%.1f power %.1f r=%.2f max error %.5f m at %d, broken %d -> %d, moving %d\n",
  x,y,power,radius,peak,frame,from,to,world.moving);fflush(stdout);
 assert(peak<.01f&&swing>.05f&&changes>0);
}
static void atmosphere(){
 Options o;o.defaults();o.duration=1;o.detail.scan=0;
 FlightPoint p={{0,12,0},{10,0,0},0};
 auto air=p.at(1,o);
 o.air.fog=0;assert(air.p.x==p.at(1,o).p.x);
 o.air.density*=2;auto dense=p.at(1,o);
 o.air.vacuum=1;auto vacuum=p.at(1,o);
 assert(ab(vacuum.p.x-10)<.00001f&&ab(vacuum.p.y-7.095f)<.00001f);
 assert(dense.p.x<air.p.x&&air.p.x<vacuum.p.x&&vacuum.v.x==10);
 o.air.vacuum=0;o.air.density=0;assert(!o.airDrag()&&p.at(1,o).p.x==10);
 o.air.density=-1;bridge.make(3);bridge.add(0,20,0);assert(!world.begin(bridge,o));
 o.air=Atmosphere::standard();o.drag=1.f;
 for(bool nodes:{false,true}){
  o.nodes=nodes;float drop[2];
  for(int mode=0;mode<2;mode++){
   o.air.vacuum=mode;
   assert(world.begin(bridge,o));
   while(world.busy)assert(world.step());
   drop[mode]=bridge.home[0].y-world.now[0].p.y;
   world.stop();
  }
  assert(drop[0]>3.3f&&drop[0]<4.f&&ab(drop[1]-4.905f)<.12f);
 }
 printf("Atmosphere: vacuum, density, independent fog and gravity in both solvers PASS\n");
}
static void localImpact(){
 Options o;o.defaults();o.nodes=true;o.impact={2,1,9600,1};o.duration=1;
 o.detail.depth=0;o.gravity=o.drag=0;o.rate=37;
 bridge.make(3);bridge.add(0,4,0);bridge.count=1;
 auto& e=bridge.events[0];e={{.032f,2.73f,2},{0,0,-1},0,0,.98f,100,300,1,.05f};
 auto& trace=world.local;auto& d=world.lattice.debris;
 auto& flight=world.flights[0];
 auto bake=[&](){
  assert(world.begin(bridge,o));
  while(world.busy)assert(world.step());
  assert(trace.count==o.frames()&&d.track.frames==o.frames());
  assert(trace.frames[0].cuts==0&&trace.frames[o.rate].cuts==trace.cuts);
  assert(d.energy.peakHz<=o.clockHz()&&trace.maxDeltaP<.1&&trace.maxDeltaE<4);
  assert(!trace.invalid&&flight.first>0&&trace.checks>0);
  assert(trace.distance(0,flight,.9)==0);
  double mass=d.cells[0].retired?0:world.scene.kg[0];
  for(int j=0;j<d.used;j++)if(!d.parts[j].dead)mass+=d.parts[j].mass;
  assert(ab(float(mass-world.scene.kg[0]))<.01f);
 };
 o.spatialMM=9;assert(!world.begin(bridge,o));o.spatialMM=501;assert(!world.begin(bridge,o));
 o.spatialMM=160;int clock=o.clockHz();bake();
 assert(trace.cuts>=2&&ab(trace.smallest-148)<.01f&&d.energy.surfaces>0);
 float coarse=trace.smallest;
 o.spatialMM=80;assert(o.clockHz()==clock);bake();
 assert(trace.smallest<coarse&&ab(trace.smallest-74)<.01f&&trace.loose>0);
 assert(d.energy.crush>0&&d.energy.deform>0);
 double release=world.cache.release[0].time;
 assert(release>=flight.keys[flight.first].time);
 static NodeShape shapes[MAX_N];
 for(double t:{1.,release-.00001,release+.00001,0.,1.}){
  assert(d.sample(t,o.rate)&&world.cache.sample(t,o.rate,sample,shapes));
  assert(bool(shapes[0].broken&NodeShape::rubble)==(t>=release));
  assert((d.track.visible>0)==(t>=release));
 }
 o.impact.profile=0;
 assert(o.clockHz()<clock&&o.spatialMM==80);
 o.detail.limit=8;bake();
 assert(d.live==8&&d.blocked&&trace.cuts==1);
 o.detail.limit=128;e.delay=.1f;e.speed=4;e.mass=.1f;bake();
 assert(!trace.cuts&&!d.used&&d.energy.surfaces==0&&flight.keys[flight.first].v.z>0);
 // A second impact on the same cell uses its remaining work capacity.
 BallHit hit;hit.id=0;
 LocalWork fresh={},worn={};fresh.evaluate(d,hit,10,.1f,1);
 d.cells[0].compaction=.5f;worn.evaluate(d,hit,10,.1f,1);
 assert(worn.cost==.5f*fresh.cost);
 world.stop();
 printf("Nodes++: independent space/time, weak contact, mass, budget and seek PASS\n");
}
// Reach the old key limit close to the end of a ten-second run without
// depending on the exact order of thousands of fragment collisions.
static void longReplay(){
 Options o;o.defaults();o.nodes=true;o.impact={1,1,3840,0};o.detail.depth=0;
 o.gravity=o.drag=0;o.disk=true;
 bridge.make(3);bridge.add(0,0,0);bridge.count=1;
 bridge.events[0]={{0,4,0},{1,0,0},0,0,.65f,0,300,1,2,4};
 assert(world.begin(bridge,o));
 while(world.tick<584)assert(world.step());
 auto& f=world.flights[0];assert(f.count==1);
 auto point=f.keys[0];
 for(int i=1;i<=12001;i++){
  point.time=1.+i*.0007;point.p.x=i*.01f;point.depth=i*.001f;
  assert(f.record(point));
 }
 assert(f.count==12002&&world.step());
 FlightTrial trial;
 trial.begin(world.flights,world.fired,1,world.lattice.debris);
 for(int i=0;i<2048;i++)assert(f.record(point,true));
 assert(f.ground==12002);
 trial.restore(world.flights,world.fired,1,world.lattice);
 assert(f.ground==-1&&f.first==1&&f.count==12002);
 for(int i=12002;i<100000;i++){
  point.time=9.74+(i-12002)*1.e-7;point.p.x=i*.01f;point.depth=i*.001f;
  assert(f.record(point));
 }
 while(world.busy)assert(world.step());
 assert(!world.partial&&world.cache.frames==601&&world.recordedTime()==10);
 assert(f.count==100000&&f.sample(10,world.opt).v.x>0&&!f.keys[99999].resting);
 for(int i:{99999,12002,1023,1024,12001,0}){
  assert(f.indexAt(f.keys[i].time)==i);
  assert(world.local.distance(0,f,f.keys[i].time)==f.keys[i].depth);
 }
 assert(world.cache.sample(10,o.rate,sample)&&world.cache.sample(0,o.rate,sample));
 for(int i=1;i<600;i++){
  world.cache.loaded[0]=world.cache.loaded[1]=-1;
  assert(world.cache.sample(i/60.,60,sample));
  assert(world.cache.loaded[i%2]==i&&world.cache.loaded[(i+1)%2]==-1);
 }
 f.trim(f.keys[12001].time);assert(f.count==12002&&f.first==1);
 world.stop();assert(!f.keys.data&&!f.keys.pages&&!f.count);
 // One provisional debris frame and a future launch must not leak into
 // a partial replay. Initialization and survey errors offer no replay.
 o.disk=false;o.detail.depth=2;o.detail.scan=0;
 assert(world.begin(bridge,o));
 for(int i=0;i<15;i++)assert(world.step());
 assert(world.lattice.debris.track.write(1));
 assert(f.record(launch(bridge.events[0])));
 assert(!world.fail("test")&&world.partial&&world.cache.frames==16);
 assert(world.lattice.debris.track.frames==16&&!f.count&&world.recordedTime()==.25);
 assert(world.cache.sample(.25,o.rate,sample)&&world.lattice.debris.sample(.25,o.rate));
 o.detail.scan=1;assert(world.begin(bridge,o)&&world.scanning);
 assert(!world.fail("test")&&!world.partial&&!world.cache.frames);
 world.stop();puts("Long replay: 100000 synthetic keys, adaptive rewind, disk seek and partial RAM replay PASS");
}
#include "mitre_fit.hpp"
#include "section_pressure.hpp"
static void islandTests(){
 Options o;o.defaults();o.duration=3;o.gravity=o.drag=0;
 bridge.make(3);bridge.add(0,2,0);bridge.add(1,2,0);bridge.add(12,2,0);
 assert(world.begin(bridge,o));
 world.body[2].vx=1;
 for(int k=0;k<o.hz*o.sub;k++)assert(world.step());
 assert(world.sleepingBodies()==2&&world.activeBodies()==1);
 assert(world.resting(0)&&world.resting(1)&&!world.resting(2));
 // Contact with one member must release the entire assembly.
 auto& b=world.body[2];b.x=world.body[1].x+.9f*blockSide;b.vx=-3;
 world.now[2].p=pos(b);world.wakeContacts();
 assert(!world.sleepingBodies());
 world.stop();
 ShardWorld::Fragment f={};f.mass=1;f.pose={{0,.104f,0},{0,0,0,1}};
 f.half={.1f,.1f,.1f};f.axes();f.radius=.174f;
 for(int k=0;k<40;k++)f.observeFloor(1.f/60,1);
 assert(f.asleep());f.kick({},{1,0,0});assert(!f.asleep()&&f.v.x==1);
 f.pose.p.y=2;f.v={};
 for(int k=0;k<40;k++)f.observeFloor(1.f/60,1);
 assert(!f.asleep());
 puts("Independent island, contact wake, shard floor and impulse PASS");
}
static void sleepTests(){
 Options o;o.defaults();o.duration=3;o.flex=1;
 auto& s=bridge;
 for(int shot=0;shot<2;shot++){
  s.make(3);s.dims.edge=blockSide;
  s.add(0,0,0,1500);s.form[0]=CUBOID;s.span[0]={.5f,1.8f,.5f};
  s.member[0].kind=COLUMN;s.member[0].align(2);
  if(shot)s.events[s.count++]={{-3,1,0},{1,0,0},0,0,1.5f,100,20,1,.2f};
  else s.events[s.count++]={{.1f,1.6f,0},{},30.f,1.f,1.5f,0,0,0};
  assert(world.begin(s,o));
  while(world.tick<90){
   assert(world.step());
   assert(world.activeBodies()+world.sleepingBodies()==world.n);
   if(world.tick<30)assert(!world.sleeping());
  }
  assert(world.n==3&&world.sleeping()&&!world.activeBodies());
  auto p=world.cache.readings(world.cache.at(90));
  assert(p[0].joules==0&&p[0].pascals>50000);
  assert(world.step());
  if(shot){
   assert(world.sleeping()&&world.flights[0].count);
   while(world.tick<115&&world.flights[0].first<0)assert(world.step());
   assert(world.flights[0].first>=0);
  }else assert(world.fired[0]);
  assert(!world.sleeping()&&world.activeBodies()==3);
  world.stop();
 }
 // An eccentric load takes more than a second to exhaust this face.
 // A velocity-only gate could freeze it before its damage reaches one.
 s.make(3);s.add(0,0,0);s.add(-1,1,0);s.add(0,1,0);s.add(1,1,0,3.25f*blockKg);
 s.surface[0].bond=.14f;o.defaults();o.duration=3;
 int first=0;
 for(int pass=0;pass<2;pass++){
  world.sleepDisabled=pass!=0;
  assert(world.begin(s,o));
  auto& face=world.structure.joints[world.structure.link[2][3]];
  while(world.busy&&!face.broken){
   assert(world.step()&&!world.sleeping());
   if(world.tick==60)assert(face.damage>0&&face.damage<1);
  }
  assert(face.broken&&world.tick>60);
  if(!pass)first=world.tick;else assert(world.tick==first);
  world.stop();
 }
 world.sleepDisabled=false;
 printf("Sleep: pressure, charge, CCD and delayed failure at tick %d PASS\n",first);
}
int main(){
 mitreFitTests();
 contacts();bearingContacts();tetherMasonry();
 world.detect();islandTests();sleepTests();longReplay();localImpact();atmosphere();Options opt;opt.defaults();opt.duration=4;
 bridge.make(2);run(opt);
 assert(world.moving==0);
 float initial=eastHeight(0);
 assert(eastHeight(3.82)==initial);
 charges();run(opt);
 float before=eastHeight(.2),during=eastHeight(1),after=eastHeight(3.82);
 printf("East deck mean Y (m) at 0.20 / 1.00 / 3.82 s: %.3f / %.3f / %.3f\n",before,during,after);
 fflush(stdout);
 assert(before==initial);
 assert(after<initial-4.f);
 assert(during<initial-.4f);
 for(int i=0;i<bridge.n;i++){
  V p=bridge.home[i];
  if(p.x<-13&&p.y<.4f)assert(len(p-sample[i].p)<.001f);
 }
 // Without gravity there is no bending load on the remaining cantilever.
 opt.gravity=0;opt.duration=1;charges();run(opt);
 assert(eastHeight(.32)>initial-.02f);
 // High side impact leaves the footprint intact. The roof must respond,
 // even if the damaged masonry remains inside its support polygon.
 opt.defaults();opt.duration=6;
 bridge.make(1);bridge.events[bridge.count++]={{1.8f,12.15f,2.7f},{},23.f,5.35f,.25f,0,0,0};
 run(opt);
 int roof=bridge.n-1;
 float peak=0;int frame=0;
 for(int i=0;i<=opt.duration*opt.rate;i++){
  V d=world.cache.at(i)[roof].p-bridge.home[roof];
  if(len(d)>peak){peak=len(d);frame=i;}
 }
 if(world.pieceCount){
  Piece& piece=world.pieces[1];
  printf("Flex release: centre (%.2f %.2f %.2f), pivot (%.2f %.2f %.2f), angle %.2f speed %.3f\n",
   piece.home.x,piece.home.y,piece.home.z,piece.pivot.x,piece.pivot.y,piece.pivot.z,piece.angle,piece.speed);
 }
 printf("Sway side impact: roof peak %.6f m at frame %d, moving %d, pieces %d\n",peak,frame,world.moving,world.pieceCount);
 fflush(stdout);
 int ruptures=world.linksLost;
 printf("Flex weakened tower: failed joints %d, final roof Y %.3f m\n",ruptures,world.cache.at(world.cache.frames-1)[roof].p.y);fflush(stdout);
 assert(peak>.005f&&peak<26.f&&ruptures>0&&world.cache.at(world.cache.frames-1)[roof].p.y<12.f);
 for(int i=0;i<6;i++){
  V p=world.cache.at(i*opt.rate)[roof].p-bridge.home[roof];
  auto m=world.cache.massAt(i,opt.rate);
  printf("Flex t=%d: roof dx/z %.4f / %.4f, angle %.4f deg, demand %.2f\n",i,p.x,p.z,m.angle*57.2958,m.demand);
 }
 float amplitude=freeResponse(1,1);
 assert(ab(freeResponse(4,1)-amplitude)<.06f*amplitude);
 freeResponse(1,-1);
 // The heavier load breaks the weak joint sooner. Sound controls hold both.
 overload(1,3.25f);overload(1,2.9f);
 int heavy=overload(.09f,3.25f),light=overload(.09f,2.9f);
 assert(heavy<light);
 traceSide(2.4f,11.1f,20,4.7f);
 traceSide(1.8f,11.1f,18,4.7f);
 continuity(true,1);continuity(false,1);continuity(true,4);
 bridge.make(4);opt.defaults();opt.duration=1;
 assert(bridge.n==5743);
 for(int i=0;i<bridge.n;i++)assert(ab(bridge.density(i)-bridge.referenceDensity(i))<.01f);
 run(opt);
 assert(!world.moving&&!world.structure.broken);
 bridge.demo();run(opt);
 printf("Panel house: at rest intact, demo lost %d / %d joints, %d moving\n",
        world.structure.broken,world.structure.count,world.moving);
 assert(world.structure.broken>0&&world.structure.broken<world.structure.count/2&&world.moving>0);
 world.stop();
 sectionPressureTests();
}
