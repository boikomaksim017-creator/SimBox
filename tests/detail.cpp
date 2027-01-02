#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include "../src/fixtures.hpp"
#include "../src/debris_fx.hpp"
#include <cassert>
static Simulation sim;
static DebrisFx fx;
static Instance mist[1200];
static Scene scene,copy;
static MapFile file;
static Options opt;
static Pose sample[MAX_N];
static void wall(int x,V center){
 int i=scene.n;scene.add(x,1,0);
 Paint p=palette[0].paint;p.form=CUBOID;p.span={3,3,.2f};
 p.member.kind=SLAB;p.member.align(3);
 p.shift=center-solidCenter(scene.home[i],p);scene.set(i,p);scene.fromDensity(i);
}
static void setup(){
 scene.make(3);opt.defaults();opt.flex=Options::waveModel;opt.gravity=opt.drag=0;opt.duration=1;
 wall(0,{0,2,0});wall(10,{7,2,0});
 scene.events[0]={{.15f,2.1f,-2},{0,0,1},0,0,.2f,90,90,1,.38f};scene.count=1;
}
static void mesh(){
 setup();
 const int counts[]={80,160,272,128,288};
 for(int mode=0;mode<5;mode++){
  opt.subdivide(mode);assert(opt.waves()&&opt.validFlex());
  assert(file.encode(scene,opt)&&file.verify(file.size()));
  assert(file.data.version==(mode?24:23));
  Options other={};other.defaults();file.unpack(copy,other);assert(other.flex==opt.flex);
  assert(MemberMesh::estimate(copy,&other)==counts[mode]);
  assert(sim.begin(copy,other)&&sim.n==counts[mode]);
  double mass[2]={};
  for(int i=0;i<sim.n;i++)mass[sim.mesh.source[i]]+=sim.scene.kg[i];
  for(int j=0;j<2;j++)assert(ab(float(mass[j])-scene.kg[j])<scene.kg[j]*.00001f);
  sim.stop();
 }
 opt.flex=1;opt.subdivide(2);assert(!opt.waves()&&MemberMesh::estimate(scene,&opt)==272);
 opt.flex=21;assert(!opt.validFlex()&&!file.encode(scene,opt));
 file.data.version=23;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
}
static V render(double t){
 V sum={};int n=0;
 fx.render(sim.scene,opt,t,[&](int owner,Pose p,V half,u32,int){
  assert(owner>=0&&owner<sim.n&&p.p.y>=0&&half.x>0);
  sum+=p.p*float(++n);
 },mist);
 assert(n==fx.visible&&n<=2800&&fx.clouds<=1200);
 return sum;
}
static void repeat(){
 setup();opt.subdivide(1);opt.disk=true;opt.hz=240;
 assert(sim.begin(scene,opt));auto& ball=sim.flights[0];
 while(sim.busy&&ball.first<0)assert(sim.step());
 assert(ball.first>=0&&sim.cache.impactCount==1&&sim.connections.broken);
 double hit=ball.keys[ball.first].time;
 Recovery save={};save.inspect(true);save.discard();
 assert(save.save(sim,file,scene,opt));sim.stop();
 assert(save.restore(sim,file,scene,opt)&&opt.subdivision()==1);save.discard();
 while(sim.tick<80)assert(sim.step());
 assert(sim.cache.sample(hit-.001,opt.rate,sample));
 for(int i=0;i<sim.n;i++)assert(len(sample[i].p-sim.scene.center(i))<.0001f);
 auto& d=sim.lattice.debris;
 assert(d.live>0&&d.live<=opt.detail.limit&&d.track.frames==sim.cache.frames);
 assert(d.sample(hit-.001,opt.rate)&&!d.track.visible);
 double birth=d.parts[0].born/double(sim.opt.clockHz());
 assert(birth>=hit&&d.sample(birth,opt.rate)&&d.track.visible);
 int first=d.parts[0].owner;
 assert(d.replaced(first,birth)&&!d.replaced(first,birth-.000001));
 assert(d.sample(hit+.04,opt.rate)&&d.track.visible);
 V at=d.track.view[0].pose.p;
 assert(d.sample(hit+.09,opt.rate)&&d.sample(hit+.04,opt.rate));
 assert(len(d.track.view[0].pose.p-at)==0);
 for(int i=0;i<sim.n;i++)if(d.cells[i].retired){
  assert(sim.mesh.source[i]==0&&sim.body[i].pinned==2);
  double m=0;
  for(int j=0;j<d.used;j++)if(d.parts[j].owner==i&&!d.parts[j].dead)m+=d.parts[j].mass;
  assert(ab(float(m)-sim.scene.kg[i])<sim.scene.kg[i]*.00001f);
 }
 int live=d.live;
 assert(save.save(sim,file,scene,opt));sim.stop();
 assert(save.restore(sim,file,scene,opt));save.discard();
 assert(d.live==live&&d.sample(hit+.04,opt.rate)&&len(d.track.view[0].pose.p-at)==0);
 assert(sim.step());
 fx.prepare(sim);fx.style=DebrisFx::Style::normal();
 render(hit-.001);assert(!fx.visible&&!fx.clouds);
 render(hit+.04);assert(!fx.visible&&fx.clouds);
 fx.style={0,100,100,0,3,false};
 render(hit+.04);assert(!fx.visible&&!fx.clouds&&d.track.visible>0);
 opt.detail.depth=0;fx.style=DebrisFx::Style::normal();
 auto a=render(hit+.04);assert(fx.visible>0&&fx.clouds>0);
 int n=fx.visible;render(hit+.09);
 assert(len(render(hit+.04)-a)==0);
 fx.style.chips=0;render(hit+.04);assert(!fx.visible&&fx.clouds);
 fx.style.chips=200;opt.air.vacuum=1;render(hit+.04);assert(fx.visible>n&&!fx.clouds);
 fx.style={0,100,100,0,3,false};render(hit+.04);assert(!fx.visible&&!fx.clouds);
 sim.stop();
}
// A detached section with a known spin and no stored impact work.
// Splitting must preserve total linear/angular momentum and kinetic energy.
static void material(int kind,int limit){
 setup();opt.subdivide(1);opt.detail.limit=limit;opt.detail.depth=1;
 scene.surface[0]=palette[kind].paint.surface;
 if(glazing(kind)){scene.span[0]={.5f,.5f,.2f};scene.fromDensity(0);}
 assert(sim.begin(scene,opt));
 auto& b=sim.body[0];auto& d=sim.lattice.debris;
 b.vx=2;b.vy=-3;b.vz=4;b.omega={.8f,1.3f,-3.1f};b.hit=70;
 if(glazing(kind))b.hit=0;
 assert(sim.slabStep(.001f,1)&&d.used==0);
 b.hit=70;
 for(int k=sim.mesh.firstJoint;k<sim.scene.jointCount;k++){
  auto& link=sim.scene.joints[k];
  if(!link.a||!link.b)sim.connections.brokenAt[k]=.001;
 }
 sim.refreshSeams();
 auto old=b;auto energy=ProbeTrack::rigidEnergy(b);
 V angular=Connections::Tensor::of(b).apply(vector3(b.omega));
 assert(sim.slabStep(.001f,2));
 if(kind==3||kind==5){assert(!d.used&&!d.cells[0].retired);sim.stop();return;}
 assert(d.live==8&&d.used==8&&d.cells[0].retired);
 V center={},linear={},spin={};double kg=0,total=0;
 for(int k=0;k<8;k++){
  auto& f=d.parts[k];V r=f.pose.p-pos(old);center+=r*f.mass;
  linear+=f.v*f.mass;kg+=f.mass;total+=f.kinetic();
  Particle p=old;p.radii=axis3(f.half);p.kg=f.mass;orient(p,f.pose.q);
  spin+=Connections::Tensor::of(p).apply(f.spin)+cross(r,f.v*f.mass);
  if(kind==2)assert(f.half.x>f.half.y&&f.half.x>f.half.z);
  if(glazing(kind))assert(f.sides>=3&&f.sides<=12&&ab(f.half.z-.1f)<.00001f);
 }
 assert(ab(float(kg)-old.kg)<.0001f&&len(center)<.0001f);
 assert(len(linear-vel(old)*old.kg)<.0005f&&len(spin-angular)<.0005f);
 assert(ab(float(total-energy))<energy*.00001);
 // A shard approaching a free target must transfer momentum to it.
 auto& f=d.parts[0];
 int target=1;auto& plate=sim.body[target];
 plate.pinned=0;plate.vx=plate.vy=plate.vz=0;plate.omega={};
 f.pose.q={0,0,0,1};f.axes();f.v={0,0,-1};f.spin={};
 f.pose.p=pos(plate)+V{0,0,plate.radii.z+f.half.z-.002f};
 sim.hash(sim.body);float vz=f.v.z;
 sim.shardContact(d,f);
 assert(f.v.z>vz&&plate.vz<0&&ab((f.v.z-vz)*f.mass+plate.vz*plate.kg)<.0001f);
 f.pose.p={0,f.support({0,-1,0}),0};f.v={0,-1,0};f.spin={};d.ground(f);
 assert(f.v.y>=-.00001f);
 f.pose.p={50,5,50};f.v={};
 auto hit=sim.sweepBall({50,5,49},{0,0,2},.002f,.01f);
 assert(hit.fragment==0&&hit.id==0);
 // Reaching the limit cannot erase a second section.
 assert(!sim.shatter(2,4)&&!d.cells[2].retired&&sim.body[2].pinned==0);
 sim.stop();
}
static void glazingTest(){
 auto& s=scene;auto& o=opt;
 o.defaults();s.make(3);
 o.duration=1;o.rate=240;o.hz=480;o.quality=1;o.flex=Options::waveModel;o.subdivide(1);
 s.count=2;
 auto add=[&](int mat,V center,V size,bool pane=false){
  int i=s.n;s.add(i*2-10,1,1);
  Paint p=palette[mat].paint;p.form=CUBOID;p.span=size;
  if(pane){p.member.kind=SLAB;p.member.align(3);}
  p.shift=center-solidCenter(s.home[i],p);s.set(i,p);s.fromDensity(i);
 };
 for(int k=0;k<2;k++){
  float x=k? .875f:-.875f;
  add(k?8:4,{x,.754f,0},{1.5f,1.5f,.01f},true);
  s.events[k]={{x+.046f,.80f,2.1f},{0,0,-1},0,0,.18f,.5f,28,1,.10f};
 }
 for(int k=0;k<2;k++){
  float x=k? .875f:-.875f;
  add(2,{x-.48f,.33f,-.89f},{.28f,.65f,.29f});
  add(1,{x-.48f,.834f,-.89f},{.275f,.34f,.275f});
  add(3,{x+.43f,.253f,-.9f},{.39f,.50f,.32f});
 }
 assert(file.encode(s,o)&&file.verify(file.size()));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="SimBox-Glass.sbx";
  int i=0;do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 Options settings={};settings.defaults();file.unpack(copy,settings);
 assert(copy.surface[0].kind==annealed&&copy.surface[1].kind==tempered);
 assert(settings.slabChips()&&copy.kg[0]==copy.kg[1]);
 assert(materialLaw(copy.surface[0]).E==materialLaw(copy.surface[1]).E);
 assert(materialLaw(copy.surface[0]).tension<materialLaw(copy.surface[1]).tension);
 for(int mode=0;mode<4;mode++){
  file.unpack(copy,settings);
  for(int k=0;k<2;k++){
   auto& e=copy.events[k];e.delay=0;e.p.z=.5f;
   if(mode==0)e.speed=10;
   if(mode==2)e.p.x+=.66f;
   if(mode==3){e.speed=115;e.mass=95;e.diameter=.337f;copy.span[k].z=.14f;copy.fromDensity(k);}
  }
  settings.disk=mode==1;
  if(!sim.begin(copy,settings)){fprintf(stderr,"%s mode=%d\n",sim.error,mode);assert(false);}
  assert(sim.n==copy.n);
  auto& d=sim.lattice.debris;
  while(sim.tick<(mode==0?30:mode==3?6:15))assert(sim.step());
  assert(!d.blocked&&d.cells[0].retired&&d.cells[1].retired==(mode!=0));
  assert(d.cells[0].leaves>8&&(mode==0||d.cells[1].leaves>3*d.cells[0].leaves));
  double area[2]={},kg[2]={};int longShards[2]={};
  for(int j=0;j<d.used;j++){
   auto& f=d.parts[j];int id=f.owner;
   assert(id>=0&&id<2&&f.sides>=3&&f.sides<=12&&!f.dead&&f.mass>0);
   assert(ab(2*f.half.z-copy.span[id].z)<.00001f);
   if(f.half.x>3*f.half.y)longShards[id]++;
   for(int a=0;a<f.sides;a++){
    auto p=f.edge[a],q=f.edge[(a+1)%f.sides];
    area[id]+=.5*(p.x*q.y-q.x*p.y);
   }
   kg[id]+=f.mass;
  }
  assert(longShards[0]>0);
  for(int i=0;i<2;i++)if(d.cells[i].retired){
   assert(ab(float(area[i])-2.25f)<.0001f&&ab(float(kg[i])-copy.kg[i])<.001f);
   double t=double(d.cells[i].born)/sim.opt.clockHz();
   assert(d.sample(t,settings.rate)&&d.track.visible>0);
   assert(!d.replaced(i,t-.00001)&&d.replaced(i,t));
  }
  if(settings.disk){
   // Seek backwards during an unfinished bake and then append to both
   // streams. Read every frame back so a stale write offset cannot hide.
   int frame=sim.cache.frames-2;double t=double(frame)/settings.rate;
   assert(sim.cache.sample(t,settings.rate,sample)&&d.sample(t,settings.rate)&&d.track.visible);
   V before=d.track.view[0].pose.p;
   for(int k=0;k<8;k++)assert(sim.step());
   for(int k=0;k<sim.cache.frames;k++){
    double at=double(k)/settings.rate;
    assert(sim.cache.sample(at,settings.rate,sample)&&d.sample(at,settings.rate));
    if(k==frame)assert(d.track.visible&&len(d.track.view[0].pose.p-before)==0);
   }
  }
  sim.stop();
 }
 puts("Glass: weak, strong, near edge, thick pane, area and mass PASS");
}
static void shardRest(){
 scene.make(3);opt.defaults();opt.subdivide(1);opt.duration=3;opt.disk=true;
 scene.add(0,0,0);scene.add(12,2,0);scene.add(24,60,0);
 assert(sim.begin(scene,opt)&&sim.opt.slabChips());
 auto& d=sim.lattice.debris;
 // Seed a settled child far from an intact support and a falling body.
 auto& f=d.parts[0];f={};f.owner=1;f.mass=sim.body[1].kg;
 f.half={.1f,.1f,.1f};f.radius=.174f;f.pose={{7,.104f,0},{0,0,0,1}};
 f.axes();f.beginLife(0);d.used=d.live=1;d.cells[1].retired=true;
 sim.body[1].pinned=2;
 for(int k=0;k<opt.hz*opt.sub;k++)assert(sim.step());
 assert(sim.resting(0)&&!sim.resting(2)&&f.asleep());
 Recovery save={};save.inspect(true);save.discard();
 assert(save.save(sim,file,scene,opt));sim.stop();
 assert(save.restore(sim,file,scene,opt));save.discard();
 assert(sim.resting(0)&&f.asleep()&&sim.step());
 assert(f.asleep()&&sim.resting(0));
 sim.sleepDisabled=true;assert(sim.step());
 assert(!sim.resting(0)&&!f.asleep());
 sim.stop();sim.sleepDisabled=false;
 puts("Partial rest with live debris, checkpoint, resume and disable PASS");
}
static void combinations(){
 for(int shape=PLAIN;shape<=TUBE;shape++)for(int k=0;k<materialCount;k++){
  scene.make(3);opt.defaults();opt.subdivide(1);opt.duration=1;opt.gravity=opt.drag=0;
  opt.detail.depth=1;opt.detail.limit=4096;
  Paint p=palette[k].paint;p.form=CUBOID;p.span={1.8f,.42f,.34f};
  if(shape==COLUMN)p.span={.42f,1.8f,.34f};
  if(shape==SLAB)p.span={1.1f,1.f,.04f};
  p.member={shape};
  if(shape)p.member.align(shape==COLUMN?2:shape==SLAB?3:1);
  if(p.member.profile())p.member.wall=.04f;
  scene.add(0,5,0);scene.set(0,p);scene.fromDensity(0);
  assert(sim.begin(scene,opt)&&sim.opt.slabChips());
  assert(sim.scene.member[0].kind==shape&&sim.scene.surface[0].kind==k);
  for(int j=sim.connections.firstCut;j<sim.scene.jointCount;j++)sim.connections.brokenAt[j]=0;
  sim.refreshSeams();
  auto& b=sim.body[0];auto& d=sim.lattice.debris;
  float mass=b.kg,work=mass*20000;
  d.cells[0].normal={0,0,-1};d.cells[0].compaction=work;b.hit=200;
  assert(sim.slabStep(.001f,1));
  if(!d.cells[0].retired)fprintf(stderr,"Intact shape %d material %d, threshold %f\n",shape,k,d.threshold(0));
  assert(d.cells[0].retired&&d.live>1);
  double kg=0,total=0;V moment={},linear={},spin={};
  for(int j=0;j<d.used;j++){
   auto& f=d.parts[j];if(f.dead)continue;
   V r=f.pose.p-sim.now[0].p;
   assert(f.mass>0&&f.owner==0);
   kg+=f.mass;moment+=r*f.mass;linear+=f.v*f.mass;
   spin+=f.angularMomentum()+cross(r,f.v*f.mass);total+=f.kinetic();
   if(shape==TUBE)assert(ab(r.y)>=.1699f||ab(r.z)>=.1299f);
   if(k==2&&shape!=SLAB)assert(ab(dot(f.axis[0],directionOf(shape==COLUMN?2:1)))>.999f);
   if(glazing(k))assert(f.sides>=3);
  }
  assert(ab(float(kg)-mass)<.0001f*mass&&len(moment)<.0001f*mass);
  assert(len(linear)<.003f*mass&&len(spin)<.003f*mass);
  assert(total>0&&total<.63*work);
  sim.stop();
 }
 puts("9 sections x 9 materials: volume, hollow core, grain, momentum and work PASS");
}
static bool fromDebris(int k,float speed,float thickness,bool polygon){
 scene.make(3);opt.defaults();opt.subdivide(1);opt.duration=1;opt.gravity=opt.drag=0;
 opt.detail.depth=1;opt.detail.limit=4096;
 Paint p=palette[k].paint;p.form=CUBOID;p.span={1.5f,1.5f,thickness};
 p.member.kind=SLAB;p.member.align(3);
 scene.add(0,5,0);scene.set(0,p);scene.fromDensity(0);
 scene.add(10,5,0);scene.set(1,palette[polygon?4:0].paint);
 assert(sim.begin(scene,opt)&&sim.n==2);
 auto& d=sim.lattice.debris;
 auto& f=d.parts[0];f={};f.owner=1;f.level=1;f.half={.04f,.04f,.04f};
 f.radius=len(f.half);f.mass=.2f;
 if(polygon){
  f.sides=4;
  for(int j=0;j<4;j++){f.edge[j].x=j==0||j==3?-.04f:.04f;f.edge[j].y=j<2?-.04f:.04f;}
 }
 f.pose={sim.now[0].p+V{.15f,0,.041f+.5f*thickness},{0,0,0,1}};
 f.v={0,0,-speed};f.axes();f.beginLife(0);d.used=d.live=1;d.cells[1].retired=true;
 sim.body[1].pinned=2;
 for(int j=1;j<=10&&!d.cells[0].retired;j++)assert(sim.slabStep(.0005f,j));
 bool broken=d.cells[0].retired;
 assert(broken?d.live>1:f.v.z>-speed);
 sim.stop();return broken;
}
static void secondaryGlass(){
 for(int polygon=0;polygon<=1;polygon++){
  assert(!fromDebris(4,1,.01f,polygon));
  assert(fromDebris(4,15,.01f,polygon));
  assert(!fromDebris(4,15,.04f,polygon));
  assert(!fromDebris(8,15,.01f,polygon));
  assert(fromDebris(8,50,.01f,polygon));
 }
 puts("Secondary strikes by concrete and polygon glass, speed, thickness and temper PASS");
}
static void loadPaths(){
 Paint p=palette[0].paint;p.form=CUBOID;p.span={2,.24f,.2f};p.member.align(1);
 auto rule=[&](int shape){p.member.kind=shape;return FractureRule::of(p);};
 auto beam=rule(BEAM),post=rule(COLUMN);auto m=materialLaw(p.surface);
 assert(beam.stress(0,0,m.shear,0,m)>post.stress(0,0,m.shear,0,m));
 assert(post.stress(-m.compression,0,0,0,m)>beam.stress(-m.compression,0,0,0,m));
 p.member.wall=.01f;
 auto channel=rule(CHANNEL);
 float lip=channel.exposure(p,{0,.12f,.1f},{0,1,0});
 assert(lip>channel.exposure(p,{0,.12f,-.1f},{0,1,0}));
 p.member.u=-p.member.u;
 assert(ab(lip-channel.exposure(p,{0,.12f,-.1f},{0,1,0}))<.00001f);
 // A long thin chunk of concrete must not turn into parallel strips.
 scene.make(3);opt.defaults();opt.subdivide(1);opt.duration=1;opt.detail.depth=1;
 p.member={};p.span={.2f,.2f,2.f};
 scene.add(0,5,0);scene.set(0,p);scene.fromDensity(0);
 assert(sim.begin(scene,opt));auto& d=sim.lattice.debris;
 sim.memberStrike(0,{},{0,0,1},sim.body[0].kg*200);
 assert(sim.slabStep(.001f,1)&&d.live==8);
 for(int j=0;j<d.used;j++)assert(d.parts[j].half.z<.36f);
 sim.stop();
 puts("Beam shear, column compression, mirrored flange impact and concrete aspect PASS");
}
int main(){
 sim.detect();loadPaths();combinations();secondaryGlass();shardRest();mesh();repeat();glazingTest();
 for(int k=0;k<materialCount;k++)material(k,8);
 puts("SBX24, section counts, mass, disk resume, causal debris, vacuum and seek PASS");
 puts("Slab replacement, 9 materials, momentum, energy, limit and attached section PASS");
}
