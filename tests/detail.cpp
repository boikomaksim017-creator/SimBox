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
 assert(sim.begin(scene,opt));
 auto& b=sim.body[0];auto& d=sim.lattice.debris;
 b.vx=2;b.vy=-3;b.vz=4;b.omega={.8f,1.3f,-3.1f};b.hit=70;
 assert(sim.slabStep(.001f,1)&&d.used==0); // still attached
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
  if(kind==4)assert(f.half.z<maxv(f.half.x,f.half.y));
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
 f.pose.p={0,f.half.y,0};f.v={0,-1,0};f.spin={};d.ground(f);
 assert(f.v.y>=-.00001f);
 f.pose.p={50,5,50};f.v={};
 auto hit=sim.sweepBall({50,5,49},{0,0,2},.002f,.01f);
 assert(hit.fragment==0&&hit.id==0);
 // Reaching the limit cannot erase a second section.
 assert(!sim.shatter(2,4)&&!d.cells[2].retired&&sim.body[2].pinned==0);
 sim.stop();
}
int main(){
 sim.detect();mesh();repeat();
 for(int k=0;k<8;k++)material(k,8);
 puts("SBX24, section counts, mass, disk resume, causal debris, vacuum and seek PASS");
 puts("Slab replacement, 8 materials, momentum, energy, limit and attached section PASS");
}
