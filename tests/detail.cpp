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
 fx.prepare(sim);fx.style=DebrisFx::Style::normal();
 render(hit-.001);assert(!fx.visible&&!fx.clouds);
 auto a=render(hit+.04);assert(fx.visible>0&&fx.clouds>0);
 int n=fx.visible;render(hit+.09);
 assert(len(render(hit+.04)-a)==0);
 fx.style.chips=0;render(hit+.04);assert(!fx.visible&&fx.clouds);
 fx.style.chips=200;opt.air.vacuum=1;render(hit+.04);assert(fx.visible>n&&!fx.clouds);
 fx.style={0,100,100,0,3,false};render(hit+.04);assert(!fx.visible&&!fx.clouds);
 sim.stop();
}
int main(){sim.detect();mesh();repeat();puts("SBX24, section counts, mass, disk resume, causal debris, vacuum and seek PASS");}
