#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static MapFile file;
static Options opt;
static Simulation sim;

static void reset(){
 s.make(3);opt.defaults();m.defaults();m.reset(s);
 opt.gravity=opt.drag=0;opt.duration=1;
}
static void bake(){
 while(sim.busy)assert(sim.step());
 assert(sim.cache.frames==opt.frames());
}
static int box(V center,V span,int material,float kg,ObjectName name){
 int id=s.n;
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span;p.kg=kg;
 Cell cell;assert(m.freePosition(s,center,p,cell)&&m.colliding(s,cell,p)<0);
 m.append(s,cell,p);s.name[id]=name;
 return id;
}
static int join(Connection c){
 JointSite site;assert(c.validFastener()&&jointSite(s,c,site));
 s.joints[s.jointCount]=c;
 return s.jointCount++;
}
static void roundTrip(){
 assert(file.encode(s,opt)&&file.data.version==20);
 auto bytes=file.size();
 assert(!file.verify(bytes-1)&&file.verify(bytes));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Tethers.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 auto last=s.joints[s.jointCount-1];
 int count=s.jointCount;
 s.make(3);opt.defaults();file.unpack(s,opt);
 assert(s.jointCount==count&&s.joints[count-1].kind==last.kind);
 auto c=s.joints[count-1];
 assert(c.a==last.a&&c.b==last.b&&c.axis==last.axis&&c.u==last.u&&c.v==last.v&&c.limit==last.limit);
 // Invalid face and slack bytes must also be rejected on disk, even
 // with a fresh checksum. Restore each field before the next check.
 byte* data=(byte*)&file.data+file.jointOffset(count-1);
 for(int i=0;i<3;i++){
  Connection bad=c;
  if(i==0)bad.axis=101;
  if(i==1)bad.u=7;
  if(i==2)bad.v=7;
  assert(!bad.validFastener());
  memcpy(data,&bad,16) /* SBX 20 prefix */;file.data.checksum=file.checksum();
  assert(!file.verify(bytes));
 }
 memcpy(data,&c,16);file.data.checksum=file.checksum();
 assert(file.verify(bytes));
}
static void gantry(){
 // Four independent demonstrations from left to right, with a clear
 // path for the pendulum to swing and the overloaded weight to fall.
 reset();opt.defaults();opt.duration=5;
 int beam=box({0,4.18f,0},{10.2f,.36f,.42f},3,2600,{"Перекладина"});
 for(int sign=-1;sign<=1;sign+=2){
  int foot=s.n;s.add(8*sign,0,0);s.fromDensity(foot);
  s.name[foot]={"Фундамент"};
  int post=box({4.8f*sign,2.298f,0},{.5f,3.404f,.5f},0,2042,{"Стойка"});
  join({foot,post,10000});join({post,beam,10000});
 }
 int load[4],link[4];
 auto hang=[&](int i,float dx,float y,int material,float kg,ObjectName name,byte kind,float limit,byte slack){
  float x=(i-1.5f)*2.4f;
  int pad=box({x,3.9f,0},{.46f,.2f,.44f},3,140,{"Подвес"});
  join({beam,pad,10000});
  load[i]=box({x+dx,y,0},{.6f,.6f,.6f},material,kg,name);
  link[i]=join({pad,load[i],limit,kind,slack,4,3});
 };
 hang(0,.70f,2.30f,2,120,{"Маятник 120 кг"},ROPE,40,0);
 hang(1,0,2.10f,3,120,{"Трос 120 кг"},STEEL_CABLE,250,20);
 hang(2,0,2.10f,5,220,{"Резинка 220 кг"},BUNGEE,40,0);
 hang(3,0,2.45f,1,360,{"Перегруз 360 кг"},ROPE,1,50);
 roundTrip();
 assert(sim.begin(s,opt));bake();
 float swing=0,fall[4]={};
 for(int f=0;f<sim.cache.frames;f++){
  auto p=sim.cache.at(f);assert(p);
  swing=maxv(swing,s.center(load[0]).x-p[load[0]].p.x);
  for(int i=0;i<4;i++)fall[i]=maxv(fall[i],s.center(load[i]).y-p[load[i]].p.y);
 }
 auto& c=sim.connections;
 double broken=c.brokenAt[link[3]];
 printf("Tethers: rope swing=%.4fm cable drop=%.4fm bungee drop=%.4fm overload drop=%.4fm break=%.5fs breaks=%d\n",
        swing,fall[1],fall[2],fall[3],broken,c.broken);
 fflush(stdout);
 assert(c.broken==1&&broken>.20&&broken<.6);
 assert(swing>.8f&&fall[1]>.25f&&fall[1]<.40f&&fall[2]>.45f&&fall[3]>2);
 auto& log=sim.lattice.debris.log;
 assert(log.count==1&&log.cues[0].type==FASTENER_BREAK&&log.cues[0].kind==ROPE&&log.cues[0].time==broken);
 sim.stop();
}
static void pair(byte kind,byte slack){
 reset();
 s.add(-2,4,0,100);s.add(2,4,0,100);
 Connection link={0,1,1000,kind,slack,0,0};
 V a,b;assert(tetherEnds(s,link,a,b));
 assert(len(a-s.center(0)-V{blockSide*.5f,0,0})<1.e-5f);
 assert(len(b-s.center(1)+V{blockSide*.5f,0,0})<1.e-5f);
 JointSite site;assert(jointSite(s,link,site)&&len(site.point-(a+b)*.5f)<1.e-5f);
 join(link);
}
static void freeMotion(byte kind,byte slack,float speed){
 // Endpoints approach one another or recede within the slack. In
 // both cases the masses must move as though the line were absent.
 pair(kind,slack);
 assert(sim.begin(s,opt));sim.body[1].vx=speed;bake();
 assert(!sim.connections.broken&&sim.connections.peak[0]==0);
 assert(len(sim.now[0].p-s.center(0))<1.e-4f);
 assert(len(sim.now[1].p-s.center(1)-V{speed,0,0})<1.e-4f);
 sim.stop();
}
static float extension(byte kind){
 pair(kind,0);
 // Capture the first few milliseconds of a stiff cable's recoil.
 opt.hz=opt.rate=240;
 assert(sim.begin(s,opt));
 sim.body[0].vx=-.5f;sim.body[1].vx=.5f;
 bake();
 float stretch=0;
 for(int f=0;f<sim.cache.frames;f++){
  auto p=sim.cache.at(f);assert(p);
  stretch=maxv(stretch,p[1].p.x-p[0].p.x-4*pitch);
  assert(ab(p[0].p.x+p[1].p.x)<.001f);
 }
 printf("tether=%d stretch=%.4fmm peak=%.4fkN\n",int(kind),stretch*1000,sim.connections.peak[0]);
 assert(!sim.connections.broken&&sim.connections.peak[0]>0&&stretch>0);
 sim.stop();return stretch;
}
static void beamEnds(){
 reset();opt.flex=1;
 for(int i=0;i<2;i++){
  int j=box({i?2.f:-2.f,2.8f,0},{2.4f,.25f,.25f},3,800,{"Балка"});
  s.member[j].kind=BEAM;s.member[j].align(1);
 }
 Connection link={0,1,100,ROPE,25,1,2};
 V a,b;assert(tetherEnds(s,link,a,b));
 assert(len(a-V{-.8f,2.8f,0})<1.e-5f&&len(b-V{.8f,2.8f,0})<1.e-5f);
 join(link);
 assert(file.encode(s,opt)&&file.data.version==20);file.unpack(s,opt);
 assert(sim.begin(s,opt)&&sim.n>s.n&&sim.connections.firstCut==1);
 auto c=sim.scene.joints[0];auto& anchor=sim.connections.seam[0];
 assert(sim.mesh.source[c.a]==0&&sim.mesh.source[c.b]==1);
 assert(len(sim.scene.center(c.a)+anchor.arm-a)<1.e-5f);
 assert(len(sim.scene.center(c.b)+anchor.other-b)<1.e-5f);
 assert(ab(anchor.length-2)<1.e-5f);
 // Close the 40 cm allowance at 0.8 m/s. Keep each subdivided
 // beam in translation until the line takes up the slack.
 for(int i=0;i<sim.n;i++)sim.body[i].vx=sim.mesh.source[i]?.4f:-.4f;
 for(int i=0;i<opt.hz/3;i++)assert(sim.step());
 assert(sim.connections.peak[0]==0);
 bake();
 printf("Tethered beams: sections=%d peak=%.4fkN\n",sim.n,sim.connections.peak[0]);
 assert(!sim.connections.broken&&sim.connections.peak[0]>0);
 sim.stop();
}
static void manualAnchors(){
 reset();opt.defaults();opt.duration=2;opt.wear=WearSettings::standard();
 int beam=box({0,4.18f,0},{6.6f,.36f,.42f},3,1800,{"Балка"});
 for(int sign=-1;sign<=1;sign+=2){
  int foot=s.n;s.add(5*sign,0,0);s.fromDensity(foot);
  int post=box({3.f*sign,2.298f,0},{.5f,3.404f,.5f},0,2042,{"Стойка"});
  join({foot,post,10000});join({post,beam,10000});
 }
 int slab=box({0,1.9f,.45f},{3.6f,.25f,.8f},2,180,{"Подвесная площадка"});
 for(int sign=-1;sign<=1;sign+=2){
  Connection link={beam,slab,100,STEEL_CABLE,0,4,3};
  link.pointA=TetherPoint::at(5000+sign*2000,5000);
  link.pointB=TetherPoint::at(5000+sign*4000,5000);
  join(link);
 }
 assert(file.encode(s,opt)&&file.data.version==22&&file.verify(file.size()));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Anchors.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 s.make(3);file.unpack(s,opt);
 V a,b;assert(s.jointCount==6&&tetherEnds(s,s.joints[4],a,b));
 assert(len(a-V{-1.32f,4,0})<1.e-5f&&len(b-V{-1.44f,2.025f,.45f})<1.e-5f);
 assert(sim.begin(s,opt));bake();assert(sim.connections.peak[4]>0&&!sim.connections.broken);
 sim.stop();
 // Verify the lever arms on the actual children selected during subdivision.
 s.member[beam].kind=BEAM;s.member[beam].align(1);
 s.member[slab].kind=SLAB;s.member[slab].align(2);
 opt.flex=1;
 assert(sim.begin(s,opt)&&sim.n>s.n);
 for(int k=4;k<=5;k++){
  assert(tetherEnds(s,s.joints[k],a,b));
  auto c=sim.scene.joints[k];auto& anchor=sim.connections.seam[k];
  assert(len(sim.scene.center(c.a)+anchor.arm-a)<1.e-5f&&len(sim.scene.center(c.b)+anchor.other-b)<1.e-5f);
  assert(ab(anchor.length-len(b-a))<1.e-5f);
  assert(ab(anchor.arm.x)<=sim.scene.span[c.a].x*.5f+.0001f);
  assert(ab(anchor.other.x)<=sim.scene.span[c.b].x*.5f+.0001f);
 }
 sim.stop();
 auto bad=s.joints[4];byte* dest=(byte*)&file.data+file.jointOffset(5);
 auto reject=[&](){memcpy(dest,&bad,sizeof(bad));file.data.checksum=file.checksum();assert(!file.verify(file.size()));};
 reject(); // duplicate
 bad.pointB.second=10001;reject();
 bad.pointB=TetherPoint::at(9000,2000,3);reject(); // nonexistent flange
 puts("Manual anchors: parallel cables, SBX 22, load and flex arms PASS");
}
int main(){
 sim.detect();
 gantry();
 for(byte k=ROPE;k<=BUNGEE;k++){
  freeMotion(k,0,-.5f);freeMotion(k,50,.5f);
 }
 float rope=extension(ROPE),steel=extension(STEEL_CABLE),elastic=extension(BUNGEE);
 assert(steel<rope&&rope<elastic);
 beamEnds();manualAnchors();
 puts("Tethers: slack, compression, elasticity, rupture, audio, SBX 20 and flex PASS");
}
