#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>

static Simulation sim;
static Scene s,loaded;
static MapFile file;
static Options o;
static void wall(int x,V center){
 int i=s.n;s.add(x,1,0);
 Paint p=palette[0].paint;p.form=CUBOID;p.span={3,3,.2f};
 p.member.kind=SLAB;p.member.align(3);
 p.shift=center-solidCenter(s.home[i],p);s.set(i,p);s.fromDensity(i);
}
static void setup(){
 s.make(3);o.defaults();o.flex=Options::waveModel;o.gravity=o.drag=0;o.duration=1;
 wall(0,{0,2,0});wall(10,{7,2,0});
 s.events[0]={{1.05f,2.8f,-2},{0,0,1},0,0,.2f,90,90,1,.38f};s.count=1;
}
static void maps(){
 setup();assert(o.validFlex());
 assert(file.encode(s,o)&&file.data.version==23&&file.verify(file.size()));
 Options copy={};file.unpack(loaded,copy);assert(copy.waves()&&loaded.n==2);
 file.data.version=22;file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
 o.nodes=true;assert(!o.validFlex());o.nodes=false;
 o.flex=1;assert(file.encode(s,o)&&file.data.version<23);
 file.unpack(loaded,copy);assert(!copy.waves()&&copy.flex==1);
}
static void strike(){
 setup();
 int old=MemberMesh::estimate(s),expected=MemberMesh::estimate(s,&o);
 assert(expected>old&&sim.begin(s,o)&&sim.n==expected);
 assert(sim.mesh.refined[0]&&!sim.mesh.refined[1]);
 float mass=0;
 for(int i=0;i<sim.n;i++)if(sim.mesh.source[i]==0)mass+=sim.scene.kg[i];
 assert(ab(mass-s.kg[0])<s.kg[0]*.00001f);
 auto& c=sim.connections;
 auto& flight=sim.flights[0];
 while(sim.busy&&flight.first<0)assert(sim.step());
 assert(flight.first>=0&&sim.crushWork>0);
 assert(c.fractureWork>0&&c.broken>0);
 double hit=flight.keys[flight.first].time;
 for(int k=0;k<sim.scene.jointCount;k++)if(c.brokenAt[k]>=0){
  assert(c.brokenAt[k]>=hit);
  assert(sim.mesh.source[sim.scene.joints[k].a]==0);
 }
 for(int i=0;i<sim.n;i++)if(sim.mesh.source[i]==1)
  assert(len(vel(sim.body[i]))<.0001f);
 printf("Corner hit %.6f s, %d local cuts, %.2f J crush, %.2f J fracture\n",
        hit,c.broken,sim.crushWork,c.fractureWork);
 Recovery save={};save.inspect(true);save.discard();
 assert(save.save(sim,file,s,o));int at=sim.tick;
 for(int i=0;i<4;i++)assert(sim.step());
 int broken=c.broken;double work=c.fractureWork;
 sim.stop();o.defaults();s.make(3);
 assert(save.restore(sim,file,s,o)&&o.waves()&&sim.tick==at&&sim.mesh.refined[0]);
 for(int i=0;i<4;i++)assert(sim.step());
 assert(c.broken==broken&&c.fractureWork==work);
 save.discard();sim.stop();
}
static void causality(){
 setup();s.count=0;assert(sim.begin(s,o));
 auto& c=sim.connections;auto link=sim.scene.joints[0];
 for(int i=0;i<sim.n;i++)c.arrival[i]=1.e30f;
 c.arrival[link.a]=0;c.transient=true;
 assert(c.travel[0]>0);c.elapsed=.9f*c.travel[0];
 assert(c.delayed(0,link));c.elapsed=c.travel[0];assert(!c.delayed(0,link));
 memset(c.impulse,0,sim.scene.jointCount*sizeof(Degrees));
 c.impulse[0]={{1,0,0},{}};
 c.brokenAt[0]=0;c.advanceWave(sim.scene);assert(c.arrival[link.b]>1.e20f);
 c.brokenAt[0]=-1;c.advanceWave(sim.scene);assert(c.arrival[link.b]==c.travel[0]);
 c.transient=false;
 // A numerical kick from rest must have zero kinetic work.
 memcpy(sim.tmp,sim.body,sim.n*sizeof(Particle));sim.tmp[0].vx=4;
 sim.guardContacts(sim.body,sim.tmp);assert(sim.tmp[0].vx==0);
 while(sim.busy)assert(sim.step());
 assert(!c.broken&&c.fractureWork==0);
 sim.stop();
}
int main(){
 sim.detect();maps();strike();causality();
 puts("Wave transport, impact work, isolation, rest and model persistence PASS");
}
