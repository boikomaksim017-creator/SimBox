#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>

static Scene source,loaded;
static Options options;
static Simulation sim;
static MapFile file;

static void cantilever(float kg){
 options.defaults();options.duration=1;options.rate=37;options.flex=1;
 source.make(3);source.add(0,0,0);source.add(1,0,0,kg);
 source.form[1]=CUBOID;source.span[1]={2.4f,.3f,.3f};
 source.member[1].kind=BEAM;source.member[1].align(1);
 source.shift[1]={-.004f,.146f,0};
 source.joints[source.jointCount++]={0,1,1.e6f};
}

static void maps(){
 cantilever(140);file.quick(94);
 assert(!file.exists());
 assert(file.encode(source,options)&&file.data.version==14);
 assert(file.write()&&file.read()&&!remove("SimBox-Map-94.sbx"));
 options.defaults();file.unpack(loaded,options);
 assert(options.flex==1&&loaded.n==2&&loaded.jointCount==1);
 assert(samePaint(source.paint(1),loaded.paint(1)));
 auto c=loaded.joints[0];assert(c.a==0&&c.b==1&&c.limit==source.joints[0].limit);
 u32 length=file.size();
 assert(!file.verify(length-1)&&!file.verify(length-sizeof(int)));
 file.data.version=13;assert(!file.verify(length));file.data.version=14;
 int bad=2;memcpy((byte*)&file.data+file.jointOffset(1),&bad,sizeof(bad));
 file.data.checksum=file.checksum();assert(!file.verify(length));
 options.flex=2;assert(!file.encode(source,options)&&!sim.begin(source,options));
 // Opening a rigid map over a flexible one must clear the opt-in.
 auto legacy=[](int version){
  options.flex=0;
  assert(file.encode(source,options)&&int(file.data.version)==version);
  options.flex=1;file.unpack(loaded,options);
  assert(!options.flex&&loaded.n==source.n&&loaded.jointCount==source.jointCount);
 };
 legacy(13);
 source.jointCount=0;source.shift[1]={};legacy(12);
 source.member[1]={};legacy(11);
 source.erase(1);source.part[0]=PANEL;legacy(10);
 source.part[0]=0;legacy(9);
 options.flex=1;
 assert(file.encode(source,options)&&file.data.version==14);
 file.data.nodes=1;file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
 options.nodes=true;assert(!file.encode(source,options)&&!sim.begin(source,options));
}

// Compare all expanded poses and probe readings, including frames from
// the saved prefix. Check fracture times and damage as well as counts.
static u32 snapshot(){
 u32 h=2166136261u;
 auto hash=[&](const void* data,u32 bytes){
  for(u32 j=0;j<bytes;j++)h=(h^((const byte*)data)[j])*16777619u;
 };
 auto& r=sim.connections;int count=sim.scene.jointCount;
 hash(r.brokenAt,count*sizeof(double));hash(r.peak,count*sizeof(float));
 hash(r.demand,count*sizeof(float));hash(r.damage,count*sizeof(float));
 assert(sim.cache.frames==options.frames());
 for(int i=0;i<sim.cache.frames;i++){
  auto p=sim.cache.at(i);assert(p);hash(p,sim.cache.stride);
  auto& m=sim.cache.massFrames[i];hash(&m.failed,sizeof(m.failed));
 }
 return h;
}

static void resume(bool overload){
 cantilever(overload?3000.f:140.f);options.disk=overload;
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(source,options));
 int bodies=sim.n,links=sim.scene.jointCount;
 assert(bodies>source.n&&links>source.jointCount);
 auto& r=sim.connections;
 while(sim.busy)assert(sim.step());
 u32 expected=snapshot();int finalBreaks=r.broken;
 assert(sim.begin(source,options));
 auto restart=[&](){
  int tick=sim.tick,breaks=r.broken;float damage=r.damage[1];
  assert(save.save(sim,file,source,options));
  // A stale editor copy cannot replace the last usable checkpoint.
  loaded=source;loaded.jointCount=0;
  assert(!save.save(sim,file,loaded,options));
  // Discard the live state so a missing field cannot survive by accident.
  sim.stop();source.make(0);options.defaults();memset(&r,0,sizeof(r));
  Recovery boot={};assert(boot.inspect(true));
  assert(boot.last.blocks==2&&boot.last.sections==bodies&&boot.last.joints==links);
  assert(boot.restore(sim,file,source,options));
  assert(options.flex&&source.n==2&&source.jointCount==1&&source.span[1].x==2.4f);
  assert(sim.tick==tick&&sim.n==bodies&&sim.scene.jointCount==links);
  assert(r.broken==breaks&&r.damage[1]==damage);
  save=boot;
 };
 if(overload){
  while(sim.tick<27&&r.damage[1]==0)assert(sim.step());
  assert(!r.broken&&r.damage[1]>0&&r.damage[1]<1);
  restart();
 }
 while(sim.tick<27)assert(sim.step());
 assert((r.broken>0)==overload&&r.brokenAt[0]<0);
 restart();
 while(sim.busy)assert(sim.step());
 assert(r.broken==finalBreaks&&snapshot()==expected);
 sim.stop();
 auto invalid=save.last;invalid.sections=invalid.blocks-1;
 {
  Disk out={};
  assert(out.open(save.statePath(),true)&&out.io.put(&invalid,sizeof(invalid)));
 }
 Recovery bad={};assert(!bad.inspect(true)&&bad.warning);
 save.discard();
}

static void sleepingCheckpoint(){
 options.defaults();options.flex=1;options.duration=4;options.rate=37;
 source.make(3);source.dims.edge=blockSide;
 source.add(0,0,0,1500);source.form[0]=CUBOID;source.span[0]={.5f,1.8f,.5f};
 source.member[0].kind=COLUMN;source.member[0].align(2);
 source.events[source.count++]={{.1f,1.6f,0},{},30.f,1.f,3.f,0,0,0};
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(source,options));
 while(sim.tick<60)assert(sim.step());
 assert(sim.sleeping()&&save.save(sim,file,source,options));
 while(sim.busy)assert(sim.step());
 u32 expected=snapshot();
 sim.stop();memset(&sim.quiet,0,sizeof(sim.quiet));memset(&sim.probe,0,sizeof(sim.probe));
 assert(save.restore(sim,file,source,options)&&sim.sleeping());
 while(sim.busy)assert(sim.step());
 assert(sim.fired[0]&&snapshot()==expected);
 save.discard();sim.stop();
}
int main(){
 sim.detect();maps();resume(false);resume(true);sleepingCheckpoint();
 puts("SBX14 opt-in, legacy maps and exact flex checkpoint replay PASS");
}
