#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>
static Simulation sim;
static MapFile file;
static Scene scene;
static Options o;
static u32 snapshot(){
 u32 h=2166136261u;
 auto hash=[&](void* data,int n){for(int i=0;i<n;i++)h=(h^((byte*)data)[i])*16777619u;};
 assert(sim.cache.frames==o.frames());
 for(int i=0;i<sim.cache.frames;i++){
  auto p=sim.cache.at(i);assert(p);hash(p,sim.cache.stride);
  if(o.fine()){
   auto& track=sim.lattice.debris.track;assert(track.frames==o.frames());
   auto q=track.at(i);assert(q);hash(q,track.pages[i].count*sizeof(ShardSample));
  }
 }
 auto& t=sim.flights[0];
 for(int i=0;i<t.count;i++){auto pt=t.keys[i];hash(&pt.p,sizeof(V));hash(&pt.v,sizeof(V));hash(&pt.time,sizeof(double));hash(&pt.normalImpulse,sizeof(float));hash(&pt.target,sizeof(int));}
 return h;
}
// These cases run in separate processes so no solver buffers survive.
static void lateRestart(bool write){
 Recovery a={};a.inspect(true);
 if(write){
  a.discard();
  o.defaults();o.duration=10;o.rate=60;o.nodes=true;o.impact.enabled=1;
  o.disk=1;o.detail.depth=4;o.detail.limit=100000;o.spatialMM=40;
  scene.make(3);for(int i=-1;i<=1;i++)for(int j=0;j<4;j++)scene.add(float(i),float(j),0);
  scene.count=1;scene.events[0]={{.035f,1.42f,2},{0,0,-1},0,0,.65f,50,100,1,.3f};
  assert(sim.begin(scene,o));
  while(sim.scanning)assert(sim.step());
  while(sim.tick<584){assert(sim.step());if(sim.tick==13||sim.tick==584||sim.tick==27||sim.tick==223)assert(a.save(sim,file,scene,o));}
  printf("Checkpoint %d / %d, %d frames, %d fragments, %d active\n",sim.tick,sim.endTick,sim.cache.frames,sim.lattice.debris.used,sim.lattice.debris.live);
  // An incomplete next write must leave the previous pair usable.
  {
   Disk temp={},frames={};u32 incomplete=13;
   assert(temp.open(a.scratchPath(),true,true)&&temp.io.put(&incomplete,4));
   assert(frames.open(a.framesPath(),true)&&frames.seek(a.last.length)&&frames.io.put(&incomplete,4));
  }
 }else{
  assert(a.pending);
  assert(a.restore(sim,file,scene,o));assert(sim.tick==584);assert(!sim.scanning&&sim.cache.frames==585);
  int i=0;
  while(sim.busy){assert(sim.step());i++;}
  assert(i==16&&sim.cache.frames==601);
  for(int j=0;j<601;j++)assert(sim.cache.at(j)&&sim.lattice.debris.track.at(j));
  printf("Recovered %d / %d, %d frames, %d new steps\n",sim.tick,sim.endTick,sim.cache.frames,i);
  a.discard();
 }
 sim.stop();
}
int main(int argc,char** argv){
 sim.detect();
 if(argc==2){lateRestart(!strcmp(argv[1],"write"));return 0;}
 for(int model=0;model<4;model++){
  o.defaults();o.duration=1;o.rate=37;o.nodes=model>0;o.impact.enabled=model?model-1:0;
  o.disk=model%2;o.detail.depth=1;o.detail.limit=256;o.spatialMM=150;
  scene.make(3);for(int i=-1;i<=1;i++)for(int j=0;j<4;j++)scene.add(float(i),float(j),0);
  scene.count=1;scene.events[0]={{.035f,1.42f,2},{0,0,-1},0,0,.1f,50,100,1,.3f};
  if(!model){
   scene.add(-4,6,0);scene.form[scene.n-1]=CUBOID;scene.span[scene.n-1]={4.75f,.2f,.45f};
   scene.member[scene.n-1]={CHANNEL,3,2,.023f};
  }
  Recovery a={};a.inspect(true);a.discard();
  assert(sim.begin(scene,o));while(sim.busy)assert(sim.step());
  u32 ref=snapshot();sim.stop();
  assert(sim.begin(scene,o));
  for(int phase=0;phase<=int(o.survey());phase++){
   while(sim.tick<8)assert(sim.step());
   assert(a.save(sim,file,scene,o));
   while(sim.tick<27)assert(sim.step());
   assert(a.save(sim,file,scene,o));sim.stop();
   Recovery boot={};assert(boot.inspect(true));scene.make(0);o.defaults();
   assert(boot.restore(sim,file,scene,o));assert(sim.tick==27&&scene.n==(model?12:13)&&sim.busy);
   a=boot;
   if(sim.scanning){while(sim.scanning)assert(sim.step());}
  }
  while(sim.busy)assert(sim.step());
  assert(ref==snapshot());sim.stop();
  {Disk corrupt={};assert(corrupt.open(a.framesPath(),true,true));}
  assert(!a.restore(sim,file,scene,o)&&!sim.busy&&scene.n==(model?12:13));
  a.discard();assert(!a.inspect(true));
  printf("Checkpoint model %d, restored tick 27, identical playback and rejected truncated data PASS\n",model);
 }
}
