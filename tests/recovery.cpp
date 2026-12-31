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
 for(int i=0;i<t.count;i++){auto pt=t.keys[i];hash(&pt.p,sizeof(V));hash(&pt.v,sizeof(V));hash(&pt.time,sizeof(double));}
 return h;
}
int main(){
 sim.detect();
 for(int model=0;model<4;model++){
  o.defaults();o.duration=1;o.rate=37;o.nodes=model>0;o.impact.enabled=model?model-1:0;
  o.disk=model%2;o.detail.depth=1;o.detail.limit=256;o.spatialMM=150;
  scene.make(3);for(int i=-1;i<=1;i++)for(int j=0;j<4;j++)scene.add(float(i),float(j),0);
  scene.count=1;scene.events[0]={{.035f,1.42f,2},{0,0,-1},0,0,.1f,50,100,1,.3f};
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
   assert(boot.restore(sim,file,scene,o));assert(sim.tick==27&&scene.n==12&&sim.busy);
   a=boot;
   if(sim.scanning){while(sim.scanning)assert(sim.step());}
  }
  while(sim.busy)assert(sim.step());
  assert(ref==snapshot());sim.stop();
  {Disk corrupt={};assert(corrupt.open(a.framesPath(),true,true));}
  assert(!a.restore(sim,file,scene,o)&&!sim.busy&&scene.n==12);
  a.discard();assert(!a.inspect(true));
  printf("Checkpoint model %d, restored tick 27, identical playback and rejected truncated data PASS\n",model);
 }
}
