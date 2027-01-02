#pragma once
#include "recovery.hpp"

// Fixed-size mailbox controls. The desktop cross-build has no C++ runtime.
#ifdef _MSC_VER
#include <intrin.h>
#endif
struct BakeFlag {
 long value;
 long get(){
#ifdef _MSC_VER
  return _InterlockedCompareExchange(&value,0,0);
#else
  return __atomic_load_n(&value,__ATOMIC_ACQUIRE);
#endif
 }
 void set(long x){
#ifdef _MSC_VER
  _InterlockedExchange(&value,x);
#else
  __atomic_store_n(&value,x,__ATOMIC_RELEASE);
#endif
 }
};
struct BakeThread {
 void* context;void (*run)(void*);
#ifdef _WIN32
 void* handle;
 static u32 entry(void* p){
#else
 pthread_t handle;
 static void* entry(void* p){
#endif
  auto& t=*(BakeThread*)p;t.run(t.context);return 0;
 }
 bool start(void* p,void (*fn)(void*)){
  context=p;run=fn;
#ifdef _WIN32
  handle=CreateThread(nullptr,0,entry,this,0,nullptr);return handle!=nullptr;
#else
  return !pthread_create(&handle,nullptr,entry,this);
#endif
 }
 void join(){
#ifdef _WIN32
  WaitForSingleObject(handle,0xffffffff);CloseHandle(handle);
#else
  pthread_join(handle,nullptr);
#endif
 }
};

// Own every byte used by the live renderer. In particular FlightPages,
// track buffers and device handles cannot be shallow-copied from a bake.
struct BakePreview {
 byte ends[MAX_N];Scene scene;Options opt;Pose now[MAX_N];Masonry structure;Connections connections;
 struct {NodeShape shape[MAX_N];ShardWorld debris;Options options;} lattice;
 Flight flights[MAX_SHOTS];FlightPoint points[MAX_SHOTS];FlightPoint* pages[MAX_SHOTS];
 bool fired[MAX_SHOTS],scanning,initialized;
 struct {int frames;} cache;
 struct {int stable;bool risky;} quiet;
 int tick,endTick,active,asleep,shards;
 int activeBodies()const{return active;}
 int sleepingBodies()const{return asleep;}
 double elapsed;
 Recovery saved;
 void capture(const Simulation& s,const Recovery& r){
  if(!initialized||scanning!=s.scanning){
   scene=s.scene;opt=s.opt;initialized=true;
  }
  scanning=s.scanning;tick=s.tick;endTick=s.endTick;elapsed=s.elapsed;
  cache.frames=s.cache.frames;quiet={s.quiet.stable,s.quiet.risky};
  active=s.activeBodies();asleep=s.sleepingBodies();saved=r;
  structure.broken=s.structure.broken;connections.broken=s.connections.broken;
  int n=s.n;memset(ends,0,n);
  if(s.opt.flex)for(int k=s.connections.firstCut;k<s.scene.jointCount;k++){
   if(s.connections.brokenAt[k]<0)continue;
   auto link=s.scene.joints[k];int side=2*(s.mesh.axis[k]-1);
   ends[link.a]|=byte(1<<side);ends[link.b]|=byte(2<<side);
  }
  memcpy(now,s.now,n*sizeof(Pose));
  connections.firstCut=s.connections.firstCut;
  int links=connections.firstCut;
  memcpy(connections.seam,s.connections.seam,links*sizeof(connections.seam[0]));
  memcpy(connections.brokenAt,s.connections.brokenAt,links*sizeof(double));
  double time=double(tick)/(opt.hz*opt.sub);
  for(int i=0;i<scene.count;i++){
   fired[i]=s.fired[i];auto& f=flights[i];f.count=s.flights[i].count?1:0;
   if(f.count){
    points[i]=s.flights[i].sample(time,opt);pages[i]=points+i;
    f.keys.data=pages+i;
   }
  }
  if(opt.nodes){
   lattice.options=s.lattice.options;
   memcpy(lattice.shape,s.lattice.shape,n*sizeof(NodeShape));
   structure.count=s.structure.count;
   memcpy(structure.link,s.structure.link,n*sizeof(structure.link[0]));
   memcpy(structure.joints,s.structure.joints,structure.count*sizeof(Joint));
  }
  auto& d=lattice.debris;auto& src=s.lattice.debris;
  d.enabled=false;shards=0;
  if(!opt.nodes&&!opt.slabChips())return;
  d.enabled=src.enabled;d.opt=src.opt;d.energy=src.energy;d.chips=src.chips;
  d.refined=src.refined;d.live=src.live;d.used=0;
  memcpy(d.cells,src.cells,n*sizeof(d.cells[0]));
  if(opt.nodes){
   memcpy(d.log.lost,src.log.lost,n*sizeof(d.log.lost[0]));
   memcpy(d.log.marks,src.log.marks,n*sizeof(d.log.marks[0]));
  }
  d.log.count=minv(2400,src.log.count);
  memcpy(d.log.cues,src.log.cues+src.log.count-d.log.count,d.log.count*sizeof(ImpactCue));
  if(d.enabled)for(int i=0;i<src.used;i++)if(!src.parts[i].dead){
   d.parts[d.used++]=src.parts[i];shards+=src.parts[i].asleep();
  }
 }
};

// The solver lends the state to exactly one service at a tick boundary.
// Only the solver waits for that handoff. The window never waits for a
// preview, a checkpoint, or the end of a physics step.
struct BakeJob {
 enum {RUN,CANCEL,PAUSE,CLOSE};
 enum {COMPLETE,FAILED,STOPPED};
 BakeFlag command,disable,ready,done,saving;
 BakeThread physics,writer,visual;
 Signal writeRequest,viewRequest,returned;
 Temp* output;const void* data;u32 bytes;bool written;
 static bool append(void* context,Temp* file,const void* p,u32 n){
  auto& job=*(BakeJob*)context;
  job.output=file;job.data=p;job.bytes=n;
  // Acknowledge before reusing the buffer or accepting a replay frame.
  job.writeRequest.send();job.returned.wait();job.output=nullptr;
  return job.written;
 }
 void routeWrites(bool on){
  auto route=[&](RecordingFile& file){
   file.context=on?this:nullptr;file.dispatch=on?append:nullptr;
  };
  route(simulation->cache.file);route(simulation->fasteners.file);
  route(simulation->lattice.debris.track.disk);
 }
 Simulation* simulation;Recovery* recovery;MapFile* file;Scene* source;Options settings;
 Recovery initial;BakePreview views[2];
 int front,back,result;
 bool live,visible,resume,trial,shutdown,closeRequested;
 double startTime;
 void service(bool disk){
  auto& signal=disk?writeRequest:viewRequest;
  for(;;){
   signal.wait();if(shutdown)return;
   if(disk&&output)written=output->put(data,bytes);
   else if(disk){
    auto& c=simulation->compute;
    bool cuda=c.kind==2;
    bool ok=!cuda||!c.cuda.cuCtxSetCurrent(c.cuda.ctx);
    if(!ok||!recovery->save(*simulation,*file,*source,settings)){
     recovery->warning=true;recovery->savedAt=seconds();
    }
    if(cuda)c.cuda.cuCtxSetCurrent(nullptr);
   }else views[back].capture(*simulation,*recovery);
   returned.send();
  }
 }
 void publish(){
  if(ready.get())return;
  viewRequest.send();returned.wait();ready.set(1);
 }
 void save(){
  saving.set(1);writeRequest.send();returned.wait();saving.set(0);
 }
 int solve(){
  auto& s=*simulation;auto& r=*recovery;
  if(!resume){
   if(!s.begin(*source,settings,trial))return FAILED;
   r.savedAt=seconds();
  }else if(s.compute.kind==2&&s.compute.cuda.cuCtxSetCurrent(s.compute.cuda.ctx)){
   s.fail("Не удалось восстановить контекст CUDA");return FAILED;
  }
  publish();double next=seconds()+1./24;
  while(s.busy){
   bool off=disable.get()!=0;
   if(s.sleepDisabled!=off){s.wakeBodies();s.sleepDisabled=off;}
   long action=command.get();
   if(action!=RUN){
    if(action!=CANCEL&&r.enabled&&!trial){
     save();
     if(r.warning){command.set(RUN);publish();continue;}
    }
    s.stop();return STOPPED;
   }
   bool scan=s.scanning;
   if(!s.step())return FAILED;
   if(s.busy&&!trial&&r.enabled&&(seconds()-r.savedAt>=30||scan!=s.scanning||
      (!r.pending&&!r.warning&&s.tick>=maxv(1,s.endTick/10))))save();
   if(s.busy&&seconds()>=next&&!ready.get()){publish();next=seconds()+1./24;}
  }
  return COMPLETE;
 }
 void finishServices(bool disk,bool view){
  shutdown=true;
  if(disk){writeRequest.send();writer.join();}
  if(view){viewRequest.send();visual.join();}
  writeRequest.close();viewRequest.close();returned.close();
 }
 bool launch(Simulation& s,Recovery& r,MapFile& f,Scene& scene,Options opt,bool test,bool restored){
  initial=r;simulation=&s;recovery=&r;file=&f;source=&scene;settings=opt;trial=test;resume=restored;
  visible=shutdown=closeRequested=false;front=0;back=1;
  for(auto& v:views)v.initialized=false;
  startTime=seconds()-(resume?s.elapsed:0);
  command.set(RUN);disable.set(s.sleepDisabled);done.set(0);ready.set(0);saving.set(0);
  writeRequest.init();viewRequest.init();returned.init();
  bool disk=writer.start(this,[](void* p){((BakeJob*)p)->service(true);});
  bool view=disk&&visual.start(this,[](void* p){((BakeJob*)p)->service(false);});
  if(!view||!physics.start(this,[](void* p){
   auto& job=*(BakeJob*)p;
   job.output=nullptr;job.routeWrites(true);
   job.result=job.solve();
   job.routeWrites(false);
   job.finishServices(true,true);
   job.done.set(1);
  })){finishServices(disk,view);return false;}
  live=true;return true;
 }
 void poll(){
  if(ready.get()){front=back;back=1-front;visible=true;ready.set(0);}
 }
 void join(){
  physics.join();live=false;
  auto& c=simulation->compute;
  if(c.kind==2&&c.cuda.ctx)c.cuda.cuCtxSetCurrent(c.cuda.ctx);
 }
};
