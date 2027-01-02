#pragma once
#include "disk.hpp"
#include "simulation.hpp"

// Private, versioned checkpoints for this build only. Never serialize
// handles, pool state, pointers, or the simulation as a memory image.
struct TapeIO {
 Disk file;
 bool reading,ok;
 u32 digest;
 u64 offset;
 bool open(const char* path,bool load,bool fresh,u64 at=0,u32 hash=2166136261u){
  reading=load;digest=hash;offset=at;
  return ok=file.open(path,!load,fresh)&&file.seek(at);
 }
 bool data(void* ptr,u32 len){
  if(!ok||!len)return ok;
  if(!(reading?file.read(ptr,len):file.io.put(ptr,len)))return ok=false;
  auto p=(const byte*)ptr;
  for(u32 i=0;i<len;i++)digest=(digest^p[i])*16777619u;
  offset+=len;return true;
 }
 template<class T> void one(T& value){data(&value,sizeof(T));}
 template<class T> void many(T* p,int count){data(p,u32(count*sizeof(T)));}
 bool ready(){bool good=ok&&file.flush();file.io.close();return good;}
};
struct Recovery {
 struct Header {
  u32 magic,version,layout,checksum;
  int tick,end,scan,frames,blocks,sections; // editor count and baked body count
  double elapsed;
  u64 length;
  u32 hash;int joints; // including internal section links
 } last;
 static_assert(sizeof(Header)==64);
 bool enabled,pending,warning;
 double savedAt;
 const char* statePath()const{return testing?"Test-Resume.sbr":"SimBox-Resume.sbr";}
 const char* framesPath()const{return testing?"Test-Frames.sbd":"SimBox-Frames.sbd";}
 const char* scratchPath()const{return testing?"Test-Resume.tmp":"SimBox-Resume.tmp";}
 bool testing;
 static constexpr u32 magic=0x52425853,version=921;
 static constexpr u32 layout=sizeof(Particle)*127+sizeof(Options)*13+sizeof(ShardWorld::Fragment)*31+
                             sizeof(Scene)+sizeof(MapFile::Data)*3+sizeof(Joint)*17;
 bool inspect(bool test=false){
  testing=test;enabled=true;pending=warning=false;last={};savedAt=seconds();
  Disk d={};
  if(!d.open(statePath(),false))return false;
  if(!d.read(&last,sizeof(last))||last.magic!=magic||last.layout!=layout||last.version!=version||
    last.tick<0||last.tick>=last.end||last.end>480000||last.frames<0||last.frames>60001||
    last.blocks<1||last.blocks>last.sections||last.sections>MAX_N||
    last.joints<0||last.joints>MAX_CONNECTIONS||last.scan<0||last.scan>1){
   warning=true;last={};return false;
  }
  return pending=true;
 }
 void discard(){
  if(enabled){Disk::erase(statePath());Disk::erase(framesPath());Disk::erase(scratchPath());}
  pending=warning=false;last={};savedAt=seconds();
 }
 // Append new frames only. Restore through the normal cache API so a
 // restarted process can choose different RAM pages and temporary files.
 bool frames(Simulation& s,TapeIO& stream,int from,int to){
  auto& cache=s.cache;auto& track=s.lattice.debris.track;
  if(!stream.reading&&s.opt.fine()&&track.frames!=to)return false;
  for(int k=from;k<to;k++){
   MassFrame m={};if(!stream.reading)m=cache.massFrames[k];
   stream.one(m);
   auto p=stream.reading?(Pose*)cache.pair[1]:cache.at(k);
   if(!p||!stream.data(p,cache.stride))return false;
   if(stream.reading&&!cache.put(p,m,s.opt.nodes?(const NodeShape*)(p+s.n):nullptr,cache.readings(p)))return false;
   auto& trackJ=s.fasteners;
   if(trackJ.count){
    auto row=stream.reading?trackJ.buffer:trackJ.at(k);
    if(!row||!stream.data(row,trackJ.stride()))return false;
    if(stream.reading&&!trackJ.append(k))return false;
   }
   if(s.opt.fine()){
    int count=stream.reading?0:track.pages[k].count;stream.one(count);
    if(!stream.ok||count<0||count>maxLeaves)return false;
    auto q=stream.reading?track.buffer[0]:track.at(k);
    if(!q||!stream.data(q,count*sizeof(ShardSample)))return false;
    if(stream.reading){
     for(int i=0;i<count;i++)if(q[i].id<0||q[i].id>=s.lattice.debris.used)return false;
     if(!track.write(count))return false;
    }
   }
  }
  return stream.ok;
 }
 bool physics(Simulation& s,TapeIO& f){
  int n=s.n;auto& g=s.structure;
  f.many(s.probe.integrated,n);f.one(s.moving);f.one(s.pieceCount);
  if(!f.ok||s.pieceCount<0||s.pieceCount>n)return false;
  f.many(s.pieces,s.pieceCount+1);f.many(s.owner,n);f.one(s.largest);f.one(s.linksLost);
  f.many(s.grounded,n);f.one(s.awake);f.one(s.previous);f.one(s.fired);f.one(s.recheck);
  f.many(s.damage,n);f.many(s.body,n);f.many(s.now,n);f.many(s.released,n);
  auto& c=s.connections;int joints=s.scene.jointCount;
  auto& q=s.quiet;
  f.one(s.sleepDisabled);f.one(q.stable);f.one(q.remaining);f.one(q.risky);
  int hz=s.opt.hz*s.opt.sub;
  if(!f.ok||q.stable<0||q.stable>(hz+1)/2+1||q.remaining<0||q.remaining>2*hz||
     (q.remaining&&(!q.stable||s.opt.nodes||s.sleepDisabled)))return false;
  if(!s.opt.nodes){
   f.many(q.start,n);f.many(q.face,g.count);f.many(q.joint,joints);
   f.many(q.age,n);f.many(q.group,n);f.many(q.resume,n);f.many(s.probe.held,n);
   if(f.reading){
    q.count=0;
    for(int i=0;i<n;i++){
     if(q.age[i]<-2*hz||q.age[i]>(hz+1)/2+1)return false;
     if(q.age[i]<0){
      if(q.group[i]<0||q.group[i]>=n||s.sleepDisabled)return false;
      q.count++;
     }
    }
    if(q.remaining&&q.count!=n)return false;
   }
  }
  if(s.opt.waves()){
   f.one(s.pendingShock);f.many(c.source,n);f.many(c.correction,n);f.one(s.shockStart);f.one(s.crushWork);f.one(c.fractureWork);
   if(!(s.pendingShock>=0&&s.pendingShock<=1&&s.shockStart>=0&&s.shockStart<=s.opt.duration&&s.crushWork>=0&&c.fractureWork>=0))return false;
  }
  f.one(c.broken);f.many(c.brokenAt,joints);f.many(c.breakPoint,joints);f.many(c.peak,joints);f.many(c.demand,joints);
  f.many(c.seatRatio,c.firstCut);f.many(c.seatPeak,c.firstCut);
  f.many(c.damage,joints);f.many(c.plastic,joints);f.many(c.wear,c.firstCut);
  if(!f.ok||c.broken<0||c.broken>joints)return false;
  if(f.reading){
   int broken=0;
   for(int k=0;k<joints;k++){
    if(!(c.damage[k]>=0&&c.damage[k]<=1&&dot(c.plastic[k],c.plastic[k])<=1))return false;
    if(k<c.firstCut){
     auto& w=c.wear[k];
     if(!(w.stopAt==-1||(w.stopAt>=0&&w.stopAt<=s.opt.duration))||
        !(w.elongation>=0&&w.elongation<=.35f&&w.high>=0&&w.low>=0&&w.peakStop>=0&&
          ab(w.angle)<1.e9f&&dot(w.slip,w.slip)<1&&w.cause>=0&&w.cause<=4))return false;
    }
    if(c.brokenAt[k]==-1)continue;
    if(!(c.brokenAt[k]>=0&&c.brokenAt[k]<=s.opt.duration))return false;
    ++broken;
   }
   if(broken!=c.broken)return false;
  }
  f.one(g.broken);f.many(g.degree,n);f.many(g.joints,g.count);
  if(!f.ok)return false;
  if(f.reading){
   for(int i=0;i<n;i++)if(s.body[i].sections<0||s.body[i].sections>4||s.body[i].part<0||s.body[i].part>s.pieceCount||s.owner[i]<0||s.owner[i]>=n)return false;
   // begin() built the intact lattice. Restore the topology as well as
   // the saved forces, so a failed face cannot carry a component again.
   int broken=0;
   for(int j=0;j<g.count;j++){
    auto& e=g.joints[j];
    if(e.a<0||e.a>=n||e.b<0||e.b>=n||e.axis<0||e.axis>2||
       !(dot(e.plastic,e.plastic)<=1))return false;
    int a=2*e.axis,b=a+1;
    if(g.link[e.a][a]!=j||g.link[e.b][b]!=j)return false;
    if(e.broken){g.neighbor[e.a][a]=g.neighbor[e.b][b]=-1;++broken;}
   }
   if(broken!=g.broken)return false;
  }
  for(int j=0;j<s.scene.count;j++){
   auto& t=s.flights[j];int count=t.count;
   f.one(count);f.one(t.first);f.one(t.ground);f.one(t.contact);
   if(!f.ok||count<0||count>1000000000||t.first>=count||t.ground>=count||t.first< -1||t.ground< -1)return false;
   for(int i=0;i<count;){
    int len=minv(FlightPages::pageSize,count-i);
    if(f.reading&&!t.keys.put(i,{}))return false;
    f.many(t.keys.data[i/FlightPages::pageSize],len);if(!f.ok)return false;i+=len;
   }
   t.count=count;
  }
  auto& l=s.lattice;auto& d=l.debris;
  auto& log=d.log;f.one(log.count);f.one(log.dropped);
  if(!f.ok||log.count<0||log.count>(s.opt.nodes?log.nodeLimit:c.firstCut))return false;
  f.many(log.cues,log.count);
  if(!s.opt.nodes){
   if(f.reading)for(int i=0;i<log.count;i++){
    auto& cue=log.cues[i];
    if(cue.type!=FASTENER_BREAK||cue.kind<0||cue.kind>=FASTENER_COUNT||
       !(cue.time>=(i?log.cues[i-1].time:0.)&&cue.time<=s.opt.duration))return false;
   }
   auto& land=s.landings;
   f.one(land.count);if(!f.ok||land.count<0||land.count>Simulation::Landings::limit)return false;
   f.many(land.items,land.count);if(!f.ok)return false;
   if(f.reading)for(int j=0;j<land.count;j++){
    auto& a=land.items[j];
    if(a.id<0||a.id>=n||!(a.time>=0&&a.time<=s.opt.duration&&a.power>0&&a.power<=.5f))return false;
    land.seen[a.id]=true;
   }
   auto& cache=s.cache;
   int count=cache.impactCount;f.one(count);
   if(!f.ok||count<0||count>s.scene.count)return false;
   for(int i=0;i<count;i++){
    double time=f.reading?0:cache.impacts[i].time;f.one(time);
    if(!f.ok||!(time>=(i?cache.impacts[i-1].time:0.)&&time<=s.opt.duration))return false;
    auto* key=f.reading?cache.addImpact(time):cache.impacts+i;
    if(!key)return false;
    f.one(key->mass);f.many(key->poses,n);
   }
   if(!s.opt.slabChips())return f.ok;
  }else{
   f.many(s.cache.release,n);f.many(l.state,n);f.many(l.seams,g.count);f.many(l.shape,n);
  f.one(l.fractures);f.one(l.dt);f.one(l.reverse);f.one(l.pass);
  }
  f.one(d.energy);f.one(d.used);f.one(d.live);f.one(d.hot);f.one(d.splits);
  f.one(d.secondary);f.one(d.chips);f.one(d.refined);f.one(d.blocked);f.one(d.deepest);f.one(d.wearBreaks);
  f.one(d.substep);f.one(d.quota);f.one(d.reserve);f.one(d.time);
  if(!f.ok||d.used<0||d.used>maxPieces)return false;
  f.many(d.cells,n);f.many(d.parts,d.used);
  if(f.reading)for(int j=0;j<d.used;j++)if(d.parts[j].owner<0||d.parts[j].owner>=n||d.parts[j].sides>12)return false;
  f.many(log.marks,n);f.many(log.lost,n);
  if(s.opt.local()){
   auto& r=s.local;
   f.one(r.axis);f.one(r.cuts);f.one(r.hits);f.one(r.loose);f.one(r.checks);f.one(r.count);
   f.one(r.maxDeltaP);f.one(r.maxDeltaE);f.one(r.smallest);f.one(r.invalid);
   if(!f.ok||r.count<0||r.count>s.opt.frames())return false;
   f.many(r.frames,r.count);
  }
  return f.ok;
 }
 bool save(Simulation& s,MapFile& file,const Scene& source,const Options& options){
  if(!enabled||!s.busy||s.trial||options.flex!=s.opt.flex||options.realisticCubes!=s.opt.realisticCubes||
     source.n!=(s.opt.flex?s.mesh.originalN:s.n)||
     source.jointCount!=(s.opt.flex?s.mesh.originalJoints:s.scene.jointCount)||
     !file.encode(source,options))return false;
  Header h={magic,version,layout,0,s.tick,s.endTick,int(s.scanning),s.cache.frames,source.n,s.n,s.elapsed,0,0,s.scene.jointCount};
  if(pending&&(last.sections!=h.sections||last.blocks!=h.blocks||last.joints!=h.joints))return false;
  int from=pending?last.frames:0;
  if(from>h.frames)return false;
  TapeIO tape={};
  if(!tape.open(framesPath(),false,!pending,pending?last.length:0,pending?last.hash:2166136261u))return false;
  bool ok=frames(s,tape,from,h.frames);
  // A read from a disk-backed cache moves the shared stream position.
  bool restored=s.cache.file.toEnd();
  restored=s.lattice.debris.track.disk.toEnd()&&restored;
  if(!restored||!ok||!tape.ready())return false;
  h.length=tape.offset;h.hash=tape.digest;
  TapeIO state={};
  if(!state.open(scratchPath(),false,true))return false;
  state.one(h);state.one(file.data);Options settings=options;state.one(settings);
  if(!physics(s,state))return false;
  h.checksum=state.digest;
  if(!state.file.seek(0)||!state.file.io.put(&h,sizeof(h))||!state.ready())return false;
  if(!Disk::publish(scratchPath(),statePath()))return false;
  last=h;pending=true;warning=false;savedAt=seconds();return true;
 }
 bool restoreImpl(Simulation& s,MapFile& file,Scene& source,Options& options){
  TapeIO state={},tape={};Header h={};Options settings={};
  if(!pending||!state.open(statePath(),true,false)||!tape.open(framesPath(),true,false))return false;
  if(!state.file.read(&h,sizeof(h)))return false;
  for(u32 i=0;i<sizeof(h);i++)if(((byte*)&last)[i]!=((byte*)&h)[i])return false;
  u32 checksum=h.checksum;h.checksum=0;
  // Include header fields in the checksum without hashing the checksum itself.
  for(u32 i=0;i<sizeof(h);i++)state.digest=(state.digest^((byte*)&h)[i])*16777619u;
  state.one(file.data);state.one(settings);
  if(!state.ok||file.data.n!=h.blocks||!file.verify(file.size())||
     settings.flex!=file.flexFlag()||settings.realisticCubes!=file.cubeFlag()||
     file.jointCount()>h.joints)return false;
  if(settings.device<0||settings.device>=s.compute.devices.n||settings.ramMB<1||settings.ramMB>1048576)return false;
  file.unpack(source,settings);
  if(h.end!=settings.steps()||h.frames!=(h.scan?0:1+int((long long)h.tick*settings.rate/(settings.hz*settings.sub)))||
     (h.scan&&!settings.survey())||!s.begin(source,settings))return false;
  // begin rebuilds the member mesh from the editor map. Never decode
  // solver arrays or frame strides against a different topology.
  if(s.n!=h.sections||s.scene.jointCount!=h.joints)return false;
  if(!h.scan&&s.scanning){s.scanning=false;if(!s.resetStage(true))return false;}
  // begin/resetStage already wrote the initial pose. Replace it instead
  // of inserting an extra frame at t=0 before the restored prefix.
  s.cache.frames=0;s.cache.loaded[0]=s.cache.loaded[1]=-1;
  if(s.cache.file.f&&!s.cache.file.get(0,s.cache.pair[0],0))return false;
  if(s.fasteners.file.f&&!s.fasteners.file.get(0,s.fasteners.buffer,0))return false;
  s.fasteners.loaded=-1;
  s.lattice.debris.track.truncate(0);
  if(!physics(s,state)||state.digest!=checksum||!frames(s,tape,0,h.frames)||
     tape.offset!=h.length||tape.digest!=h.hash)return false;
  s.tick=h.tick;s.elapsed=h.elapsed;s.startTime=seconds()-h.elapsed;
  options=settings;warning=false;savedAt=seconds();return true;
 }
 bool restore(Simulation& s,MapFile& file,Scene& target,Options& o){
  // Stage the source independently. Never replace the editor map on a failed read.
  Scene* tmp=(Scene*)malloc(sizeof(Scene));
  if(!tmp)return false;
  memset(tmp,0,sizeof(Scene));
  bool ok=restoreImpl(s,file,*tmp,o);if(ok)target=*tmp;else s.stop();
  free(tmp);return ok;
 }
};
