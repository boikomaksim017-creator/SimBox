#pragma once
#include "compute.hpp"
#include "world_nodes.hpp"
#include "world_local.hpp"
#include "world_loads.hpp"
// Playback tracks only the heaviest coherent assembly. Cache the measured
// centres with the poses so scrubbing never consults the final physics state.
struct MassFrame {
 V center,pivot;
 float kg;
 int id; // grounded component < 0, detached piece > 0, no assembly = 0
 bool bearing;
 float angle,demand;
 int total,failed,struts;
 static MassFrame blendAt(MassFrame a,MassFrame b,float f){
  if(f>=1)return b;
  if(a.id==b.id&&a.kg==b.kg){
   a.center+=(b.center-a.center)*f;
   a.angle+=(b.angle-a.angle)*f;a.demand+=(b.demand-a.demand)*f;
  }
  return a;
 }
};
#include "world_ranges.hpp"
struct Cache {
 ReplayBounds bounds;
 MassFrame* massFrames;
 // The ball is sampled between frames. Store the one irreversible
 // transition per cell as well, so it cannot hide behind an old face.
 struct Release {double time;NodeShape shape;};
 Release release[MAX_N];
 // One extra rigid pose per projectile, shared by playback, inspection
 // and export. Keep the fixed-rate tape (including GPU strides) unchanged.
 struct Impact {double time;Pose* poses;MassFrame mass;};
 Impact impacts[MAX_SHOTS];
 int impactCount;
 Impact* addImpact(double time){
  if(impactCount>=MAX_SHOTS)return nullptr;
  Pose* poses=(Pose*)malloc(n*sizeof(Pose));if(!poses)return nullptr;
  // Shots are processed in editor order within a solver slice.
  int i=impactCount++;
  while(i&&impacts[i-1].time>time){impacts[i]=impacts[i-1];--i;}
  impacts[i]={time,poses,{}};
  return impacts+i;
 }
 struct Span {
  double begin,end;
  const Pose *left,*right;
  MassFrame a,b;
  float fraction(double t)const{return end>begin?clamp(float((t-begin)/(end-begin)),0.f,1.f):0.f;}
 };
 // Split both the physics tick being recorded and the playback interval.
 // Two hits in one recording frame must not hide one another.
 Span split(Span r,double t)const{
  for(int i=0;i<impactCount;i++){
   auto& key=impacts[i];
   if(key.time<=r.begin||key.time>r.end)continue;
   if(key.time<=t&&key.time<r.end){
    r.begin=key.time;r.left=key.poses;r.a=key.mass;
   }else{
    r.end=key.time;r.right=key.poses;r.b=key.mass;break;
   }
  }
  return r;
 }
 Span interval(int i,int j,int hz,double t,const Pose* x,const Pose* y)const{
  return split({double(i)/hz,double(j)/hz,x,y,massFrames[i],massFrames[j]},t);
 }
 MassFrame massAt(double time,int hz)const{
  double frame=replayFrame(time,hz,frames);int i=int(frame);
  if(frame==i)return massFrames[i];
  auto r=interval(i,i+1,hz,time,nullptr,nullptr);
  return MassFrame::blendAt(r.a,r.b,r.fraction(time));
 }
 static constexpr int limit=MAX_N*(sizeof(Pose)+sizeof(NodeShape)+sizeof(Probe));
 alignas(Pose) byte pair[2][limit];
 Compute* video;byte* ram;bool nodes,seekWrite;RecordingFile file;int n,frames,loaded[2],readFault;u32 stride;
 void clear(){
  while(impactCount)free(impacts[--impactCount].poses);
  if(massFrames)free(massFrames);
  if(ram)free(ram);
  massFrames=nullptr;ram=nullptr;video=nullptr;file.close();frames=0;loaded[0]=loaded[1]=-1;
 }
 bool init(Options o,int count,Compute* machine){
  clear();seekWrite=false;n=count;nodes=o.nodes;
  if(nodes)for(int i=0;i<n;i++)release[i].time=-1;
  stride=n*(sizeof(Pose)+sizeof(Probe)+(nodes?sizeof(NodeShape):0));
  massFrames=(MassFrame*)malloc(o.frames()*sizeof(MassFrame));if(!massFrames)return false;
  if(o.video){
   if(!machine||o.bytes(n)>u64(o.videoMB)*1048576||!machine->videoInit(o.bytes(n)))return false;
   video=machine;return true;
  }
  if(o.disk)return file.open();
  u64 bytes=o.bytes(n);if(bytes>u64(o.ramMB)*1048576)return false;
  ram=(byte*)malloc(bytes);return ram!=nullptr;
 }
 Probe* readings(Pose* frame)const{
  return (Probe*)((byte*)frame+stride-n*sizeof(Probe));
 }
 bool put(const Pose* poses,MassFrame measured,const NodeShape* cells=nullptr,const Probe* info=nullptr){
  if(nodes&&!cells)return false;
  massFrames[frames]=measured;
  byte* out=ram?ram+usize(frames)*stride:pair[0];
  memcpy(out,poses,n*sizeof(Pose));
  if(nodes)memcpy(out+n*sizeof(Pose),cells,n*sizeof(NodeShape));
  auto data=readings((Pose*)out);
  if(info)memcpy(data,info,n*sizeof(Probe));else memset(data,0,n*sizeof(Probe));
  if(!ram){
   loaded[0]=-1;
   if(!video&&seekWrite&&!file.seek(u64(frames)*stride))return false;
   seekWrite=false;
   if(video?!video->videoWrite(usize(frames)*stride,(Pose*)out,stride):!file.put(out,stride))return false;
  }
  bounds.append(frames,n,poses,data);
  ++frames;return true;
 }
 Pose* at(int f){
  if(f<0||f>=frames)return nullptr;
  if(ram)return (Pose*)(ram+usize(f)*stride);
  int i=f&1;
  if(loaded[i]!=f){
   loaded[i]=-1;
   seekWrite=!video;
   if(video?!video->videoRead(usize(f)*stride,(Pose*)pair[i],stride):!file.get(u64(f)*stride,pair[i],stride)){
    readFault=f;return nullptr;
   }
   loaded[i]=f;
  }
  return (Pose*)pair[i];
 }
 bool sample(double time,int hz,Pose* dest,NodeShape* cells=nullptr,Probe* probes=nullptr){
  readFault=-1;if(!frames)return false;
  double frame=replayFrame(time,hz,frames);int a=int(frame);
  Pose* x=at(a);if(!x)return false;
  if(probes)memcpy(probes,readings(x),n*sizeof(Probe));
  Pose* y=frame==a?x:at(minv(frames-1,a+1));if(!y)return false;
  auto r=interval(a,frame==a?a:a+1,hz,time,x,y);
  float fraction=frame==a?0.f:r.fraction(time);
  for(int i=0;i<n;++i){
   dest[i]=blend(r.left[i],r.right[i],fraction);
   if(!cells||!nodes)continue;
   const auto& left=((NodeShape*)(x+n))[i];const auto& right=((NodeShape*)(y+n))[i];
   auto& key=release[i];
   if(((left.broken^right.broken)&NodeShape::rubble)&&key.time>=0&&time>=key.time){
    double span=double(a+1)/hz-key.time;
    cells[i]=interpolate(key.shape,right,span>0?clamp(float((time-key.time)/span),0.f,1.f):1.f);
   }else cells[i]=interpolate(left,right,float(frame-a));
   if((left.broken^right.broken)&NodeShape::rubble)dest[i].p=cells[i].center();
  }
  return true;
 }
};
inline V pos(const Particle& a){return {a.x,a.y,a.z};}
inline V vel(const Particle& a){return {a.vx,a.vy,a.vz};}
inline V vector3(Axis a){return {a.x,a.y,a.z};}
inline Axis axis3(V a){return {a.x,a.y,a.z};}
static_assert(sizeof(Particle)==272&&CUBOID==4);
inline void loadProfile(Particle& a,const Profile& g){
 a.sections=g.count;
 for(int k=0;k<g.count;k++){
  a.centers[k]=axis3(g.boxes[k].center);
  a.sizes[k]=axis3(g.boxes[k].half);
 }
 V diag,off;g.tensor(diag,off);
 a.diagonal=axis3(diag);a.offDiagonal=axis3(off);
 a.radii=plus3(a.radii,ax(ab(g.centroid.x),ab(g.centroid.y),ab(g.centroid.z)));
}
inline void loadMitre(Particle& a,Paint p){
 int axis=p.member.axis();V centroid=p.centroid(),diag,off;
 a.form=MITRE_FORM;a.centers[0]=axis3(p.mitre.lo);a.centers[1]=axis3(p.mitre.hi);
 a.centers[2]=axis3(centroid);a.centers[3]=axis3(directionOf(axis));
 a.sizes[0]=axis3(directionOf(axis%3+1));a.sizes[1]=axis3(directionOf((axis+1)%3+1));
 float r=0;
 for(int k=0;k<8;k++)r=maxv(r,len(p.corner(k)-centroid));
 a.sizes[2].x=r;
 p.mitre.tensor(axis,p.span,diag,off);
 a.diagonal=axis3(diag);a.offDiagonal=axis3(off);
}
inline void orient(Particle& a,Q q){
 a.axis[0]=axis3(rotate(q,{1,0,0}));
 a.axis[1]=axis3(rotate(q,{0,1,0}));
 a.axis[2]=axis3(rotate(q,{0,0,1}));
}
inline Q compose(Q a,Q b){
 V axis=V{a.x,a.y,a.z}*b.w+V{b.x,b.y,b.z}*a.w+cross({a.x,a.y,a.z},{b.x,b.y,b.z});
 return {axis.x,axis.y,axis.z,a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z};
}
#include "world_support.hpp"
#include "world_connections.hpp"
#include "world_probe.hpp"
struct Piece {
 V home,center,pivot,axis,velocity;
 double massKg,inertiaKgM2;
 float speed,angle;
 Q rotation;
 bool active,hinged;
 float acceleration(V g)const{
  double torque=massKg*dot(cross(center-pivot,g),axis);
  return float(torque/inertiaKgM2);
 }
 void advance(float dt,float gravity,float damp){
  V g={0,-gravity,0};
  // Two half kicks evaluate the gravitational moment on the changing arm.
  if(hinged)speed+=.5f*dt*acceleration(g);
  speed*=damp;
  angle+=speed*dt;
  V v=axis*float(sin(angle*.5f));
  rotation={v.x,v.y,v.z,float(cos(angle*.5f))};
  if(hinged){
   center=pivot+rotate(rotation,home-pivot);
   float alpha=acceleration(g);
   speed+=.5f*dt*alpha;
   velocity=cross(axis*speed,center-pivot);
   V a=cross(axis*alpha,center-pivot)+cross(axis*speed,velocity);
   // A bearing can push but cannot pull. Retain the tangential velocity
   // at lift-off and continue individual integration.
   if(a.y+gravity<0)hinged=false;
  }else{
   velocity=(velocity+g*dt)*damp;
   center+=velocity*dt;
  }
 }
};
struct Simulation {
 struct Landings {
  static constexpr int limit=768;
  struct Hit {double time;V p;float power;int id;} items[limit];
  int count;bool seen[MAX_N];
 } landings;
 FastenerTrack fasteners;
 BearingSolver bearings;
 Flight flights[MAX_SHOTS];
 ProbeTrack probe;LoadPath loads;FrameRest rest;Connections connections;MemberMesh mesh;
 LocalTrace local;
 Options opt;Scene scene;Compute compute;Cache cache;
 int n,tick,moving,grid[BUCKETS+MAX_N],pieceCount;
 Masonry structure;NodeLattice lattice;
 Piece pieces[MAX_N+1];
 int owner[MAX_N],largest,linksLost;
 bool grounded[MAX_N],awake;
 MassFrame previous;
 bool fired[MAX_SHOTS],busy,trial,recheck,scanning;
 float damage[MAX_N];Particle body[MAX_N],tmp[MAX_N];
 Pose now[MAX_N],last[MAX_N],snap[MAX_N],released[MAX_N];
 double startTime,elapsed,estimate;int endTick;
 const char* error;
 #include "world_sleep.hpp"
 #include "world_shock.hpp"
 #include "world_spall.hpp"
 MassFrame heaviest()const{
  if(largest<0){MassFrame m={};m.struts=opt.nodes?lattice.fractures:0;m.total=structure.count+scene.jointCount;m.failed=structure.broken+connections.broken;return m;}
  MassProperties measured={};float angle=0,peak=0;int guided=0;bool supported=grounded[largest];
  for(int i=0;i<n;++i)if(owner[i]==largest){
   if(scene.jointCount&&rest.active(i))supported=true;
   measured.add(pos(body[i]),scene.kg[i]);if(body[i].part)guided=body[i].part;
   Q q=spin(now[i].q,unturn(scene.rotation(i)));
   angle=maxv(angle,opt.nodes?(1.f-body[i].axis[1].y)*.5f:q.x*q.x+q.z*q.z);
  }
  for(int j=0;j<structure.count;j++){
   const Joint& e=structure.joints[j];
   if(!e.broken&&owner[e.a]==largest)peak=maxv(peak,e.demand);
  }
  for(int k=0;k<scene.jointCount;k++){
   auto c=scene.joints[k];
   if(connections.brokenAt[k]<0&&owner[c.a]==largest)peak=maxv(peak,connections.demand[k]/connections.limit(k,c,opt));
  }
  MassFrame m={measured.center(),{},float(measured.kg),supported?-1-largest:1+largest,false};
  m.angle=float(acos(clamp(1.-2.*angle,-1.,1.)));m.demand=peak;
  m.total=structure.count+scene.jointCount;m.failed=structure.broken+connections.broken;m.struts=opt.nodes?lattice.fractures:0;
  if(guided&&pieces[guided].hinged){m.pivot=pieces[guided].pivot;m.bearing=true;}
  return m;
 }
 void labelComponents(){
  memset(structure.seen,0,sizeof(structure.seen));largest=-1;double best=0;
  moving=0;
  for(int i=0;i<n;i++)if(!structure.seen[i]){
   int feet=0,count=structure.collect(i,body,feet);
   grounded[i]=feet>0;
   double kg=0;
   for(int k=0;k<count;k++){
    int j=structure.queue[k];owner[j]=i;kg+=scene.kg[j];
    body[j].live=!feet;moving+=!feet;
   }
   if(count>1&&kg>best){best=kg;largest=i;}
  }
  if(scene.jointCount)largest=connections.heaviest(scene,owner,grounded);
 }
 void detect(){compute.detect();}
 bool flightFailure(){return fail("Не хватило памяти для записи траектории снаряда");}
 bool partial;
 void stop(){
  compute.stop();busy=partial=false;cache.clear();fasteners.clear();lattice.debris.track.clear();
  for(auto& path:flights)path.reset();
 }
 double recordedTime()const{return maxv(0,cache.frames-1)/double(opt.rate);}
 bool fail(const char* msg){
  error=msg;
  // Only fully written, synchronized snapshots can be offered for replay.
  // A refinement survey, benchmark or device-only cache has no CPU replay.
  if(!busy||scanning||trial||opt.video||cache.frames<2){stop();return false;}
  busy=false;partial=true;elapsed=seconds()-startTime;
  compute.stop();
  if(opt.fine())lattice.debris.track.truncate(cache.frames);
  if(opt.local())local.count=minv(local.count,cache.frames);
  for(auto& path:flights)path.trim(recordedTime());
  if(!opt.nodes){
   auto& log=lattice.debris.log;
   while(log.count&&log.cues[log.count-1].time>recordedTime())--log.count;
  }
  return false;
 }
 void hash(const Particle* b){
  memset(grid,255,BUCKETS*sizeof(int));
  for(int i=0;i<n;++i){if(b[i].pinned==2)continue;int k=bucket(bodyCell(b[i].x,&b[i]),bodyCell(b[i].y,&b[i]),bodyCell(b[i].z,&b[i]));
   grid[BUCKETS+i]=grid[k];grid[k]=i;}
 }
 bool begin(const Scene& src,Options opts,bool test=false){
  stop();scene=src;opt=opts;n=scene.n;trial=test;error=nullptr;
  if(scene.count<0||scene.count>MAX_SHOTS)return fail("Проверьте события");
  if(!scene.limits.valid()||n>scene.limits.blocks||!scene.recipes.valid())return fail("Проверьте лимиты и материалы");
  if(!scene.dims.valid())return fail("Проверьте размер детали и шаг сетки");
  if(!opts.air.valid()||!(opts.drag>=0&&opts.drag<=3))return fail("Проверьте настройки среды");
  if(scene.jointCount<0||scene.jointCount>MAX_CONNECTIONS)return fail("Некорректное число соединений");
  if(opts.nodes&&scene.hasFasteners())return fail("Для крепежа выберите модель Блоки");
  if(!opts.validFlex())return fail("Для изгиба и реалистичных кубов выберите Блоки");
  if(!opts.validSpace()||!opts.impact.valid()||(!opts.nodes&&opts.impact.enabled))return fail("Проверьте параметры Узлов+");
  opt=src.inWorld(opts);
  for(int k=0;k<scene.count;k++){
   auto& e=scene.events[k];
   if(e.projectile&&(!e.validBall(scene.limits)||!scene.recipes.matches(e)))return fail("Проверьте параметры снаряда");
  }
  if(!opt.detail.valid())return fail("Проверьте детализацию");
  if(opt.nodes&&(opt.device||opt.video))return fail("Для узлов выберите CPU и RAM или диск");
  if(opt.quality<0||opt.quality>2)return fail("Проверьте точность");
  if(n<=0||n>MAX_N||opt.hz<1||opt.hz>1000||opt.rate<1||opt.rate>opt.hz||
   opt.duration<1||opt.duration>60||opt.sub<1||opt.sub>8||opt.iterations<1||opt.iterations>8||
   opt.threads<1||opt.threads>MAX_THREADS)return fail("Проверьте параметры расчёта");
  for(int i=0;i<n;++i)if(scene.surface[i].kind<0||scene.surface[i].kind>=materialCount||!(scene.surface[i].hardness>0)||!(scene.kg[i]>0&&scene.kg[i]<1.e12f))return fail("Проверьте массу блока");
  for(int i=0;i<n;i++)if(scene.form[i]<0||scene.form[i]>CUBOID||!scene.paint(i).validSpan()||
    ((scene.form[i]||scene.shifted(i))&&opt.nodes))return fail("Проверьте габариты. Для свободных тел выберите Блоки");
  if(opt.adaptive()&&opt.impact.byDensity)
   for(int i=0;i<n;i++)scene.kg[i]=src.bakeMass(i,opt);
  if(opt.flex){
   if(!mesh.expand(scene,&opts))return fail("Проверьте стыки или уменьшите число деталей для изгиба");
   n=scene.n;
  }
  for(int k=0;k<scene.count;k++)scene.events[k]=src.inWorld(scene.events[k]);
  if(!test&&!opt.disk&&!opt.video&&opt.bytes(n)>u64(opt.ramMB)*1048576)return fail("Кэш больше лимита RAM");
  Options budget=opt;
  if(test)for(int i=0;i<scene.count;i++)scene.events[i].delay=0;
  if(test){budget.duration=1;budget.rate=minv(60,budget.rate);budget.disk=false;budget.video=false;budget.ramMB=128;}
  if(!compute.start(opt))return fail("Ошибка устройства. Выберите другой режим");
  if(!cache.init(budget,n,&compute))return fail("Не удалось создать кэш. Проверьте лимит");
  scanning=opt.survey();startTime=seconds();elapsed=0;
  endTick=trial?minv(45,opt.steps()):opt.steps();
  return resetStage(false);
 }
 // At most two neighbours along each in-plane direction of a slab.
 // Refresh both directions before the next Jacobi pass, including on GPU.
 void refreshSeams(){
  if(!opt.flex&&!connections.typed)return;
  static_assert(MAX_N<=65535);
  for(int i=0;i<n;i++)memset(body[i].adjacent,0,sizeof(body[i].adjacent));
  auto add=[&](int i,int j,int from){
   for(int k=from;k<from+4;k++){
    auto& x=body[i].adjacent[k];
    if(x==j+1)break;
    if(!x){x=static_cast<unsigned short>(j+1);break;}
   }
  };
  for(int k=connections.firstCut;k<scene.jointCount;k++)if(connections.brokenAt[k]<0){
   auto c=scene.joints[k];add(c.a,c.b,0);add(c.b,c.a,0);
  }
  // Opposite corners at a plate vertex must not push each other apart
  // as the plate curves. Stop filtering when both paths have cracked.
  for(int i=0;i<n;i++)if(scene.member[i].kind==SLAB){
   auto p=body[i].adjacent;
   for(int j=0;j<4&&p[j];j++)for(int k=0;k<j;k++){
    int a=p[j]-1,b=p[k]-1;
    V d=rotate(unturn(scene.rotation(i)),scene.center(a)-scene.center(b));
    if((ab(d.x)>.00001f)+(ab(d.y)>.00001f)+(ab(d.z)>.00001f)==2){
     add(a,b,4);add(b,a,4);
    }
   }
  }
  // An ideal revolute or ball joint allows the adjacent stock to swing
  // around its common pin. A bonded layer already transmits compression
  // through its bed. Restore contact as soon as the last joint tears.
  if(connections.typed)for(int k=0;k<connections.firstCut;k++){
   auto c=scene.joints[k];
   if(connections.brokenAt[k]>=0||(c.kind!=HINGE&&c.kind!=BALL_JOINT&&!surfaceJoint(c.kind)))continue;
   auto slot=[&](int a,int b)->unsigned short*{
    unsigned short* vacant=nullptr;
    for(auto& id:body[a].adjacent){
     if(id==b+1)return &id;
     if(!id&&!vacant)vacant=&id;
    }
    return vacant;
   };
   // Keep CPU/GPU collision filtering symmetric even at the slot limit.
   auto x=slot(c.a,c.b),y=slot(c.b,c.a);
   if(x&&y){*x=static_cast<unsigned short>(c.b+1);*y=static_cast<unsigned short>(c.a+1);}
  }
 }
 bool resetStage(bool retain){
  landings.count=0;memset(landings.seen,0,n*sizeof(bool));
  pendingShock=0;shockStart=0;crushWork=0;
  local.reset();for(auto& path:flights)path.reset();
  moving=tick=0;memset(fired,0,sizeof(fired));memset(damage,0,sizeof(damage));
  quiet.count=quiet.remaining=quiet.stable=0;memset(quiet.age,0,n*sizeof(int));quiet.risky=false;
  pieceCount=linksLost=0;awake=false;recheck=true;
  // A contact can span the whole diagonal of the largest body. Use the
  // same hash width for CPU, accelerator and the final projection pass.
  float width=0;

  for(int i=0;i<n;i++){V p=scene.center(i);body[i]={};
   body[i].radii=axis3(scene.halfSize(i));
   if(scene.member[i].profile())loadProfile(body[i],scene.paint(i).profile());
   // Scaled fixtures retain their map type, but need the variable-size
   // box collider, inertia and broad phase of a rectangular solid.
   body[i].form=scene.form[i]==BLOCK&&scene.diameter[i]?CUBOID:scene.form[i];
   if(scene.mitre[i].any())loadMitre(body[i],scene.paint(i));
   body[i].kg=scene.kg[i];
   if(body[i].form>=CUBOID||scene.diameter[i])width=maxv(width,2*boundingRadius(&body[i]));
   body[i].mu=scene.surface[i].friction;body[i].bounce=scene.surface[i].restitution;
   body[i].pinned=!scene.form[i]&&!scene.shifted(i)&&p.y<pitch&&scene.surface[i].bond>0;
   body[i].x=p.x;body[i].y=p.y;body[i].z=p.z;now[i]={p,scene.rotation(i)};orient(body[i],now[i].q);}
  float scale=width>0?1.f/(maxv(1.04f,width)+.026f):1.f;
  for(int i=0;i<n;i++)body[i].cellScale=scale;
  structure.build(scene,opt.strength,opt.realisticCubes!=0);
  rest.prepare(loads,scene,opt,now,structure.degree);
  // Let the entire stack load the elastic sections dynamically. A
  // pre-balanced stack would cancel the weight that causes deflection.
  if(opt.flex&&rest.enabled)for(int i=0;i<n;i++)if(scene.member[i].kind)rest.frame[rest.group[i]]=false;
  // Static bearing estimates cannot determine rotation at a hinge or
  // apportion dynamic demand among individual fasteners.
  if(rest.enabled)for(int k=0;k<scene.jointCount;k++){
   auto c=scene.joints[k];
   if(c.kind&&c.a>=0&&c.a<n&&c.b>=0&&c.b<n)
    rest.frame[rest.group[c.a]]=rest.frame[rest.group[c.b]]=false;
  }
  if(!connections.prepare(scene,now,loads,rest,opt.flex?&mesh:nullptr,opt.unitScale))return fail("Проверьте стыки и пределы нагрузок");
  if(opt.waves())connections.waveSetup(scene,opt.unitScale);
  if(!opt.nodes&&!trial&&(!fasteners.init(connections.firstCut,opt,n)||!fasteners.record(0,scene,connections)))
   return fail("Не удалось создать запись крепежа");
  refreshSeams();labelComponents();
  if(opt.nodes){
   Options settings=opt;if(scanning){settings.quality=0;settings.iterations=1;}
   lattice.init(scene,settings,structure.count,scanning,retain);
  }
  else{
   if(opt.slabChips())lattice.debris.init(scene,opt,false);else lattice.debris.log.reset(0);
   structure.preload.solve(structure.joints,structure.count,body,n,opt.gravity);
  }
  for(int k=0;k<structure.count;k++){
   auto& f=structure.joints[k];f.measure(f.direction(),opt.strength);
   if(f.demand>1||opt.realisticCubes)awake=true;
  }
  previous=heaviest();
  probe.reset(scene,connections);memset(lattice.debris.normalImpulse,0,n*sizeof(float));
  probe.supports(scene,loads,rest,opt.unitScale);
  if(rest.enabled)for(int i=0;i<n;i++)if(rest.active(i))
   lattice.debris.normalImpulse[i]=probe.staticRate[i]/opt.rate;
  if(!scanning&&!trial)probe.forces(scene,opt,structure,body,lattice,1.f/opt.rate,1,true);
  if(!scanning&&((opt.fine()&&!lattice.debris.save())||!cache.put(now,previous,opt.nodes?lattice.shape:nullptr,probe.sample)))return fail("Ошибка записи кэша");
  if(opt.local()&&!scanning&&!trial)local.snapshot(0,flights,lattice,structure);
  busy=true;
  return true;
 }
 void dropGuide(int id){
  if(!id||!pieces[id].active)return;
  pieces[id].active=pieces[id].hinged=false;
  for(int i=0;i<n;i++)if(body[i].part==id)body[i].part=0;
 }
 void release(int i,V v){
  wakeBodies();
  auto& a=body[i];dropGuide(a.part);
  structure.separate(i,scene);a.pinned=0;
  a.vx+=v.x;a.vy+=v.y;a.vz+=v.z;recheck=awake=true;
 }
 // Overturning is an external bearing condition, never a plane of
 // deleted welds. Only blocks on the pivot course follow the edge.
 void overturn(const int* ids,int count,const Balance& b){
  if(pieceCount>=n||count<2)return;
  int id=++pieceCount;
  Piece& piece=pieces[id];piece={};piece.active=piece.hinged=true;
  piece.massKg=b.mass.kg;piece.center=piece.home=b.mass.center();
  piece.pivot=b.pivot;piece.axis=b.axis;
  double spin=0;
  for(int k=0;k<count;k++){
   int i=ids[k];auto& a=body[i];a.pinned=0;
   released[i]=now[i];
   V radial=cross(piece.axis,pos(a)-piece.pivot);
   double inertia=blockSide*blockSide/6.;
   piece.inertiaKgM2+=scene.kg[i]*(inertia+dot(radial,radial));
   spin+=scene.kg[i]*(inertia*dot(vector3(a.omega),piece.axis)+dot(radial,vel(a)));
   if(structure.cell[i][1]==b.level)a.part=id;
  }
  piece.speed=maxv(0.f,float(spin/piece.inertiaKgM2));awake=true;
 }
 void supports(){
  labelComponents();
  memset(structure.seen,0,sizeof(structure.seen));
  bool changed=false;
  for(int i=0;i<n;i++)if(!body[i].live&&!structure.seen[i]){
   int feet=0,count=structure.collect(i,body,feet);
   if(!opt.gravity||count<2)continue;
   Balance b=structure.groundBalance(scene,body,count);
   if(!b.unstable())continue;
   // A yielding support cannot impose rigid rotation on its foundation.
   // First allow the overloaded welds to transfer or shed their load.
   bool yielding=false;
   for(int k=0;k<count&&!yielding;k++){
    int j=structure.queue[k];
    for(int id:structure.link[j])if(id>=0){
     const Joint& f=structure.joints[id];
     if(!f.broken&&f.damage>0&&f.demand>1){yielding=true;break;}
    }
   }
   if(!yielding&&-b.margin<b.mass.center().y){
    overturn(structure.queue,count,b);changed=true;
   }
  }
  if(changed)labelComponents();
  for(int k=0;k<structure.count;k++){
   auto& f=structure.joints[k];
   if(body[f.a].live)f.preload=f.preMoment={};
  }
  awake|=moving>0;
  recheck=false;
 }
 void impact(const Event& e,V center){
  wakeBodies();
  if(opt.nodes){
   EnergyBalance before={},after={};
   if(opt.adaptive())lattice.measure(before);
   lattice.debris.impulse(center,e.dir,e.radius,e.power,e.projectile!=0);
   for(int i=0;i<n;i++)lattice.kick(i,center,e.dir,e.radius,e.power,e.projectile!=0,body[i]);
   if(opt.adaptive()){
    lattice.measure(after);
    lattice.debris.energy.charge+=after.solid+after.chips-before.solid-before.chips;
   }
   return;
  }
  // Determine the incident impulse before cutting any joints. Results
  // must not depend on which end of an edge was enumerated first.
  if(opt.slabChips())lattice.debris.impulse(center,e.dir,e.radius,e.power,e.projectile!=0);
  float shock[MAX_N]={};V kick[MAX_N];
  auto surfacePoint=[](const Particle& a,V d){
   if(a.form==SPHERE)return d*(-minv(1.f,a.radii.x/maxv(len(d),1.e-6f)));
   return vector3(closestSolid(&a,axis3(d*(-1))));
  };
  for(int i=0;i<n;++i){
   if(body[i].pinned==2)continue;
   V d=pos(body[i])-center;
   if(body[i].form>=CUBOID||scene.diameter[i])d+=surfacePoint(body[i],d);
   float dist=len(d);
   if(dist>=e.radius)continue;
   float strength=e.power*(1-dist/e.radius)*(.84f+.32f*rnd(i+79));
   damage[i]+=strength;shock[i]=strength;
   V dir=unit(d);
   dir=dir*(e.projectile?.38f:1.f)+(e.projectile?e.dir*.80f:V{0,.32f,0});
   kick[i]=dir*(strength*(blockKg/scene.kg[i]));
  }
  // In SI mode apply the impulse to the bodies. The joint stresses
  // decide failure rather than a second, velocity-based deletion rule.
  if(!opt.realisticCubes)for(int k=0;k<structure.count;k++){
   auto& j=structure.joints[k];if(j.broken||(!shock[j.a]&&!shock[j.b]))continue;
   float bond=structure.cohesion(scene,j.a,j.b);
   auto hit=[&](int i){
    int degree=0;for(int link:structure.link[i])if(link>=0)degree++;
    return damage[i]>=opt.strength*(1.9f*scene.surface[i].hardness+.48f*degree*bond);
   };
   if(hit(j.a)||hit(j.b))structure.sever(k,scene);
  }
  for(int i=0;i<n;i++)if(shock[i]>0){
   auto& a=body[i];V impulse=kick[i];
   dropGuide(a.part);
   if(!opt.realisticCubes&&a.pinned&&structure.degree[i]<.0001f&&damage[i]>=opt.strength*1.9f*scene.surface[i].hardness)a.pinned=0;
   if(a.pinned)continue;
   // Work spent on crushing and cracking is unavailable for ejection.
   float fracture=opt.strength*scene.surface[i].hardness*3.0f;
   if(!(opt.realisticCubes&&scene.form[i]==BLOCK)&&!(opt.flex&&scene.member[i].kind))
    impulse=impulse*(1.f-.78f*minv(shock[i]/fracture,fracture/shock[i]));
   if(opt.slabChips())lattice.debris.cells[i].direct=len(impulse);
   if(opt.waves())excite(i,len(impulse));
   a.vx+=impulse.x;a.vy+=impulse.y;a.vz+=impulse.z;
   V d=pos(a)-center;
   float span=maxv(.001f,maxv(ab(d.x),maxv(ab(d.y),ab(d.z))));
   V point=d*(-a.radii.x/span);
   if(a.form>=CUBOID||scene.diameter[i]){
    point=surfacePoint(a,d);
    a.omega=plus3(a.omega,inverseTurn(&a,axis3(cross(point,impulse))));
   }else a.omega=axis3(vector3(a.omega)+cross(point,impulse)*Joint::invInertia);
  }
  awake=recheck=true;
 }
 void triggers(float t){
  for(int k=0;k<scene.count;k++){
   const Event& e=scene.events[k];if(fired[k]||e.projectile||t+.000001f<e.delay)continue;
   impact(e,e.p);fired[k]=true;
  }
 }
 BallHit sweepBall(V p,V displacement,float h,float r,const int* resolved=nullptr,int count=0){
  BallHit hit;
  if(displacement.y<0&&p.y+displacement.y<=r+.004f){
   float t=clamp((r+.004f-p.y)/displacement.y,0.f,1.f);
   hit={t,maxv(0.f,r+.004f-p.y),-1,-1,-1,{0,1,0},p+displacement*t-V{0,r,0}};
  }
  for(int i=0;i<n;i++){
   if((opt.nodes||opt.slabChips())&&lattice.debris.cells[i].retired)continue;
   V drift=vel(body[i])*h,center=now[i].p;
   BallSweep sweep{p,displacement-drift,drift,r,i,-1,-1,&hit};
   if(!opt.nodes){
    if(body[i].form==MITRE_FORM){
     if(sweep.near(center,boundingRadius(body+i))){
      V corners[8];mitreCorners(scene.paint(i),{center,now[i].q},corners);sweep.surface(corners,center);
     }
    }else if(body[i].sections){
     const auto& a=body[i];
     for(int k=0;k<a.sections;k++)
      sweep.box(center+rotate(now[i].q,vector3(a.centers[k])),now[i].q,vector3(a.sizes[k]));
    }else if(body[i].form==CUBOID)sweep.box(center,now[i].q,scene.halfSize(i));
    else sweep.solid(center,now[i].q,scene.form[i],scene.halfSize(i).x);
   }else if(lattice.shape[i].broken&NodeShape::rubble){
    for(int k=0;k<8;k++){
     constexpr float a=NodeLattice::chip;
     sweep.chip=k;sweep.translation=lattice.state[i].v[k]*h;sweep.travel=displacement-sweep.translation;
     sweep.box(lattice.shape[i].p[k],{0,0,0,1},{a,a,a});
    }
   }else if(sweep.near(center,1.3f))sweep.surface(lattice.shape[i].p,center);
  }
  if(opt.nodes||opt.slabChips())for(int j=0;j<lattice.debris.used;j++){
   auto& f=lattice.debris.parts[j];if(f.dead)continue;
   bool skip=false;
   for(int a=0;a<count;a++)if(resolved[a]==j){skip=true;break;}
   if(skip)continue;
   BallSweep sweep{p,displacement-f.v*h,f.v*h,r,f.owner,j,-1,&hit};
   if(!f.sides){sweep.box(f.pose.p,f.pose.q,f.half);continue;}
   if(!sweep.near(f.pose.p,f.radius))continue;
   V mid=f.pose.p,z=f.axis[2]*f.half.z;
   for(int a=0;a<f.sides;a++){
    V x=mid+f.corner(a),y=mid+f.corner((a+1)%f.sides);
    for(float side=-1;side<=1;side+=2){
     V dz=z*side;
     sweep.triangle(x+dz,y+dz,mid+dz,mid);
     sweep.edge(x+dz,y+dz);
     sweep.accept(sweep.crossing(p-(x+dz),sweep.travel),x+dz);
    }
    sweep.edge(x-z,x+z);sweep.triangle(x-z,x+z,y+z,mid);sweep.triangle(x-z,y-z,y+z,mid);
   }
  }
  return hit;
 }
 // Subdivision is committed only on an accepted interval. Replay birth,
 // death and lattice release all use its right endpoint.
 BallHit refine(BallHit hit){
  auto& d=lattice.debris;int i=hit.id,start=d.used;
  double before=0;V momentum={};
  if(hit.fragment<0){
   auto& cell=lattice.shape[i];auto& b=lattice.state[i];
   for(V v:b.v){momentum+=v*(scene.kg[i]/8);before+=scene.kg[i]*dot(v,v)/16.;}
   int broken=0;for(int k=0;k<28;k++)if(cell.broken&(1u<<k))broken++;
   d.retire(i,cell,b.v,1,0,true);
   lattice.releaseCell(i,structure,broken);
  }else{
   auto& f=d.parts[hit.fragment];before=f.kinetic();momentum=f.v*f.mass;
   d.cells[i].localCut=true;
   f.retireAt(d.substep);d.splitLayer(f,0,nullptr,0);
  }
  // Descend only into the child at the actual contact. The other
  // seven retain their mass, velocity and colliders in the shard world.
  double after=0;float best=1.e30f;V point=hit.point;
  for(int j=start;j<d.used;j++){
   auto& f=d.parts[j];momentum=momentum-f.v*f.mass;after+=f.kinetic();
   V delta=point-f.pose.p,q=f.pose.p;
   float h[]={f.half.x,f.half.y,f.half.z};
   for(int a=0;a<3;a++)q+=f.axis[a]*clamp(dot(delta,f.axis[a]),-h[a],h[a]);
   float r=dot(q-point,q-point);
   if(r<best){best=r;hit.fragment=j;hit.point=q;}
  }
  double loss=maxv(0.,before-after);
  d.energy.deform+=loss;
  local.check(momentum,before-after-loss,opt.unitScale);
  auto h=d.parts[start].half;
  float mm=2000*maxv(h.x,maxv(h.y,h.z))*opt.unitScale;
  if(!local.cuts||mm<local.smallest)local.smallest=mm;
  ++local.cuts;
  return hit;
 }
 // Read-only sweeps choose the time step before any child or event
 // exists. Rolling back velocities alone cannot undo a split.
 bool incoming(double begin,double end){
  for(int k=0;k<scene.count;k++){
   auto& e=scene.events[k];if(!e.projectile||end<e.delay)continue;
   auto& path=flights[k];
   auto key=path.count?path.keys[path.count-1]:launch(e);
   if(key.resting)continue;
   auto a=key.at(maxv(begin,double(e.delay)),opt),b=key.at(end,opt);
   if(sweepBall(a.p,b.p-a.p,float(end-a.time),e.ballRadius()).fraction<=1)return true;
  }
  return false;
 }
 // Resolve the impulse at the actual patch. The ball loses exactly the
 // momentum applied to the support, loose body, fragment or nodal face.
 void ballResponse(const Event& e,FlightPoint& ball,BallHit& hit,bool child=false){
  V nrm=hit.normal;int id=hit.id;
  if(id>=0&&!opt.nodes){if(sleeping())wakeBodies();else wakeIsland(id);}
  Surface mat=id<0?palette[0].paint.surface:scene.surface[id];
  float inv=0;V at={},arm={};float weight[8]={};
  auto& shards=lattice.debris;
  if(hit.fragment>=0){
   auto& f=shards.parts[hit.fragment];arm=hit.point-f.pose.p;
   inv=f.mobility(arm,nrm);at=f.v+cross(f.spin,arm);
  }else if(id>=0&&opt.nodes){
   auto& cell=lattice.shape[id];auto& b=lattice.state[id];float sum=0;
   // A narrow hit loads the nearest vertices. A broad hit distributes
   // force across the face. The squared weights give point mobility.
   float patch=.13f+e.ballRadius()*.5f;
   for(int a=0;a<8;a++){
    V d=cell.p[a]-hit.point;
    float w=1/(dot(d,d)+patch*patch);
    weight[a]=hit.chip>=0?float(a==hit.chip):w*w*clamp(1+dot(d,nrm)/(.54f+patch),0.f,1.f);
    sum+=weight[a];
   }
   for(int a=0;a<8;a++){
    weight[a]/=maxv(sum,1.e-9f);at+=b.v[a]*weight[a];
    inv+=weight[a]*weight[a]*b.inv[a];
   }
  }else if(id>=0){
   auto& a=body[id];arm=hit.point-pos(a);
   at=vel(a)+cross(vector3(a.omega),arm);
   V torque=cross(arm,nrm);
   inv=a.pinned?0:(1.f+(a.form?spinMass(&a,axis3(torque)):dot(torque,torque)*Joint::invInertia))/a.kg;
  }
  V relative=ball.v-at;float approach=-dot(relative,nrm);
  if(!child){
   ball.p=hit.point+nrm*(e.ballRadius()+.00015f);
   if((opt.local()||opt.slabChips())&&hit.fragment>=0&&hit.depth>0){
    // Position correction is shared by inverse mass. A speck of debris
    // must not rewind the entire trajectory of a massive ball.
    auto& f=shards.parts[hit.fragment];
    V push=nrm*(hit.depth*e.mass/(e.mass+f.mass));
    ball.p=ball.p-push;f.pose.p=f.pose.p-push;
   }
  }
  if(approach<=0)return;
  if(e.material||e.ball.contact){
   auto ballSurface=e.material?palette[e.material-1].paint.surface:Surface{0,0,1,e.ball.friction,e.ball.restitution};
   mat.restitution=.5f*(mat.restitution+ballSurface.restitution);
   mat.friction=root(mat.friction*ballSurface.friction);
  }
  float bounce=approach*opt.unitScale<.65f?0:clamp(opt.restitution*mat.restitution/.24f,0.f,.92f);
  float mobility=1/e.mass+inv,j=approach*(1+bounce)/mobility;
  V tangent=relative+nrm*approach;
  V impulse=nrm*j-tangent*minv(1/mobility,opt.friction*mat.friction*j/maxv(1.e-6f,len(tangent)));
  if(opt.slabChips()&&id>=0&&hit.fragment<0&&sheet(id)){
   auto& c=shards.cells[id];V span=scene.span[id];
   float thickness=minv(span.x,minv(span.y,span.z));
   float t=thickness*opt.unitScale,r=e.ballRadius()*opt.unitScale;
   V local=rotate(unturn(now[id].q),arm);
   float edge=1.e6f;
   for(int k=1;k<=3;k++)if(component(span,k)>thickness)
    edge=minv(edge,.5f*component(span,k)-ab(component(local,k)));
   float strength=materialLaw(mat).tension/40.e6f*opt.strength;
   // Effective initiation work in joules. Surface compression raises
   // the face threshold. Close to a free edge less bending is needed.
   float limit=8.f*strength*strength*(t/.01f)*(t/.01f)*(.72f+minv(2.f,r/.14f))
              *(.42f+.58f*clamp(edge/(e.ballRadius()+thickness),0.f,1.f));
   float work=.5f*approach*approach*opt.unitScale*opt.unitScale/mobility;
   float load=root(work/maxv(1.e-6f,limit));
   if(load>c.glassLoad){c.contact=arm;c.normal=nrm*(-1);c.glassLoad=load;c.patch=e.ballRadius();}
   if(load>=1&&shards.room(8)){
    // Only the loaded patch initially follows the ball. Bound the
    // impulse by the sticking impulse of the intact body.
    float radius=e.ballRadius()+.72f*thickness;
    float fraction=clamp(3.14159265f*radius*radius*thickness/(span.x*span.y*span.z),.012f,1.f);
    j=approach/(mobility+(1/fraction-1)/body[id].kg);
    impulse=nrm*j;
   }
  }else if(opt.waves()&&id>=0&&hit.fragment<0){
   crush(e,id,arm,relative,nrm,approach,mobility,opt.friction*mat.friction,j,impulse);
   if(pendingShock)shockStart=maxv(shockStart,ball.time);
  }
  bool spatial=opt.local()&&!scanning&&id>=0;
  LocalWork layer={};
  if(spatial){
   layer.evaluate(shards,hit,approach,mobility,opt.unitScale);
   if(layer.cut){
    // Solve J*u - J^2*(1/m + K)/2 = work, using the smaller root.
    j=2*layer.cost/(approach+root(maxv(0.f,approach*approach-2*mobility*layer.cost)));
    impulse=nrm*j;
   }else if(layer.plastic>0){
    j=approach*(1+bounce*(1-layer.plastic))/mobility;
    impulse=nrm*j-tangent*minv(1/mobility,opt.friction*mat.friction*j/maxv(1.e-6f,len(tangent)));
   }
  }
  if((spatial||opt.slabChips())&&!layer.cut&&hit.fragment>=0){
   // A tangential impulse on a corner changes normal speed through
   // rotation. Keep the requested separation speed after friction.
   auto& f=shards.parts[hit.fragment];V slide=impulse-nrm*j;
   float coupling=dot(cross(arm,nrm),f.invI(cross(arm,slide)))/mobility;
   float mu=opt.friction*mat.friction;
   float divisor=len(slide)+mu*coupling;
   float scale=divisor>0?minv(1.f,mu*j/divisor):1.f;
   j-=coupling*scale;impulse=nrm*j+slide*scale;
  }
  V oldVelocity=ball.v,oldTarget={};double before=0,work=0;
  if(spatial){
   if(hit.fragment>=0){
    auto& f=shards.parts[hit.fragment];before=f.kinetic();oldTarget=f.v;
   }else for(V v:lattice.state[id].v){before+=scene.kg[id]*dot(v,v)/16.;oldTarget+=v*.125f;}
  }
  if(opt.adaptive()||(opt.slabChips()&&hit.fragment>=0)){
   // With anisotropic inertia, a tangential impulse using normal
   // mobility can overshoot. Bound its work before applying either side.
   double linear=dot(relative,impulse),quadratic=.5*mobility*dot(impulse,impulse);
   if(hit.fragment>=0){
    auto& f=shards.parts[hit.fragment];V torque=cross(arm,impulse);
    quadratic=.5*((1/e.mass+1/f.mass)*dot(impulse,impulse)+dot(torque,f.invI(torque)));
   }
   if((spatial||opt.slabChips())&&linear+quadratic>0&&quadratic>0){
    float factor=clamp(float(-linear/quadratic)*.99f,0.f,1.f);
    j*=factor;impulse=impulse*factor;linear*=factor;quadratic*=factor*factor;
   }
   work=linear+quadratic;
   if(spatial){
    auto& cell=shards.cells[id];auto& ledger=shards.energy;
    float& damage=hit.fragment<0?cell.compaction:shards.parts[hit.fragment].compaction;
    double irreversible=maxv(0.,-work)*(layer.cut?1.f:layer.plastic);
    if(!layer.cut)damage=minv(.98f,damage+float(irreversible/maxv(layer.strength,1.e-12f)));
    double surface=layer.cut?irreversible*(.33-.22*layer.flow):0;
    double deform=(irreversible-surface)*(.18+.64*layer.flow);
    ledger.surfaces+=surface;ledger.deform+=deform;ledger.crush+=irreversible-surface-deform;
    ledger.contacts+=-work-irreversible;
   }else shards.energy.contacts-=work;
  }
  if(opt.slabChips()&&id>=0&&hit.fragment<0&&(scene.member[id].kind==SLAB||sheet(id))){
   auto& c=shards.cells[id];auto& a=body[id];
   V torque=cross(arm,impulse);
   float loss=-dot(relative,impulse)-.5f*((1/e.mass+1/a.kg)*dot(impulse,impulse)
              +dot(torque,Connections::Tensor::of(a).solve(torque)));
   c.compaction+=maxv(0.f,loss);c.direct=maxv(c.direct,j/a.kg);
  }
  ball.normalImpulse+=maxv(0.f,j);ball.target=id;
  ball.v+=impulse*(1/e.mass);
  if(id<0){
   if(ball.v.y<.09f&&len(ball.v)<.19f){ball.v={};ball.resting=true;}
   return;
  }
  if(hit.fragment>=0){
   auto& f=shards.parts[hit.fragment];
   f.kick(arm,impulse*(-1));f.peak=maxv(f.peak,j/f.mass);
  }else if(opt.nodes){
   auto& b=lattice.state[id];
   for(int k=0;k<8;k++)b.v[k]+=impulse*(-weight[k]*b.inv[k]);
   float speed=j/scene.kg[id];
   shards.observe(id,speed,len(tangent));
   // Measure the impulse before XPBD projects it onto supports and
   // caps node travel. L0 chips are already detached, not intact cells.
   if(hit.chip<0)shards.cells[id].direct=maxv(shards.cells[id].direct,speed);
  }else{
   auto& a=body[id];
   float speed=j/a.kg;
   if(!opt.realisticCubes&&speed>opt.strength*(2*mat.hardness+structure.degree[id]*.55f))release(id,{});
   if(!a.pinned){
    V dv=impulse*(-1/a.kg);a.vx+=dv.x;a.vy+=dv.y;a.vz+=dv.z;
    a.omega=axis3(vector3(a.omega)+(a.form?vector3(inverseTurn(&a,axis3(cross(arm,dv)))):cross(arm,dv)*Joint::invInertia));
   }
   awake=true;
  }
  if(spatial){
   V dp=(ball.v-oldVelocity)*e.mass;
   double after=0;
   if(hit.fragment>=0){
    auto& f=shards.parts[hit.fragment];after=f.kinetic();dp+=(f.v-oldTarget)*f.mass;
   }else{
    auto& b=lattice.state[id];
    for(int k=0;k<8;k++){
     after+=scene.kg[id]*dot(b.v[k],b.v[k])/16.;
     dp+=(b.v[k]-oldTarget)*(scene.kg[id]/8);
     if(!b.inv[k])dp=dp-impulse*weight[k]; // reaction of fixed corners
    }
   }
   double change=.5*e.mass*dot(ball.v-oldVelocity,ball.v+oldVelocity);
   local.check(dp,after-before+change-work,opt.unitScale);
   if(layer.cut){
    hit=refine(hit);
    ballResponse(e,ball,hit,true);
    return;
   }
  }
  if(opt.nodes&&approach>1.f)shards.event(id,hit.point,nrm,approach*.04f,mat.kind==3?SPARK:STRIKE);
 }
 bool energyReady; // only valid within one step
 bool fly(int slice,int slices,int frequency,FlightTrial* journal=nullptr){
  double beginTime=(double(tick)+double(slice)/slices)/frequency;
  double endTime=(double(tick)+double(slice+1)/slices)/frequency;
  for(int k=0;k<scene.count;k++){
   auto& e=scene.events[k];if(!e.projectile||endTime<e.delay)continue;
   auto& track=flights[k];
   if(!track.count){if(!track.record(launch(e)))return false;fired[k]=true;}
   double time=maxv(beginTime,double(e.delay));
   constexpr int manifold=48;
   int resolved[manifold],contacts=0;
   int attempts=(opt.local()||opt.slabChips())&&!scanning?manifold:FlightTrial::attempts;
   for(int retry=0;retry<attempts&&time<endTime;retry++){
    FlightPoint key=track.keys[track.count-1];if(key.resting)break;
    auto a=key.at(time,opt),b=key.at(endTime,opt);
    auto hit=sweepBall(a.p,b.p-a.p,float(endTime-time),e.ballRadius(),resolved,contacts);
    if(hit.fraction>1)break;
    time+=(endTime-time)*hit.fraction;
    auto point=key.at(time,opt);
    if(journal)journal->touch(lattice,hit,point.v);
    if(opt.local()&&!scanning)local.contact(point,k,track,hit,scene,opt.unitScale);
    if(!opt.nodes&&!trial&&hit.id>=0&&track.first<0){
     auto* contact=cache.addImpact(time);
     if(!contact)return false;
     memcpy(contact->poses,now,n*sizeof(Pose));
     contact->mass=heaviest();
     // A recording boundary may precede the impulse within this tick.
     if(!energyReady&&time>double(cache.frames)/opt.rate){
      probe.energyAt(scene,opt,body,lattice);energyReady=true;
     }
    }
    ballResponse(e,point,hit);
    // Remaining flight into the contact plane is not free space.
    // Wait for the lattice/rigid solver to move the obstruction. The
    // retry limit must never mean "integrate the rest without CCD".
    // A separating *relative* speed already clears a moving chip.
    // Continue sweeping the remaining interval for the next obstacle.
    float closing=dot(point.v,hit.normal);
    if((opt.local()||opt.slabChips())&&hit.fragment>=0){
     auto& f=lattice.debris.parts[hit.fragment];
     // Resolve a dynamic pair once in this forward sweep. The other
     // children, further layers and all subsequent steps remain active.
     V patch=f.v+cross(f.spin,hit.point-f.pose.p);
     closing-=dot(patch,hit.normal);
     if(closing<=.001f&&closing>=-.001f)closing=0;
     if(closing>=0)resolved[contacts++]=hit.fragment;
    }
    bool hold=retry+1==attempts||closing<-.00001f;
    if(hold)point.resume=endTime;
    if(hit.id>=0&&track.first<0)track.contact=hit.point;
    if(!track.record(point,hit.id<0))return false;
    if(hold||point.resting)break;
   }
  }
  return true;
 }
 void solveJoints(float h){
  auto& v=structure.velocity;
  for(int i=0;i<n;++i)v[i]={vel(body[i]),vector3(body[i].omega)};
  int count=structure.count;auto& joints=structure.joints;
  for(int k=0;k<count;k++){
   Joint& j=joints[k];if(j.broken||resting(j.a))continue;
   structure.solver[k].prepare(j,v,now,body,h);
  }
  int passes=opt.cubePasses();
  for(int pass=0;pass<passes;pass++)for(int t=0;t<count;t++){
   int k=(pass&1)?count-1-t:t;
   if(!joints[k].broken&&!resting(joints[k].a))structure.solver[k].iterate(joints[k],v);
  }
  for(int k=0;k<count;k++){
   Joint& j=joints[k];if(j.broken||resting(j.a))continue;
   j.force=j.force*(1.f/h);j.moment=j.moment*(1.f/h);
   j.measure(structure.solver[k].normal,opt.strength,now[j.a].q,h);
   if(opt.realisticCubes)j.damage=accumulateDamage(j.damage,j.demand,h);
   else if(j.demand>1)j.damage+=h*3.f*(j.demand-1);
   if(j.damage>=1){
    structure.sever(k,scene);linksLost++;recheck=true;
    if(body[j.a].part&&body[j.a].part==body[j.b].part)dropGuide(body[j.a].part);
   }
  }
  for(int i=0;i<n;i++)if(!body[i].pinned&&!body[i].part){
   auto& a=body[i];a.vx=v[i].x.x;a.vy=v[i].x.y;a.vz=v[i].x.z;
   a.omega=axis3(v[i].r);
  }
 }
 bool integrate(float h,int passes,int slice=0){
  if(opt.waves()&&scene.jointCount&&pendingShock){
   for(int i=0;i<n;i++)connections.arrival[i]=connections.source[i]?0.f:1.e30f;
   memset(connections.source,0,n*sizeof(bool));
   connections.elapsed=0;connections.transient=true;
   auto log=scanning||trial?nullptr:&lattice.debris.log;
   double end=(tick+(slice+1.)/opt.slices())/(opt.hz*opt.sub);
   double start=minv(end,maxv(end-h,shockStart));
   float duration=float(end-start);
   int steps=clamp(-fl(-duration/maxv(.00008f,connections.transit)),1,32);
   for(int t=0;duration>1.e-7f&&t<steps;t++){
    connections.elapsed=duration*(t+1)/steps;
    double time=start+(end-start)*(t+1)/steps;
    int failed=connections.solve(scene,opt,now,body,rest,structure.velocity,duration/steps,time,log);
    connections.advanceWave(scene);
    if(failed){linksLost+=failed;refreshSeams();labelComponents();}
   }
   connections.transient=false;connections.front=true;
   pendingShock=0;shockStart=0;
  }
  if(opt.waves())for(int i=0;i<n;i++)
   connections.correction[i]=connections.correction[i]*(.018f/(.018f+h));
  wakeContacts();
  // Temporary fixed marker, never persisted or used in the support graph.
  if(quiet.count)for(int i=0;i<n;i++)if(resting(i)&&!body[i].pinned)body[i].pinned=3;
  rest.update(body,n);
  float damp=1.f/(1+opt.airDrag()*h);
  for(int j=1;j<=pieceCount;j++)if(pieces[j].active){
   pieces[j].advance(h,opt.gravity,damp);
   if(!pieces[j].hinged)dropGuide(j);
  }
  for(int i=0;i<n;i++){
   auto& a=body[i];
   bool balanced=rest.active(i);
   if(balanced)lattice.debris.normalImpulse[i]+=probe.staticRate[i]*h;
   if(a.pinned)continue;
   a.hit=a.strike=0;a.struck=-1;
   if(a.part){
    auto& p=pieces[a.part];V r=rotate(p.rotation,released[i].p-p.home);
    V v=p.velocity+cross(p.axis*p.speed,r);
    a.vx=v.x;a.vy=v.y;a.vz=v.z;a.omega=axis3(p.axis*p.speed);
   }else{
    // A resting contact already carries its own weight and the reaction
    // from above. Apply only the residual, without counting gravity twice.
    float down=balanced?rest.residual[i]:opt.gravity;
    a.vx*=damp;a.vy=(a.vy-down*h)*damp;a.vz*=damp;
    a.omega=mul3(a.omega,damp);
   }
  }
  solveJoints(h);
  // Let the elastic solve see the bearing reactions to gravity in
  // this very substep. Otherwise rigid fasteners can receive a spurious
  // first-frame bending shock before the support under them reacts.
  bool coupled=opt.flex&&scene.jointCount;
  bool rectangular=false;
  for(int i=0;i<n;i++){
   body[i].normalImpulse=0;
   rectangular|=body[i].form==CUBOID||body[i].form==MITRE_FORM;
  }
  if(rectangular)bearings.beginSample(n,linksLost>0);
  if(rectangular&&coupled){
   hash(body);
   bearings.solve(body,n,grid,h,opt.friction);
   // Gravity and the subsequent joint response share one substep.
   // Preserve the first pass, which carries the column's own weight.
   memcpy(bearings.preload,bearings.intensity,n*sizeof(float));
   bearings.beginSample(n,linksLost>0);
  }
  if(scene.jointCount){
   double time=(tick+(slice+1.)/opt.slices())/(opt.hz*opt.sub);
   int failed=connections.solve(scene,opt,now,body,rest,structure.velocity,h,time,
                                scanning||trial?nullptr:&lattice.debris.log);
   connections.front=false;
   if(!scanning&&!trial)probe.transmitted(scene,connections,body);
   if(failed){linksLost+=failed;refreshSeams();labelComponents();}
  }
  if(rectangular){
   if(!coupled)hash(body);
   // Apply residual reactions to the same poses. The joint solve may
   // release faces, but never changes the spatial hash until integration.
   bearings.solve(body,n,grid,h,opt.friction,coupled?owner:nullptr);
  }
  for(int i=0;i<n;i++){
   auto& a=body[i];if(a.pinned)continue;
   if(a.part){
    auto& p=pieces[a.part];V center=p.center+rotate(p.rotation,released[i].p-p.home);
    a.x=center.x;a.y=center.y;a.z=center.z;
    now[i].q=compose(p.rotation,released[i].q);
   }else{
    a.x+=a.vx*h;a.y+=a.vy*h;a.z+=a.vz*h;
    V u=vector3(a.omega)*(.5f*h);Q q=now[i].q;
    V v={q.x,q.y,q.z},r=v+u*q.w+cross(u,v);
    now[i].q=normalized({r.x,r.y,r.z,q.w-dot(u,v)});
   }
   orient(a,now[i].q);
  }
  // Bearing impulses have already been grouped by contacting face.
  // The collision passes below accumulate only the residual impacts.
  if(rectangular)for(int i=0;i<n;i++)body[i].normalImpulse=0;
  wakeContacts();
  Particle *a=body,*b=tmp;
  for(int pass=0;pass<passes;pass++){
   hash(a);
   if(!compute.run({a,b,grid,n,opt.restitution,opt.friction,h/passes}))return false;
   if(opt.waves()||(rectangular&&linksLost>0))guardContacts(a,b);
   Particle* t=a;a=b;b=t;
  }
  if(a!=body)memcpy(body,a,n*sizeof(Particle));
  for(int i=0;i<n;i++){
   auto& p=body[i];now[i].p=pos(p);
   if(p.pinned==3)p.pinned=0;
   if(resting(i))continue;
   if(!trial&&p.hit*opt.unitScale>1.8f&&p.normalImpulse>0&&!landings.seen[i]&&landings.count<Landings::limit){
    Axis arm;
    if(p.y<=floorReach(&p,&arm)+.005f){
     landings.seen[i]=true;
     double t=(tick+(slice+1.)/opt.slices())/(opt.hz*opt.sub);
     landings.items[landings.count++]={t,{p.x+arm.x,.004f,p.z+arm.z},minv(.5f,p.hit*opt.unitScale*.044f),i};
    }
   }
   lattice.debris.normalImpulse[i]+=probe.contact(scene,i,p,opt.unitScale,p.normalImpulse,
                                               rectangular?bearings.intensity[i]+(coupled?bearings.preload[i]:0):0);
   // A pinned support does not run its own Jacobi solve.
   if(p.struck>=0&&body[p.struck].pinned)
    lattice.debris.normalImpulse[p.struck]+=p.strike*p.kg;
   if(p.part&&p.hit>8.f&&p.struck<0)dropGuide(p.part);
  }
  return true;
 }
 // Split positional correction for crowded contacts. Reuse separating
 // planes within each sweep (orientations are fixed), refreshing candidates
 // after displacements. The device pass already handled restitution.
 struct Plane {int a,b;V normal;float extent,share,shift;};
 Plane contacts[16*MAX_N];
 void projectContacts(){
  for(int i=0;i<n;i++)quiet.parent[i]=owner[i];
  for(int sweep=0;sweep<6;sweep++){
   hash(body);int count=0;float worst=0;
   for(int i=0;i<n;i++){
    auto& a=body[i];if(a.pinned==2)continue;int ix=bodyCell(a.x,&a),iy=bodyCell(a.y,&a),iz=bodyCell(a.z,&a);
    for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++){
     for(int j=grid[bucket(x,y,z)];j>i;j=grid[BUCKETS+j]){
      auto& b=body[j];if((a.pinned&&b.pinned)||sameSeam(&a,j))continue;
      V d=pos(a)-pos(b);if(!candidate(&a,&b,axis3(d)))continue;
      if(bodyCell(b.x,&b)!=x||bodyCell(b.y,&b)!=y||bodyCell(b.z,&b)!=z)continue;
      Axis normal;float depth;
      if(!solidContact(&a,&b,axis3(d),&normal,&depth,.025f))continue;
      quiet.join(i,j);
      if(resting(i)&&resting(j))continue;
      if(resting(i))wakeIsland(i);
      if(resting(j))wakeIsland(j);
      worst=maxv(worst,depth);
      float share=a.pinned?0:b.pinned?1:b.kg/(a.kg+b.kg);
      V v=vector3(normal);
      if(count<16*MAX_N)contacts[count++]={i,j,v,dot(v,d)+depth,share,0};
     }
    }
   }
   if(worst<.00065f)break;
   for(int pass=0;pass<32;pass++){
    float residual=0;
    for(int k=0;k<count;k++){
     Plane& c=contacts[k];auto& a=body[c.a];auto& b=body[c.b];
     float depth=c.extent-dot(c.normal,pos(a)-pos(b));
     if(depth<=0&&c.shift==0)continue;
     // Project the accumulated separation onto the unilateral constraint.
     // Revisit previous displacements so an isolated pair never overshoots.
     float delta=maxv(-c.shift,depth*(pass<28?1.5f:1.f));
     c.shift+=delta;residual=maxv(residual,ab(delta));
     V move=c.normal*delta;
     a.x+=move.x*c.share;a.y+=move.y*c.share;a.z+=move.z*c.share;
     b.x-=move.x*(1-c.share);b.y-=move.y*(1-c.share);b.z-=move.z*(1-c.share);
    }
    for(int i=0;i<n;i++)if(!body[i].pinned&&!resting(i)){
     Axis point;
     body[i].y=maxv(body[i].y,floorReach(&body[i],&point)+.004f);
    }
    if(residual<.00005f)break;
   }
  }
  for(int i=0;i<n;i++){
   if(opt.waves())connections.correction[i]+=pos(body[i])-now[i].p;
   now[i].p=pos(body[i]);
  }
 }
 // One interval on the integer replay clock. A rejected trial cannot
 // duplicate shots, audio, damage, charge events or energy accounting.
 int adaptiveFlight(int offset,int span,int ticks,int frequency,int sampleOffset=0){
  auto& d=lattice.debris;
  int units=span;
  float required=lattice.requiredHz();
  while(units>1&&(offset%units||required>frequency*(ticks/units)))units/=2;
  if(opt.local()&&!scanning){
   double begin=(tick+double(offset)/ticks)/frequency;
   while(units>1&&incoming(begin,begin+double(units)/(frequency*ticks))){
    d.energy.retries++;units/=2;
   }
   int slices=ticks/units,rate=frequency*slices;
   lattice.setRate(rate);
   // A non-aligned snapshot sees the last accepted topology. Do not
   // expose the next interval's fracture work before its release.
   if(sampleOffset>0&&sampleOffset<units*opt.rate)
    local.snapshot(double(cache.frames)/opt.rate,flights,lattice,structure);
   d.substep+=units;d.time=float(d.substep)/opt.clockHz();
   bool ok=fly(offset/units,slices,frequency);
   d.substep-=units;d.time=float(d.substep)/opt.clockHz();
   if(!ok)return 0;
   d.energy.steps++;d.energy.peakHz=maxv(d.energy.peakHz,rate);
   return units;
  }
  for(;;){
   int slices=ticks/units,rate=frequency*slices;
   FlightTrial journal;
   if(units>1)journal.begin(flights,fired,scene.count,d);
   if(!fly(offset/units,slices,frequency,units>1?&journal:nullptr))return 0;
   if(units>1&&(journal.rate>rate||(journal.count&&lattice.requiredHz()>rate))){
    journal.restore(flights,fired,scene.count,lattice);
    d.energy.retries++;units/=2;continue;
   }
   lattice.setRate(rate);
   d.energy.steps++;d.energy.peakHz=maxv(d.energy.peakHz,rate);
   return units;
  }
 }
 void finishEnergy(){
  auto& e=lattice.debris.energy;
  e.gravity=-lattice.measure(e);
  for(int i=0;i<n;i++){
   e.gravity+=double(scene.kg[i])*opt.gravity*scene.home[i].y;
   e.elastic+=lattice.strainEnergy(i);
  }
  for(int k=0;k<structure.count;k++){
   auto& edge=structure.joints[k];if(edge.broken)continue;
   e.elastic+=lattice.seamEnergy(structure,k);
  }
  for(int i=0;i<scene.count;i++){
   auto& f=flights[i];if(!f.count)continue;
   auto start=f.keys[0],end=f.sample(opt.duration,opt);
   double m=scene.events[i].mass;
   e.launch+=.5*m*dot(start.v,start.v);
   e.balls+=.5*m*dot(end.v,end.v);
   e.gravity+=m*opt.gravity*(start.p.y-end.p.y);
   if(opt.airDrag()>0)for(int k=0;k<f.count;k++){
    auto a=f.keys[k],b=a.at(k+1<f.count?f.keys[k+1].time:opt.duration,opt);
    e.air+=m*(.5*(dot(a.v,a.v)-dot(b.v,b.v))+opt.gravity*(a.p.y-b.p.y));
   }
  }
 }
 bool step(){
  int frequency=opt.hz*opt.sub;float dt=1.f/frequency;
  bool save=!trial&&!scanning&&(tick+1)*opt.rate>=cache.frames*frequency;
  energyReady=false;
  if(save)memcpy(last,now,n*sizeof(Pose));
  memset(lattice.debris.normalImpulse,0,n*sizeof(float));
  // Align the variable population and the source lattice to the same clock.
  int heldSlices=0;
  triggers(float(tick)/frequency);
  if(opt.nodes){
   int before=structure.broken;
   int span=lattice.options.refinement();
   int ticks=lattice.options.slices()*span;
   int sampleTime=save?(cache.frames*frequency-tick*opt.rate)*ticks:0;
   for(int s=0;s<ticks;){
    int units=1,prior=0;
    int offset=sampleTime-s*opt.rate;
    bool preserve=opt.local()&&offset>0&&offset<span*opt.rate;
    if(preserve){
     memcpy(lattice.previous,lattice.shape,n*sizeof(NodeShape));
     prior=lattice.debris.capture();
    }
    if(opt.adaptive()){
     units=adaptiveFlight(s,span,ticks,frequency,offset);
     if(local.invalid)return fail("Ошибка баланса при контакте");
     if(!units)return flightFailure();
    }
    else if(!fly(s,ticks,frequency))return flightFailure();
    int interval=units*opt.rate;
    bool record=offset>0&&offset<=interval;
    if(record&&offset<interval&&!preserve){
     memcpy(lattice.previous,lattice.shape,n*sizeof(NodeShape));
     if(opt.fine())prior=lattice.debris.capture();
    }
    if(!lattice.advance(structure,compute.cpu,body,now,units))return fail("Нестабильный шаг. Увеличьте точность");
    if(!scanning&&!trial)for(int i=0;i<n;i++){
     if((lattice.shape[i].broken&NodeShape::rubble)&&cache.release[i].time<0)
      cache.release[i]={double(lattice.debris.substep)/(frequency*ticks),lattice.shape[i]};
    }
    if(record){
     if(opt.local()&&offset==interval)local.snapshot(double(cache.frames)/opt.rate,flights,lattice,structure);
     float fraction=float(offset)/interval;
     for(int i=0;i<n;i++)lattice.snap[i]=offset==interval?lattice.shape[i]:interpolate(lattice.previous[i],lattice.shape[i],fraction);
     if(opt.fine()&&!lattice.debris.save(prior,fraction))return fail("Ошибка записи осколков. Проверьте диск");
    }
    s+=units;
   }
   linksLost+=structure.broken-before;labelComponents();
  }else{
   if(recheck||sleepDisabled)wakeBodies();
   memset(quiet.blocked,0,n*sizeof(bool));
   if(quiet.count&&!sleeping())for(int i=0;i<n;i++){
    if(resting(i)&&quiet.age[i]==-1)wakeIsland(i);
    else if(resting(i))++quiet.age[i];
   }
   for(int i=0;i<n;i++)quiet.held[i]=resting(i)&&!sleeping();
   // Periodically re-solve even a quiet structure, retaining its original
   // reference poses so that creep across audits also invalidates rest.
   if(quiet.remaining==1)wakeBodies(true);
   else if(sleeping())--quiet.remaining;
   if(recheck)supports();
   int slices=opt.slices(),before=linksLost;
   // The recording rate need not divide the physics rate. Sample before
   // any later failure in this tick. Sleeping bodies retain their load.
   int stamp=save&&fasteners.count?((cache.frames*frequency-tick*opt.rate)*slices)/opt.rate:-1;
   int sampleStep=save&&opt.slabChips()?((cache.frames*frequency-tick*opt.rate)*slices)/opt.rate:-1;
   float fraction=sampleStep<0?0:float((cache.frames*frequency-tick*opt.rate)*slices%opt.rate)/opt.rate;
   int prior=0;
   for(int s=0;s<slices;s++){
    if(s==sampleStep)prior=lattice.debris.capture();
    if(s==stamp&&!fasteners.record(cache.frames,scene,connections))return fail("Ошибка записи крепежа");
    if(!fly(s,slices,frequency))return flightFailure();
    if(sleeping()){++heldSlices;continue;}
    if(!awake)continue;
    if(!integrate(dt/slices,s+1==slices?opt.iterations:1,s))
     return fail("Ошибка вычислителя. Расчёт прерван");
    if(opt.slabChips()&&!slabStep(dt/slices,tick*slices+s+1))return fail("Ошибка расчёта осколков");
    if(!sleepDisabled&&s+1<slices)watchPeaks();
    if(linksLost!=before&&quiet.count)wakeBodies();
    if(recheck)supports();
   }
   if(sampleStep>=0&&!lattice.debris.save(prior,sampleStep==slices?1.f:fraction))
    return fail("Ошибка записи осколков. Проверьте диск");
   if(stamp==slices&&!fasteners.record(cache.frames,scene,connections))return fail("Ошибка записи крепежа");
   if(awake&&!sleeping())projectContacts();
   for(int i=0;i<n;i++)quiet.held[i]&=resting(i);
   observeRest(frequency,linksLost!=before);
  }
  MassFrame measured=heaviest();
  float f=save?float(cache.frames*frequency-tick*opt.rate)/opt.rate:1;
  if(!scanning&&!trial)probe.forces(scene,opt,structure,body,lattice,dt,f,save,heldSlices?float(heldSlices)/opt.slices():0,opt.nodes?nullptr:quiet.held);
  if(save){
   if(!energyReady)probe.energyAt(scene,opt,body,lattice);
   probe.addPressure(scene,opt,flights,cache.frames);
   double t=double(cache.frames)/opt.rate;
   auto r=cache.split({double(tick)/frequency,double(tick+1)/frequency,last,now,previous,measured},t);
   float weight=cache.impactCount?r.fraction(t):f;
   for(int i=0;i<n;++i)snap[i]=blend(r.left[i],r.right[i],weight);
   if(opt.nodes)for(int i=0;i<n;i++)snap[i].p=lattice.snap[i].center();
   if(!cache.put(snap,MassFrame::blendAt(r.a,r.b,weight),opt.nodes?lattice.snap:nullptr,probe.sample))return fail("Ошибка записи. Проверьте место на диске");
  }
  previous=measured;
  ++tick;elapsed=seconds()-startTime;
  if(tick>=endTick&&scanning){scanning=false;return resetStage(true);}
  if(tick>=endTick){if(!opt.video||trial)compute.stop();busy=false;
   if(opt.adaptive()&&!trial)finishEnergy();
   if(trial){estimate=elapsed*opt.steps()/endTick;cache.clear();}
  }
  return true;
 }
};
