#pragma once
#include "compute.hpp"
#include "world.hpp"
// Playback tracks only the heaviest coherent assembly. Cache the measured
// centres with the poses so scrubbing never consults the final physics state.
struct MassFrame {
 V center,pivot;
 float kg;
 int id; // static component < 0, detached piece > 0, no assembly = 0
 bool bearing;
 float angle,demand;
 static MassFrame blendAt(MassFrame a,MassFrame b,float f){
  if(f>=1)return b;
  if(a.id==b.id&&a.kg==b.kg){
   a.center+=(b.center-a.center)*f;
   a.angle+=(b.angle-a.angle)*f;a.demand+=(b.demand-a.demand)*f;
  }
  return a;
 }
};
struct Cache {
 MassFrame* massFrames;
 MassFrame massAt(double time,int hz)const{
  double frame=clamp(time*hz,0.,double(frames-1));int i=int(frame);
  return MassFrame::blendAt(massFrames[i],massFrames[minv(i+1,frames-1)],float(frame-i));
 }
 Compute* video;Pose *ram, pair[2][MAX_N];Temp file;int n,frames,loaded[2];u32 stride;
 void clear(){if(massFrames)free(massFrames);massFrames=nullptr;if(ram)free(ram);ram=nullptr;video=nullptr;file.close();frames=0;loaded[0]=loaded[1]=-1;}
 bool init(Options o,int count,Compute* machine){
  clear();n=count;stride=n*sizeof(Pose);
  massFrames=(MassFrame*)malloc(o.frames()*sizeof(MassFrame));if(!massFrames)return false;
  if(o.video){
   if(!machine||o.bytes(n)>u64(o.videoMB)*1048576||!machine->videoInit(o.bytes(n)))return false;
   video=machine;return true;
  }
  if(o.disk)return file.open();
  u64 bytes=o.bytes(n);if(bytes>u64(o.ramMB)*1048576)return false;
  ram=(Pose*)malloc(bytes);return ram!=nullptr;
 }
 bool put(const Pose* poses,MassFrame measured){
  massFrames[frames]=measured;
  if(ram)memcpy(ram+usize(frames)*n,poses,stride);
  else if(video?!video->videoWrite(usize(frames)*stride,poses,stride):!file.put(poses,stride))return false;
  ++frames;return true;
 }
 Pose* at(int f){
  if(f<0||f>=frames)return nullptr;
  if(ram)return ram+usize(f)*n;
  int i=f&1;
  if(loaded[i]!=f){if(video?!video->videoRead(usize(f)*stride,pair[i],stride):!file.get(u64(f)*stride,pair[i],stride))return nullptr;loaded[i]=f;}
  return pair[i];
 }
 bool sample(double time,int hz,Pose* dest){
  double frame=clamp(time*hz,0.,double(frames-1));int a=int(frame);
  Pose* x=at(a);Pose* y=at(minv(frames-1,a+1));if(!x||!y)return false;
  for(int i=0;i<n;++i)dest[i]=blend(x[i],y[i],float(frame-a));
  return true;
 }
};
inline V pos(Particle a){return {a.x,a.y,a.z};}
inline V vel(Particle a){return {a.vx,a.vy,a.vz};}
inline V vector3(Axis a){return {a.x,a.y,a.z};}
inline Axis axis3(V a){return {a.x,a.y,a.z};}
static_assert(sizeof(Particle)==104);
inline void orient(Particle& a,Q q){
 a.axis[0]=axis3(rotate(q,{1,0,0}));
 a.axis[1]=axis3(rotate(q,{0,1,0}));
 a.axis[2]=axis3(rotate(q,{0,0,1}));
}
inline Q compose(Q a,Q b){
 V axis=V{a.x,a.y,a.z}*b.w+V{b.x,b.y,b.z}*a.w+cross({a.x,a.y,a.z},{b.x,b.y,b.z});
 return {axis.x,axis.y,axis.z,a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z};
}
struct Piece {
 V home,center,pivot,axis,velocity;
 double massKg,inertiaKgM2;
 float speed,angle;
 Q rotation;
 bool active,hinged,shattered,toppling;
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
   // at lift-off. An already cracked beam joint can also open in bending.
   if(a.y+gravity<0||(!toppling&&ab(angle)>.15f))hinged=false;
  }else{
   velocity=(velocity+g*dt)*damp;
   center+=velocity*dt;
  }
 }
};
struct Simulation {
 Options opt;Scene scene;Compute compute;Cache cache;
 int n,tick,moving,grid[BUCKETS+MAX_N],pieceCount;
 Masonry structure;
 Piece pieces[MAX_N+1];
 MassFrame fixed,previous;
 Bending modes[MAX_N];
 int owner[MAX_N],members[MAX_N],starts[MAX_N],modeRoots[MAX_N],modeCount,memberCount;
 V impulses[MAX_N];float fatigue[MAX_N];
 FlexRemainder remainder[MAX_N];
 V lean[MAX_N];
 int fixedIds[MAX_N],fixedCount;
 static V rateOf(const Particle& p){return {-p.omega.z,0,p.omega.x};}
 void bindFlex(int root,int count){
  auto& sec=structure.best;
  if(!sec.count)return;
  bool excited=false;
  for(int k=0;k<count;k++){
   int i=structure.queue[k];
   if(damage[i]>0||fatigue[i]>0||dot(impulses[i],impulses[i])>0||
      dot(lean[i],lean[i])>0||remainder[i].moving()){excited=true;break;}
   for(int j:structure.neighbor[i])if(j>=0&&body[j].live){excited=true;break;}
  }
  // Recover the strain across surviving contacts, independent of the
  // component's first block. A rigidly moving pair has no relative strain.
  MassProperties angles={},rates={};
  modeRoots[modeCount++]=root;starts[root]=memberCount;
  for(int k=0;k<sec.count;k++){
   int i=structure.flexIds[k];members[memberCount++]=i;owner[i]=root;
   int b=structure.neighbor[i][3];
   if(structure.cell[i][1]!=sec.level||b<0||body[b].live)continue;
   float w=structure.capacity(scene,i,b);
   angles.add(lean[i]-lean[b],w);
   rates.add(rateOf(body[i])-rateOf(body[b]),w);
  }
  modes[root].bind(sec,excited,angles.center(),rates.center(),opt.strength);
 }
 // Rebase once after the last split, before applying this step's impulses.
 // At dt=0, new mode + remainder equals the old position, velocity and spin.
 void transferMotion(){
  for(int i=0;i<n;i++)if(!body[i].live){
   auto& f=remainder[i];
   V p=scene.home[i],v={},angle={},rate={};
   if(owner[i]>=0){
    const auto& m=modes[owner[i]];
    angle=m.tilt;rate=m.rate;
    V pivot=m.section.pivot;
    V offset=rotate(bendRotation(angle),p-pivot);
    p=pivot+offset;v=cross(bendAngular(rate),offset);
   }
   f.shift=pos(body[i])-p;f.velocity=vel(body[i])-v;
   f.tilt=lean[i]-angle;f.rate=rateOf(body[i])-rate;
   if(!f.moving()||f.frequency<=0)f={};
  }
 }
 void setMotion(int i,V p,V v,V angle,V rate){
  Particle& a=body[i];lean[i]=angle;
  now[i]={p,bendRotation(angle)};
  a.x=p.x;a.y=p.y;a.z=p.z;a.vx=v.x;a.vy=v.y;a.vz=v.z;
  orient(a,now[i].q);a.omega=axis3(bendAngular(rate));
 }
 void transmit(int i,V impulse){
  int root=owner[i];
  if(root<0||body[i].live)return;
  auto& m=modes[root];
  m.kick+=bendMoment(pos(body[i])-m.section.pivot,impulse);
 }
 void flexStep(float dt){
  for(int i=0;i<n;i++){
   // Queue collision reactions by block so a new root cannot lose them.
   if(dot(impulses[i],impulses[i])>0){transmit(i,impulses[i]);impulses[i]={};}
   auto& f=remainder[i];
   if(!body[i].live&&owner[i]<0&&f.moving()){
    f.advance(dt);setMotion(i,scene.home[i]+f.shift,f.velocity,f.tilt,f.rate);
   }
  }
  for(int j=0;j<modeCount;j++){
   int root=modeRoots[j];Bending& m=modes[root];const auto& sec=m.section;
   MassProperties residual={};
   for(int k=0;k<sec.count;k++){
    int i=members[starts[root]+k];auto& f=remainder[i];
    if(f.moving()){
     f.advance(dt);residual.add(f.shift,scene.kg[i]);m.active=true;
    }
   }
   V extra=residual.center()*(float(residual.kg)/sec.mass);
   m.advance(dt,opt,extra);if(!m.active)continue;
   Q q=bendRotation(m.tilt);V omega=bendAngular(m.rate);
   V slope=m.tilt*(sec.spring*opt.strength);
   V armCM=sec.cm-sec.pivot,shift=rotate(q,armCM)-armCM+extra;
   bool nearEdge=::root(shift.x*shift.x+shift.z*shift.z)>sec.restMargin;
   if(nearEdge)structure.bearing.reset();
   m.peak=0;
   for(int k=0;k<sec.count;k++){
    int i=members[starts[root]+k];if(body[i].live)continue;
    auto& f=remainder[i];
    // RMS natural angular frequency of the two bending coordinates.
    if(!f.moving())f.frequency=.70710678f*m.frequency;
    V arm=scene.home[i]-sec.pivot,offset=rotate(q,arm);
    setMotion(i,sec.pivot+offset+f.shift,cross(omega,offset)+f.velocity,m.tilt+f.tilt,m.rate+f.rate);
    int below=structure.neighbor[i][3];
    if(structure.cell[i][1]!=sec.level||below<0||body[below].live)continue;
    if(nearEdge)structure.bearing.support(structure.cell[i][0],scene.home[i]);
    float demand=sec.demand(arm,slope,sec.mass*opt.gravity/sec.area,opt.strength);
    m.peak=maxv(m.peak,demand);
    // Only overloaded contacts accumulate irreversible damage. A safe
    // joint may oscillate indefinitely without losing its capacity.
    if(demand>1)fatigue[i]+=dt*(demand-1)*3.f;
    if(fatigue[i]>=1||dot(m.tilt,m.tilt)>.0399f){
     float joint=structure.cohesion(scene,i,below);
     structure.neighbor[i][3]=structure.neighbor[below][2]=-1;
     structure.degree[i]-=joint;structure.degree[below]-=joint;recheck=true;
    }
   }
   if(nearEdge){
    structure.bearing.finish(sec.pivot.y);
    MassProperties moved={};moved.add(sec.cm+shift,sec.mass);
    if(structure.bearing.evaluate(moved,sec.level).unstable())recheck=true;
   }
  }
 }
 void considerFixed(int count){
  if(count<2)return;
  auto m=MassProperties::of(scene,structure.queue,count);
  if(m.kg>fixed.kg){
   fixed={m.center(),{},float(m.kg),-1-structure.queue[0],false};
   fixedCount=count;memcpy(fixedIds,structure.queue,count*sizeof(int));
  }
 }
 MassFrame heaviest()const{
  MassFrame m=fixed;
  if(m.id<0){
   int r=-1-m.id;
   MassProperties measured={};float angle=0;
   for(int k=0;k<fixedCount;k++){
    int i=fixedIds[k];measured.add(pos(body[i]),scene.kg[i]);
    angle=maxv(angle,dot(lean[i],lean[i]));
   }
   m.center=measured.center();m.angle=root(angle);
   const Bending& b=modes[r];
   if(b.active&&b.section.count&&owner[members[starts[r]]]==r)m.demand=b.peak;
  }
  for(int j=1;j<=pieceCount;j++){
   const Piece& p=pieces[j];
   if(p.active&&!p.shattered&&p.massKg>m.kg)
    m={p.center,p.pivot,float(p.massKg),j,p.hinged&&p.toppling};
  }
  return m;
 }
 bool fired[MAX_SHOTS],busy,trial,recheck;
 float damage[MAX_N];Particle body[MAX_N],tmp[MAX_N];
 Pose now[MAX_N],last[MAX_N],snap[MAX_N],released[MAX_N];
 double startTime,elapsed,estimate;int endTick;
 const char* error;
 void detect(){compute.detect();}
 void stop(){compute.stop();busy=false;cache.clear();}
 bool fail(const char* msg){stop();error=msg;return false;}
 void hash(const Particle* b){
  memset(grid,255,BUCKETS*sizeof(int));
  for(int i=0;i<n;++i){int k=bucket(cellcoord(b[i].x),cellcoord(b[i].y),cellcoord(b[i].z));
   grid[BUCKETS+i]=grid[k];grid[k]=i;}
 }
 bool begin(const Scene& src,Options opts,bool test=false){
  stop();scene=src;opt=opts;n=scene.n;trial=test;error=nullptr;
  if(n<=0||n>MAX_N||opt.hz<1||opt.hz>1000||opt.rate<1||opt.rate>opt.hz||
   opt.duration<1||opt.duration>60||opt.sub<1||opt.sub>8||opt.iterations<1||opt.iterations>8||
   opt.threads<1||opt.threads>MAX_THREADS)return fail("Проверьте параметры расчёта");
  for(int i=0;i<n;++i)if(!(scene.kg[i]>0&&scene.kg[i]<1.e12f))return fail("Проверьте массу блока");
  if(!test&&!opt.disk&&!opt.video&&opt.bytes(n)>u64(opt.ramMB)*1048576)return fail("Кэш больше лимита RAM");
  Options budget=opt;
  if(test)for(int i=0;i<scene.count;i++)scene.events[i].delay=0;
  if(test){budget.duration=1;budget.rate=minv(60,budget.rate);budget.disk=false;budget.video=false;budget.ramMB=128;}
  if(!compute.start(opt))return fail("Ошибка устройства. Выберите другой режим");
  if(!cache.init(budget,n,&compute))return fail("Не удалось создать кэш. Проверьте лимит");
  moving=tick=0;memset(fired,0,sizeof(fired));memset(damage,0,sizeof(damage));
  pieceCount=modeCount=memberCount=0;recheck=true;
  memset(lean,0,sizeof(lean));memset(remainder,0,sizeof(remainder));
  memset(modes,0,sizeof(modes));memset(impulses,0,sizeof(impulses));memset(fatigue,0,sizeof(fatigue));
  memset(owner,255,n*sizeof(int));
  for(int i=0;i<n;i++){V p=scene.home[i];body[i]={};body[i].kg=scene.kg[i];
   body[i].mu=scene.surface[i].friction;body[i].bounce=scene.surface[i].restitution;
   body[i].x=p.x;body[i].y=p.y;body[i].z=p.z;now[i]={p,{0,0,0,1}};orient(body[i],now[i].q);}
  for(int i=0;i<n;i++)if(scene.surface[i].bond==0)release(i,{});
  structure.build(scene);fixed={};memset(structure.seen,0,n*sizeof(bool));
  for(int i=0;i<n;++i)if(!structure.seen[i]&&!body[i].live){
   int feet=0;considerFixed(structure.collect(i,body,feet));
  }
  previous=fixed;
  if(!cache.put(now,previous))return fail("Ошибка записи кэша");
  busy=true;elapsed=0;startTime=seconds();endTick=trial?minv(45,opt.steps()):opt.steps();
  return true;
 }
 void release(int i,V v){
  Particle& a=body[i];
  if(a.part){pieces[a.part].shattered=true;a.part=0;}
  if(!a.live){a.live=1;++moving;}
  a.vx+=v.x;a.vy+=v.y;a.vz+=v.z;
 }
 void detach(const int* ids,int count,const Masonry::Cut& fracture,const Balance* balance=nullptr){
  if(count==1){release(ids[0],{});return;}
  int id=++pieceCount;
  Piece& piece=pieces[id];piece={};piece.active=true;
  bool touchesCut=false;
  MassProperties mass={},momentum={},spin={};
  for(int k=0;k<count;k++){
   int i=ids[k];release(i,{});
   released[i]=now[i];
   mass.add(now[i].p,scene.kg[i]);momentum.add(vel(body[i]),scene.kg[i]);spin.add(vector3(body[i].omega),scene.kg[i]);
   body[i].part=id;
   if(fracture.axis>=0){
    int cell=structure.cell[i][fracture.axis];
    if(cell==fracture.section||cell==fracture.section+1)touchesCut=true;
   }
  }
  // Inherit the deformed shape and its momentum at fracture, without
  // snapping to the original edit pose for a frame.
  piece.massKg=mass.kg;
  piece.center=piece.home=mass.center();piece.velocity=momentum.center();
  V angular=spin.center();piece.speed=len(angular);piece.axis=unit(angular);
  if(balance){
   piece.toppling=true;piece.pivot=balance->pivot;piece.axis=balance->axis;
  }else{
   if(!touchesCut||fracture.axis==1)return;
   piece.pivot=fracture.pivot;
   piece.axis=fracture.axis==0?V{0,0,1}:V{1,0,0};
  }
  double angularMomentum=0;
  for(int k=0;k<count;k++){
   int i=ids[k];V r=released[i].p-piece.pivot;
   V radial=cross(piece.axis,r);double inertia=double(blockSide)*blockSide/6.;
   piece.inertiaKgM2+=scene.kg[i]*(inertia+dot(radial,radial));
   angularMomentum+=scene.kg[i]*(inertia*dot(vector3(body[i].omega),piece.axis)+dot(radial,vel(body[i])));
  }
  piece.speed=float(angularMomentum/piece.inertiaKgM2);
  // The supporting edge can open only outward. A negative kick would
  // drive the opposite contacts into the foundation. The unilateral
  // contact reaction removes that closing velocity at engagement.
  if(balance&&piece.speed<0)piece.speed=0;
  piece.hinged=true;
 }
 void checkPivots(){
  // If a later event takes out a supporting block below a rotating
  // component, the old edge must not become an invisible hinge in space.
  for(int j=1;j<=pieceCount;++j){
   Piece& p=pieces[j];
   if(!p.toppling||!p.hinged||p.shattered||p.pivot.y==0)continue;
   V outward=unit(cross(V{0,-1,0},p.axis));
   float lo=1.e30f,hi=-lo;
   for(int i=0;i<n;++i)if(body[i].part==j){
    int below=structure.neighbor[i][3];
    if(below<0||body[below].live)continue;
    V offset=scene.home[i]-p.pivot;
    if(ab(offset.y-.5f*pitch)>.001f)continue;
    // Only vertices on the supporting line can transmit a reaction.
    for(int x=-1;x<=1;x+=2)for(int z=-1;z<=1;z+=2){
     V v=offset+V{x*.5f*blockSide,0,z*.5f*blockSide};
     if(ab(dot(v,outward))>.0001f)continue;
     float along=dot(v,p.axis);
     lo=minv(lo,along);hi=maxv(hi,along);
    }
   }
   if(lo>.0001f||hi<-.0001f)p.hinged=false;
  }
 }
 void supports(){
  // After each failed section redistribute loads on the remaining graph.
  // Limit work per step in a heavily damaged structure.
  Masonry::Cut fracture={-1,0,1,{}};
  for(int pass=0;pass<24;pass++){
   modeCount=memberCount=0;memset(owner,255,n*sizeof(int));
   fixed={};memset(structure.seen,0,n*sizeof(bool));bool split=false;
   for(int i=0;i<n;++i)if(!body[i].live&&!structure.seen[i]){
    int feet=0;
    int count=structure.collect(i,body,feet);
    if(!feet){detach(structure.queue,count,fracture);continue;}
    auto cut=structure.weakest(scene,body,count,opt);
    if(cut.axis<0||cut.axis==1){
     Balance balance;
     int upper=structure.unsupported(scene,body,count,balance,&opt);
     if(upper){
      detach(structure.upper,upper,fracture,&balance);
      split=true;break;
     }
    }
    if(cut.axis<0){considerFixed(count);bindFlex(i,count);continue;}
    structure.split(count,cut);
    fracture=cut;split=true;break;
   }
   if(!split){recheck=false;return;}
  }
  recheck=true;
 }
 void impact(const Event& e,V center){
  bool dirty=false;
  for(int i=0;i<n;++i){
   V d=pos(body[i])-center;float dist=len(d);
   if(dist>e.radius)continue;
   float strength=e.power*(1-dist/e.radius)*(.84f+.32f*rnd(i+79));
   damage[i]+=strength;
   V dir=unit(d);
   dir=dir*(e.projectile?.38f:1.f)+(e.projectile?e.dir*.80f:V{0,.32f,0});
   V impulse=dir*(strength*(blockKg/scene.kg[i]));
   if(!body[i].live&&damage[i]<opt.strength*(1.9f*scene.surface[i].hardness+.48f*structure.degree[i])){
    // Even when a bond survives, the impulse still enters the structure.
    impulses[i]+=impulse*scene.kg[i];dirty=true;continue;
   }
   release(i,impulse);
   // Eccentric forces cause spin. A centred impulse produces no artificial tumble.
   float span=maxv(.001f,maxv(ab(d.x),maxv(ab(d.y),ab(d.z))));
   V point=d*(-.5f*blockSide/span);
   body[i].omega=axis3(vector3(body[i].omega)+cross(point,impulse)*17.12f);
   dirty=true;
  }
  if(dirty)recheck=true;
 }
 void triggers(float t,float dt){
  for(int k=0;k<scene.count;k++){
   Event e=scene.events[k];if(fired[k]||t+.000001f<e.delay)continue;
   if(!e.projectile){impact(e,e.p);fired[k]=true;continue;}
   // Sweep the entire segment so a fast shot cannot skip a block.
   V p=e.p+e.dir*((t-e.delay)*e.speed);
   int hit=-1;float best=dt*e.speed;
   for(int i=0;i<n;++i){
    V d=pos(body[i])-p;float u=dot(d,e.dir),s=.22f-dot(d,d)+u*u;
    if(s<0||u+root(s)<0)continue;
    float enter=maxv(0.f,u-root(s));
    if(enter<=best){best=enter;hit=i;}
   }
   if(hit!=-1){e.power=e.mass*e.speed/blockKg;e.radius=clamp(1.05f+e.power*.055f,1.1f,4.2f);
    impact(e,p+e.dir*best);fired[k]=true;}
  }
 }
 bool step(){
  int frequency=opt.hz*opt.sub;float dt=1.f/frequency;
  bool save=!trial&&(tick+1)*opt.rate>=cache.frames*frequency;
  if(save)memcpy(last,now,n*sizeof(Pose));
  triggers(float(tick)/frequency,dt);
  if(recheck){supports();checkPivots();transferMotion();}
  flexStep(dt);
  if(moving){
   float damp=1.f/(1+opt.drag*dt);
   for(int j=1;j<=pieceCount;j++){
    Piece& p=pieces[j];
    if(p.shattered)p.active=false;
    if(p.active)p.advance(dt,opt.gravity,damp);
   }
   for(int i=0;i<n;i++)if(body[i].live){
    Particle& a=body[i];a.hit=0;a.strike=0;a.struck=-1;
    if(a.part&&!pieces[a.part].active)a.part=0;
    if(a.part){
     Piece& p=pieces[a.part];
     V offset=rotate(p.rotation,released[i].p-p.home);
     V v=p.velocity+cross(p.axis*p.speed,offset),center=p.center+offset;
     a.x=center.x;a.y=center.y;a.z=center.z;
     a.vx=v.x;a.vy=v.y;a.vz=v.z;a.omega=axis3(p.axis*p.speed);
     now[i].q=compose(p.rotation,released[i].q);
    }else{
     a.vx*=damp;a.vy=(a.vy-opt.gravity*dt)*damp;a.vz*=damp;
     a.x+=a.vx*dt;a.y+=a.vy*dt;a.z+=a.vz*dt;
     a.omega=mul3(a.omega,damp);
     V u=vector3(a.omega)*(.5f*dt);Q q=now[i].q;
     V v={q.x,q.y,q.z},r=v+u*q.w+cross(u,v);
     now[i].q=normalized({r.x,r.y,r.z,q.w-dot(u,v)});
    }
    orient(a,now[i].q);
   }
   Particle *a=body,*b=tmp;
   for(int k=0;k<opt.iterations;k++){
    hash(a);
    if(!compute.run({a,b,grid,n,opt.restitution,opt.friction,dt/opt.iterations}))return fail("Ошибка вычислителя. Расчёт прерван");
    Particle* t=a;a=b;b=t;
   }
   if(a!=body)memcpy(body,a,n*sizeof(Particle));
   for(int i=0;i<n;i++)if(body[i].live){
    Particle& p=body[i];now[i].p=pos(p);
    if(p.part){
     Piece& chunk=pieces[p.part];
     bool grounded=p.y<=extent3(p.axis,ax(0,1,0))+.005f;
     if(chunk.toppling){
      // A loaded edge is already in contact. Only a new impact can
      // break the whole structure, not the resting contact at its pivot.
      V offset=rotate(chunk.rotation,released[i].p-chunk.home);
      V v=chunk.velocity+cross(chunk.axis*chunk.speed,offset);
      if((grounded&&v.y<-1.5f*opt.strength)||p.strike>3.5f*opt.strength)
       chunk.shattered=true;
     }else if(grounded||p.strike>3.5f||p.hit>12.f*opt.strength)chunk.shattered=true;
    }
    // Damage the actual struck neighbour only.
    int j=p.struck;
    if(j>=0&&!body[j].live&&p.strike>.25f)
     impulses[j]+=unit(pos(body[j])-pos(p))*(p.strike*p.kg);
    if(j>=0&&!body[j].live&&p.strike>7*opt.strength*scene.surface[j].hardness){
     damage[j]+=p.strike*.30f;
     if(damage[j]>opt.strength*(2*scene.surface[j].hardness+.48f*structure.degree[j])){
      release(j,unit(pos(body[j])-pos(p))*(p.strike*.24f));recheck=true;
     }
    }
   }
  }
  MassFrame measured=heaviest();
  if(save){
   float f=float(cache.frames*frequency-tick*opt.rate)/opt.rate;
   for(int i=0;i<n;++i)snap[i]=blend(last[i],now[i],f);
   if(!cache.put(snap,MassFrame::blendAt(previous,measured,f)))return fail("Ошибка записи. Проверьте место на диске");
  }
  previous=measured;
  ++tick;elapsed=seconds()-startTime;
  if(tick>=endTick){if(!opt.video||trial)compute.stop();busy=false;
   if(trial){estimate=elapsed*opt.steps()/endTick;cache.clear();}
  }
  return true;
 }
};
