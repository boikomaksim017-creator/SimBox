#pragma once
#include "compute.hpp"
struct Cache {
 Compute* video;Pose *ram, pair[2][MAX_N];Temp file;int n,frames,loaded[2];u32 stride;
 void clear(){if(ram)free(ram);ram=nullptr;video=nullptr;file.close();frames=0;loaded[0]=loaded[1]=-1;}
 bool init(Options o,int count,Compute* machine){
  clear();n=count;stride=n*sizeof(Pose);
  if(o.video){
   if(!machine||o.bytes(n)>u64(o.videoMB)*1048576||!machine->videoInit(o.bytes(n)))return false;
   video=machine;return true;
  }
  if(o.disk)return file.open();
  u64 bytes=o.bytes(n);if(bytes>u64(o.ramMB)*1048576)return false;
  ram=(Pose*)malloc(bytes);return ram!=nullptr;
 }
 bool put(const Pose* poses){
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
struct Simulation {
 Options opt;Scene scene;Compute compute;Cache cache;
 int n,tick,moving,grid[BUCKETS+MAX_N],adj[MAX_N][6],degree[MAX_N],queue[MAX_N];
 bool fired[MAX_SHOTS],known[MAX_N],busy,trial;
 float damage[MAX_N];Particle body[MAX_N],tmp[MAX_N];V spin[MAX_N];
 Pose now[MAX_N],last[MAX_N],snap[MAX_N];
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
 void bonds(){
  memset(degree,0,sizeof(degree));
  for(int i=0;i<n;i++)for(int j=0;j<i;j++){
   V d=scene.home[i]-scene.home[j];if(dot(d,d)>.362f)continue;
   if(degree[i]<6&&degree[j]<6){adj[i][degree[i]++]=j;adj[j][degree[j]++]=i;}
  }
 }
 bool begin(const Scene& src,Options opts,bool test=false){
  stop();scene=src;opt=opts;n=scene.n;trial=test;error=nullptr;
  if(n<=0||n>2500||opt.hz<1||opt.hz>1000||opt.rate<1||opt.rate>opt.hz||
   opt.duration<1||opt.duration>60||opt.sub<1||opt.sub>8||opt.iterations<1||opt.iterations>8||
   opt.threads<1||opt.threads>MAX_THREADS)return fail("Проверьте параметры расчёта");
  if(!test&&!opt.disk&&!opt.video&&opt.bytes(n)>u64(opt.ramMB)*1048576)return fail("Кэш больше лимита RAM");
  Options budget=opt;
  if(test)for(int i=0;i<scene.count;i++)scene.events[i].delay=0;
  if(test){budget.duration=1;budget.rate=minv(60,budget.rate);budget.disk=false;budget.video=false;budget.ramMB=128;}
  if(!compute.start(opt))return fail("Ошибка устройства. Выберите другой режим");
  if(!cache.init(budget,n,&compute))return fail("Не удалось создать кэш. Проверьте лимит");
  moving=tick=0;memset(fired,0,sizeof(fired));memset(damage,0,sizeof(damage));
  memset(spin,0,sizeof(spin));
  for(int i=0;i<n;i++){V p=scene.home[i];body[i]={p.x,p.y,p.z,0,0,0,1,0,0};now[i]={p,{0,0,0,1}};}
  bonds();if(!cache.put(now))return fail("Ошибка записи кэша");
  busy=true;elapsed=0;startTime=seconds();endTick=trial?minv(45,opt.steps()):opt.steps();
  return true;
 }
 void release(int i,V v){
  Particle& a=body[i];if(!a.live){a.live=1;++moving;}
  a.vx+=v.x;a.vy+=v.y;a.vz+=v.z;
  spin[i]+=(V{rnd(i+8)-.5f,rnd(i+567)-.5f,rnd(i+9034)-.5f})*minv(25.f,2+len(v));
 }
 void supports(){
  int head=0,tail=0;memset(known,0,n);
  for(int i=0;i<n;i++)if(!body[i].live&&scene.home[i].y<.31f){known[i]=true;queue[tail++]=i;}
  while(head<tail){
   int i=queue[head++];
   for(int k=0;k<degree[i];++k){int j=adj[i][k];if(!body[j].live&&!known[j]){known[j]=true;queue[tail++]=j;}}
  }
  for(int i=0;i<n;i++)if(!body[i].live&&!known[i])release(i,{});
 }
 void impact(const Event& e,V center){
  bool dirty=false;
  for(int i=0;i<n;++i){
   V d=pos(body[i])-center;float dist=len(d);
   if(dist>e.radius)continue;
   float strength=e.power*(1-dist/e.radius)*(.84f+.32f*rnd(i+79));
   damage[i]+=strength;
   // Each incident bond contributes to the local failure threshold.
   if(!body[i].live&&damage[i]<opt.strength*(1.9f+.48f*degree[i]))continue;
   V dir=unit(d+V{rnd(i+122)*.24f-.12f,.09f,rnd(i+1222)*.24f-.12f});
   dir=dir*(e.projectile?.38f:1.f)+(e.projectile?e.dir*.80f:V{0,.32f,0});
   release(i,dir*strength);dirty=true;
  }
  if(dirty)supports();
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
   if(hit!=-1){e.power=e.mass*e.speed/48;e.radius=clamp(1.05f+e.power*.055f,1.1f,4.2f);
    impact(e,p+e.dir*best);fired[k]=true;}
  }
 }
 bool step(){
  int frequency=opt.hz*opt.sub;float dt=1.f/frequency;
  bool save=!trial&&(tick+1)*opt.rate>=cache.frames*frequency;
  if(save)memcpy(last,now,n*sizeof(Pose));
  triggers(float(tick)/frequency,dt);
  if(moving){
   float damp=1.f/(1+opt.drag*dt);
   for(int i=0;i<n;i++)if(body[i].live){
    Particle& a=body[i];a.vx*=damp;a.vy=(a.vy-opt.gravity*dt)*damp;a.vz*=damp;
    a.x+=a.vx*dt;a.y+=a.vy*dt;a.z+=a.vz*dt;
    a.hit=0;a.roll=damp;
   }
   Particle *a=body,*b=tmp;
   for(int k=0;k<opt.iterations;k++){
    hash(a);
    if(!compute.run({a,b,grid,n,opt.restitution,opt.friction,dt/opt.iterations}))return fail("Ошибка вычислителя. Расчёт прерван");
    Particle* t=a;a=b;b=t;
   }
   if(a!=body)memcpy(body,a,n*sizeof(Particle));
   bool dirty=false;
   for(int i=0;i<n;i++)if(body[i].live){
    Particle& p=body[i];spin[i]=spin[i]*p.roll;
    V u=spin[i]*(.5f*dt);Q q=now[i].q;V v={q.x,q.y,q.z},r=v+u*q.w+cross(u,v);
    now[i]={pos(p),normalized({r.x,r.y,r.z,q.w-dot(u,v)})};
    // A hard collision may break nearby intact bonds.
    if(p.hit>9*opt.strength){
     for(int j=0;j<n;++j)if(!body[j].live){
      V d=pos(body[j])-pos(p);if(dot(d,d)>.49f)continue;
      if((damage[j]+=p.hit*.27f)>opt.strength*(2+.48f*degree[j])){
       release(j,unit(d)*(p.hit*.24f));dirty=true;}
     }
    }
   }
   if(dirty)supports();
  }
  if(save){
   float f=float(cache.frames*frequency-tick*opt.rate)/opt.rate;
   for(int i=0;i<n;++i)snap[i]=blend(last[i],now[i],f);
   if(!cache.put(snap))return fail("Ошибка записи. Проверьте место на диске");
  }
  ++tick;elapsed=seconds()-startTime;
  if(tick>=endTick){if(!opt.video||trial)compute.stop();busy=false;
   if(trial){estimate=elapsed*opt.steps()/endTick;cache.clear();}
  }
  return true;
 }
};
