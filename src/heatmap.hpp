#pragma once
#include "simulation.hpp"

// Each colour is a measurement on the replay object (a section in a
// segmented replay). Loose fragments share the reading of their owner,
// just as they share one inspector and a single recorded energy channel.
struct HeatMap {
 enum Metric {
  SPEED,ENERGY,PRESSURE,TRAVEL,VX,VY,VZ,POS_X,POS_Y,POS_Z,
  MASS,DENSITY,VOLUME,SIZE_X,SIZE_Y,SIZE_Z,DIAMETER,WALL,
  FRICTION,BOUNCE,HARDNESS,BOND,YOUNG,POISSON,TENSION,COMPRESSION,SHEAR,YIELD,
  WEIGHT,INCOMING,TRANSMITTED,GROUND,SHARE,SUPPORTS,BALANCE,
  INTACT,LOST,FRAGMENTS,JOINTS,TORN,CUTS,FASTENERS,LAUNCH,DELAY,COUNT
 };
 struct Item{char title[64];char unit[16];};
 static const Item& item(int index){
  static constexpr Item all[]={
   {"Скорость","м/с"},{"Кинетическая энергия","Дж"},{"Давление (оценка)","Па"},
   {"Смещение от старта","м"},{"Скорость X","м/с"},{"Скорость Y","м/с"},{"Скорость Z","м/с"},
   {"Координата X","м"},{"Координата Y","м"},{"Координата Z","м"},
   {"Масса","кг"},{"Плотность","кг/м³"},{"Объём","м³"},
   {"Размер X","м"},{"Размер Y","м"},{"Размер Z","м"},{"Диаметр","м"},{"Стенка профиля","мм"},
   {"Трение",""},{"Отскок",""},{"Прочность",""},{"Сцепление",""},
   {"Модуль Юнга","Па"},{"Коэффициент Пуассона",""},{"Предел растяжения","Па"},
   {"Предел сжатия","Па"},{"Предел сдвига","Па"},{"Предел текучести","Па"},
   {"Собственный вес","Н"},{"От других деталей","Н"},{"Передано опорам","Н"},
   {"На основание","Н"},{"Доля на основании","%"},{"Количество опор",""},{"Равновесие",""},
   {"Целые связи узлов",""},{"Разрывы связей узлов",""},{"Осколки блока",""},
   {"Целые стыки",""},{"Разрывы стыков",""},{"Изломы детали",""},
   {"Прочность крепежа","%"},
   {"Скорость запуска","м/с"},{"Задержка запуска","с"}
  };
  static_assert(sizeof(all)/sizeof(*all)==COUNT);
  return all[index];
 }
 static int group(int i){
  return i<MASS?0:i<FRICTION?1:i<WEIGHT?2:i<INTACT?3:i<LAUNCH?4:5;
 }
 static constexpr double missing=-1.e100;
 struct Range {
  double lo,hi;
  bool any;
  void add(double v){
   if(!(v>-1.e90&&v<1.e90))return;
   if(!any){lo=hi=v;any=true;}
   else{lo=minv(lo,v);hi=maxv(hi,v);}
  }
 };
 bool active,menu,perFrame,prepared,available[COUNT];
 int metric,page,channel,focus;bool peaks;
 Range scale,flightBounds[COUNT];
 double bodyValues[MAX_N],shotValues[MAX_SHOTS];
 Q bodyColors[MAX_N],shotColors[MAX_SHOTS];
 int total[MAX_N],current[MAX_N];
 void reset(){
  active=menu=perFrame=prepared=false;
  metric=page=channel=0;focus=-1;peaks=false;scale={};
 }
 static bool motion(int i){return i<=POS_Z;}
 static bool velocity(int i){return i>=VX&&i<=VZ;}
 static bool statics(int i){return i>=INCOMING&&i<=BALANCE;}
 bool nonlinear()const{return metric==PRESSURE||metric==ENERGY||metric==SPEED||metric==TRAVEL;}
 // A power scale keeps typical values legible alongside a fast projectile.
 // The legend uses the exact inverse, including for the middle tick.
 double tick(double f)const{
  if(nonlinear()){f*=f;if(metric==PRESSURE||metric==ENERGY)f*=f;}
  return scale.lo+(scale.hi-scale.lo)*f;
 }
 float fraction(double v)const{
  if(scale.hi<=scale.lo)return 0;
  float f=float(clamp((v-scale.lo)/(scale.hi-scale.lo),0.,1.));
  if(nonlinear()){f=root(f);if(metric==PRESSURE||metric==ENERGY)f=root(f);}
  return f;
 }
 static Q ramp(float f){
  constexpr Q stops[]={{.13f,.19f,.50f,1},{.12f,.53f,.84f,1},{.10f,.82f,.72f,1},
                      {.99f,.85f,.28f,1},{.96f,.21f,.14f,1}};
  float k=clamp(f,0.f,1.f)*4;int i=minv(int(k),3);float a=k-i;
  Q p=stops[i],q=stops[i+1];
  return {p.x+(q.x-p.x)*a,p.y+(q.y-p.y)*a,p.z+(q.z-p.z)*a,1};
 }
 Q color(double v)const{
  if(v==missing)return {.45f,.48f,.51f,1};
  return ramp(fraction(v));
 }
 static double moving(int m,V p,V v,V first,Probe stats){
  if(m==SPEED)return len(v);
  if(m==ENERGY)return stats.joules;
  if(m==PRESSURE)return stats.pascals;
  if(m==TRAVEL)return len(p-first);
  return velocity(m)?component(v,m-VX+1):component(p,m-POS_X+1);
 }
 static double ballValue(int m,const Event& e){
  double diameter=2*e.ballRadius();
  if(m==MASS)return e.massKg();
  if(m==DENSITY)return e.density();
  if(m==VOLUME)return volume(SPHERE,float(diameter));
  if((m>=SIZE_X&&m<=SIZE_Z)||m==DIAMETER)return diameter;
  if(m==LAUNCH)return e.speed;
  if(m==DELAY)return e.delay;
  if(e.material||e.ball.contact){
   if(m==FRICTION)return e.material?palette[e.material-1].paint.surface.friction:e.ball.friction;
   if(m==BOUNCE)return e.material?palette[e.material-1].paint.surface.restitution:e.ball.restitution;
  }
  return missing;
 }
 // Bound flight between impacts too. A trajectory can rise and fall
 // entirely between recording frames. Sliding impulse sums are linear
 // in the number of accepted contacts, including long resting tracks.
 void boundsForBall(const Event& e,const Flight& path,const Options& opt,double end){
  float u=opt.unitScale,kg=e.massKg();
  V first=path.keys[0].p;
  auto sample=[&](FlightPoint p){
   float speed=len(p.v)*u;
   flightBounds[SPEED].add(speed);flightBounds[ENERGY].add(.5*kg*speed*speed);
   for(int a=1;a<=3;a++){
    flightBounds[VX+a-1].add(component(p.v,a)*u);
    flightBounds[POS_X+a-1].add(component(p.p,a)*u);
   }
   flightBounds[TRAVEL].add(len(p.p-first)*u);
  };
  int left=1;double impulse=0;
  for(int j=0;j<path.count&&path.keys[j].time<=end;j++){
   auto p=path.keys[j];sample(p);
   double stop=j+1<path.count?minv(path.keys[j+1].time,end):end;
   auto last=p.at(stop,opt);sample(last);
   // Travel can peak between two keys even away from the vertical apex.
   // Bound each axis separately over this ballistic segment.
   V d=p.p-first,r=last.p-first;
   V extent={maxv(ab(d.x),ab(r.x)),maxv(ab(d.y),ab(r.y)),maxv(ab(d.z),ab(r.z))};
   if(p.v.y>0&&last.v.y<0){
    double lo=p.time,hi=stop;
    for(int k=0;k<24;k++){
     double mid=(lo+hi)*.5;
     if(p.at(mid,opt).v.y>0)lo=mid;else hi=mid;
    }
    auto peak=p.at(hi,opt);sample(peak);
    extent.y=maxv(extent.y,ab(peak.p.y-first.y));
   }
   flightBounds[TRAVEL].add(len(extent)*u);
   if(j)impulse+=p.normalImpulse;
   while(left<=j&&path.keys[left].time<=p.time-1./opt.rate)impulse-=path.keys[left++].normalImpulse;
   double support=p.resting?kg*opt.gravity*minv(stop-p.time,1./opt.rate):0.;
   flightBounds[PRESSURE].add((impulse+support)*u*opt.rate/(.7853981634*4*e.ballRadius()*e.ballRadius()));
  }
 }
 void prepare(const Scene& s,const Simulation& sim,const Options& o,bool segmented){
  memset(flightBounds,0,sizeof(flightBounds));
  for(int j=0;j<COUNT;j++)available[j]=true;
  bool shot=false,sphere=false,elastic=false,steel=false,profile=false;
  for(int i=0;i<s.n;i++){
   sphere|=s.form[i]==SPHERE;
   profile|=s.member[i].profile();
   if(s.member[i].kind&&o.flex||(o.realisticCubes&&s.form[i]==BLOCK&&!s.shifted(i))){
    elastic=true;steel|=materialLaw(s.surface[i]).yield>0;
   }
  }
  for(int k=0;k<s.count;k++)if(s.events[k].projectile&&sim.flights[k].count&&s.events[k].delay<=sim.recordedTime()){
   shot=true;boundsForBall(s.events[k],sim.flights[k],sim.opt,sim.recordedTime());
  }
  available[LAUNCH]=available[DELAY]=shot;
  available[DIAMETER]=shot||sphere;available[WALL]=profile;
  for(int j=YOUNG;j<YIELD;j++)available[j]=elastic;
  available[YIELD]=steel;
  for(int j=INCOMING;j<=BALANCE;j++)available[j]=!o.nodes&&LoadPath::available(s);
  available[INTACT]=available[LOST]=o.nodes;available[FRAGMENTS]=o.fine();
  available[JOINTS]=available[TORN]=(segmented?sim.mesh.firstJoint:s.jointCount)>0;
  available[FASTENERS]=sim.fasteners.count>0;
  available[CUTS]=segmented&&s.jointCount>sim.mesh.firstJoint;
  prepared=true;
 }
 void cycle(int dir){
  do{metric=(metric+dir+COUNT)%COUNT;}while(!available[metric]);
  page=group(metric);menu=false;
 }
 void setBounds(const Scene& s,const ReplayBounds& b,int hz){
  double u=s.dims.unit();
  if(motion(metric)&&!perFrame){
   scale=flightBounds[metric];
   if(metric==SPEED)scale.add(root(b.speed2)*u*hz);
   if(metric==ENERGY)scale.add(b.joules);
   if(metric==PRESSURE)scale.add(b.pascals);
   if(metric==TRAVEL)scale.add(root(b.travel2)*u);
   if(velocity(metric))scale.add(component(b.step,metric-VX+1)*u*hz);
   if(metric>=POS_X){
    scale.add(component(b.low,metric-POS_X+1)*u);
    scale.add(component(b.high,metric-POS_X+1)*u);
   }
  }
  if(!scale.any)return;
  if(velocity(metric)){
   double a=maxv(-scale.lo,scale.hi);scale.lo=-a;scale.hi=a;
  }else if(metric<POS_X||metric>POS_Z)scale.add(0.);
  if(metric==BALANCE)scale.add(1.);
  if(metric==SHARE&&!perFrame)scale.add(100.);
 }
 double bodyProperty(const Scene& s,const Options& o,int i,const LoadPath& loads)const{
  if(metric==MASS)return s.bakeMass(i,o);
  if(metric==DENSITY)return s.bakeMass(i,o)/paintVolume(s.paint(i),s.dims.edge);
  if(metric==VOLUME)return paintVolume(s.paint(i),s.dims.edge);
  if(metric>=SIZE_X&&metric<=SIZE_Z)return 2*component(s.halfSize(i),metric-SIZE_X+1)*s.dims.unit();
  if(metric==DIAMETER&&s.form[i]==SPHERE)return s.side(i)*s.dims.unit();
  if(metric==WALL&&s.member[i].profile())return s.member[i].wall*s.dims.unit()*1000;
  Surface mat=s.surface[i];
  if(metric==FRICTION)return mat.friction;
  if(metric==BOUNCE)return mat.restitution;
  if(metric==HARDNESS)return mat.hardness;
  if(metric==BOND)return mat.bond;
  if(metric>=YOUNG&&metric<=YIELD&&((s.member[i].kind&&o.flex)||
     (o.realisticCubes&&s.form[i]==BLOCK&&!s.shifted(i)))){
   auto law=materialLaw(mat);
   if(metric==YOUNG)return law.E;
   if(metric==POISSON)return law.nu;
   if(metric==TENSION)return law.tension;
   if(metric==COMPRESSION)return law.compression;
   if(metric==SHEAR)return law.shear;
   if(law.yield>0)return law.yield;
  }
  if(metric==WEIGHT)return s.bakeMass(i,o)*o.gravity;
  if(statics(metric)&&!loads.overflow&&loads.item[i].eligible){
   const auto& a=loads.item[i];
   if(metric==INCOMING)return a.incoming;
   if(metric==TRANSMITTED)return a.sent+a.ground;
   if(metric==GROUND)return a.ground;
   if(metric==SHARE)return loads.ground>0?100*a.ground/loads.ground:missing;
   if(metric==SUPPORTS)return a.supports;
   if(metric==BALANCE)return a.balanced?1:0;
  }
  return missing;
 }
 void counts(const Scene& s,const Simulation& sim,bool segmented,double time){
  memset(current,0,s.n*sizeof(int));memset(total,0,s.n*sizeof(int));
  if(metric==FRAGMENTS){
   const auto& d=sim.lattice.debris;
   for(int k=0;k<d.used;k++)total[d.parts[k].owner]++;
   for(int k=0;k<d.track.visible;k++)current[d.parts[d.track.view[k].id].owner]++;
  }else if(metric>=JOINTS&&metric<=CUTS){
   int split=segmented?sim.mesh.firstJoint:s.jointCount;
   for(int k=metric==CUTS?split:0;k<(metric==CUTS?s.jointCount:split);k++){
    auto& c=s.joints[k];double when=sim.connections.brokenAt[k];
    bool torn=when>=0&&when<=time;
    if(metric==CUTS){
     int i=sim.mesh.source[c.a];total[i]++;current[i]+=torn;
    }else{
     total[c.a]++;total[c.b]++;
     if(torn==(metric==TORN)){current[c.a]++;current[c.b]++;}
    }
   }
  }
 }
 // The caller supplies sampled body poses and probes from readFrame().
 // Only centre velocity needs the adjacent pair of cached frames.
 bool bodies(const Scene& s,Simulation& sim,const Options& o,const Pose* poses,
             const NodeShape* cells,const Probe* info,double t,bool segmented,bool loadsReady){
  auto& cache=sim.cache;
  auto& b=cache.bounds;
  const Pose* a=nullptr;const Pose* z=nullptr;
  if((metric==SPEED||velocity(metric))&&cache.frames>1){
   int f=clamp(int(replayFrame(t,o.rate,cache.frames)),0,cache.frames-2);
   a=cache.at(f);z=cache.at(f+1);if(!a||!z)return false;
  }
  if(statics(metric)&&!loadsReady)
   sim.loads.solveAttached(s,poses,o.gravity,sim.connections.brokenAt,t,
                           segmented?sim.mesh.anchors:nullptr,segmented?sim.mesh.firstJoint:0);
  if(metric>=FRAGMENTS&&metric<=CUTS)counts(s,sim,segmented,t);
  scale={};
  if(!perFrame&&statics(metric)&&!sim.loads.overflow){
   if(metric<=GROUND)scale.add(sim.loads.weight);
   if(metric==SUPPORTS)scale.add(maxv(0,s.n-1));
  }
  float u=s.dims.unit();
  for(int i=0;i<s.n;i++){
   double value=missing;
   if(motion(metric)){
    V v=a?(z[i].p-a[i].p)*(o.rate*u):V{};
    value=moving(metric,poses[i].p*u,v,b.first[i]*u,info[i]);
   }else if(metric==INTACT||metric==LOST){
    if(o.nodes){
     int broken=0;for(u32 bits=cells[i].broken&(NodeShape::rubble-1);bits;bits&=bits-1)broken++;
     value=metric==LOST?broken:28-broken;
     if(!perFrame)scale.add(28.);
    }
   }else if(metric>=FRAGMENTS&&metric<=CUTS){
    int id=metric==CUTS?sim.mesh.source[i]:i;
    if(metric==FRAGMENTS||total[id])value=current[id];
    if(!perFrame&&total[id])scale.add(total[id]);
   }else value=bodyProperty(s,o,i,sim.loads);
   bodyValues[i]=value;scale.add(value);
  }
  return true;
 }
};
