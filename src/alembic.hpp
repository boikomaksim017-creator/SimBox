#pragma once
#include "simulation.hpp"
#include "fixtures.hpp"
#include "ogawa.hpp"

namespace abc {
// Local coordinates in the game and Alembic both use Y up. Blender
// converts to (X,-Z,Y) on import and reverses the clockwise face loops.
struct Geometry {
 Buffer<V> points;
 Buffer<int> indices,counts,ids;
 double bounds[6];
 int id;float scale;bool ok;
 void reset(float unit){
  ok=true;scale=unit;points.n=indices.n=counts.n=ids.n=0;
  for(int j=0;j<3;j++){bounds[j]=1e38;bounds[j+3]=-1e38;}
 }
 void vertex(V v){
  v=v*scale;
  if(!(ab(v.x)<1e38f&&ab(v.y)<1e38f&&ab(v.z)<1e38f)||!points.add(v)){ok=false;return;}
  double a[]={v.x,v.y,v.z};
  for(int j=0;j<3;j++){
   bounds[j]=minv(bounds[j],a[j]);bounds[j+3]=maxv(bounds[j+3],a[j]);
  }
 }
 void face(int a,int b,int c,int d=-1){
  int order[]={a,b,c,d};int n=d<0?3:4;
  if(!indices.append(order,n)||!counts.add(n)||!ids.add(id))ok=false;
 }
 void box(const V* p){
  int a=points.n;
  for(int j=0;j<8;j++)vertex(p[j]);
  face(a,a+2,a+6,a+4);face(a+1,a+5,a+7,a+3);
  face(a,a+4,a+5,a+1);face(a+2,a+3,a+7,a+6);
  face(a,a+1,a+3,a+2);face(a+4,a+6,a+7,a+5);
 }
 void rigid(Pose pose,V half,u32 seed=0,int missing=0,int material=-1){
  V p[8];
  if(glazing(material)||material==7)half.z*=.38f+.62f*rnd(seed+31);
  for(int j=0;j<8;j++){
   V corner={j&1?half.x:-half.x,j&2?half.y:-half.y,j&4?half.z:-half.z};
   // Compact faceted proxy: opposite corners stay centred about the
   // recorded pose. Presentation-only shader displacement is not cached.
   if(material>=0){
    float bevel=laws[material].roughness*.5f*rnd(seed+minv(j,7-j));
    corner=corner*((missing&(1<<j))?.48f:1.f-bevel);
   }
   p[j]=pose.p+rotate(pose.q,corner);
  }
  box(p);
 }
 void prism(Pose pose,bool alongX,float r=blockSide*.5f){
  int a=points.n;
  for(int j=0;j<6;j++){
   V v={float(j%3==2?0:j%3?1:-1),j%3==2?4.f/3:-2.f/3,j<3?-1.f:1.f};
   if(alongX)v={v.z,v.y,-v.x};
   vertex(pose.p+rotate(pose.q,v*r));
  }
  face(a,a+1,a+2);face(a+3,a+5,a+4);
  face(a,a+3,a+4,a+1);face(a+1,a+4,a+5,a+2);face(a+2,a+5,a+3,a);
 }
 void ball(Pose pose,float r){
  constexpr int rings=8,sides=16;
  int a=points.n,b=a+1+sides*(rings-1);
  vertex(pose.p+rotate(pose.q,{0,-r,0}));
  for(int j=1;j<rings;j++){
   double lat=(double(j)/rings-.5)*3.141592653589793;
   float x=r*float(cos(lat)),y=r*float(sin(lat));
   for(int k=0;k<sides;k++){
    double az=k*6.283185307179586/sides;
    vertex(pose.p+rotate(pose.q,{x*float(cos(az)),y,x*float(sin(az))}));
    int v=a+1+(j-1)*sides+k,w=a+1+(j-1)*sides+(k+1)%sides;
    if(j==1)face(a,w,v);else face(v-sides,w-sides,w,v);
    if(j==rings-1)face(v,w,b);
   }
  }
  vertex(pose.p+rotate(pose.q,{0,r,0}));
 }
 void block(const Simulation& sim,int i,Pose pose,const NodeShape* cell){
  auto& s=sim.scene;id=i;
  if(cell&&(cell->broken&NodeShape::rubble)){
   if(!sim.opt.fine()){
    constexpr float r=NodeLattice::chip;
    for(int j=0;j<8;j++){
     id=MAX_N+8*i+j;
     rigid({cell->p[j],{0,0,0,1}},{r,r,r},(8*i+j)*97,0,s.surface[i].kind);
    }
   }
  }else if(s.part[i]){
   Instance pieces[16],pane[1];int n=0,m=0;
   drawFixture(pieces,n,pane,m,s.part[i],pose,cell,0,s.diameter[i]?s.diameter[i]:pitch);
   for(int j=0;j<n;j++)box(pieces[j].nodes);
   if(m)box(pane[0].nodes);
  }else if(s.member[i].profile()){
   Profile profile=s.paint(i).profile();
   for(int k=0;k<profile.count;k++){
    const auto& part=profile.boxes[k];
    rigid({pose.p+rotate(pose.q,part.center),pose.q},part.half);
   }
  }else if(s.mitre[i].any()){
   V vertices[8];mitreCorners(s.paint(i),pose,vertices);box(vertices);
  }else if(cell)box(cell->p);
  else if(s.form[i]==SPHERE)ball(pose,s.side(i)*.5f);
  else if(prismForm(s.form[i]))prism(pose,s.form[i]==PRISM_X,s.side(i)*.5f);
  else rigid(pose,s.halfSize(i));
 }
 bool store(Archive& out,Track& track,double time){
  if(!ok||!points.n)return false;
  Sample row={time};
  track.put(out,row,POINTS,points.p,points.n*sizeof(V));
  track.put(out,row,INDICES,indices.p,indices.n*4);
  track.put(out,row,COUNTS,counts.p,counts.n*4);
  track.put(out,row,BOUNDS,bounds,sizeof(bounds));
  track.put(out,row,IDS,ids.p,ids.n*4);
  return out.ok&&track.samples.add(row);
 }
 void clear(){points.clear();indices.clear();counts.clear();ids.clear();}
};

// Partition by original block ID, keeping every generation with its
// owner. A split affects only that mesh, even in a 32,768-block scene.
constexpr int batch=512,batches=(MAX_N+batch-1)/batch;
static_assert(batches<=64);
struct Moment {double time;u64 mask;};
struct Schedule:Buffer<Moment> {
 bool event(double t,double end,int owner){
  if(t<=0||t>end)return true;
  // Bracket topology changes: no interpolation between unrelated pieces
  // if the number of vertices happens to stay equal across a replacement.
  u64 mask=1ULL<<(owner/batch);
  return add({maxv(0.,t-.00001),mask})&&add({t,mask});
 }
 void sink(u32 i,u32 limit){
  Moment m=p[i];
  for(u32 j=2*i+1;j<limit;j=2*i+1){
   if(j+1<limit&&p[j].time<p[j+1].time)++j;
   if(p[j].time<=m.time)break;
   p[i]=p[j];i=j;
  }
  p[i]=m;
 }
 bool build(const Simulation& sim){
  auto& opt=sim.opt;double end=sim.recordedTime();
  for(int i=0;i<sim.cache.frames;i++)if(!add({i/double(opt.rate),~0ULL}))return false;
  if(opt.nodes)for(int i=0;i<sim.n;i++)
   if(!event(sim.cache.release[i].time,end,i))return false;
  if(opt.fine()){
   auto& d=sim.lattice.debris;
   double hz=opt.clockHz();
   for(int j=0;j<d.used;j++){
    auto& a=d.parts[j];
    if(a.owner<0||a.owner>=sim.n||!event(a.born/hz,end,a.owner)||
       (a.dead&&!event(a.died/hz,end,a.owner)))return false;
   }
  }
  for(int i=0;i<sim.scene.count;i++){
   auto& f=sim.flights[i];
   if(!sim.scene.events[i].projectile||!f.count)continue;
   if(!event(sim.scene.events[i].delay,end,0))return false;
   if(f.first>=0&&f.keys[f.first].time<=end&&!add({f.keys[f.first].time,opt.nodes?1ULL:~0ULL}))return false;
  }
  for(u32 i=n/2;i>0;i--)sink(i-1,n);
  for(u32 i=n-1;i>0;i--){Moment m=p[0];p[0]=p[i];p[i]=m;sink(0,i);}
  u32 used=0;
  for(u32 i=0;i<n;i++){
   if(used&&p[i].time==p[used-1].time)p[used-1].mask|=p[i].mask;
   else p[used++]=p[i];
  }
  n=used;return true;
 }
};

struct Export {
 Archive out;
 Schedule schedule;
 Track tracks[batches];
 Geometry geometry;
 Buffer<int> next;
 u32 index,total;int groups;
 void cancel(){
  out.cancel();geometry.clear();schedule.clear();next.clear();
  for(auto& t:tracks)t.samples.clear();
 }
 bool start(const Simulation& sim){
  cancel();index=total=0;
  if(sim.busy||sim.cache.frames<2||sim.n<=0||sim.n>MAX_N||
     (sim.opt.fine()&&sim.lattice.debris.track.frames!=sim.cache.frames))return false;
  groups=(sim.n+batch-1)/batch;
  for(auto& t:tracks)t={};
  if(!schedule.build(sim)||!out.start()){cancel();return false;}
  total=schedule.n;return true;
 }
 double time()const{return schedule.p[index].time;}
 // Both cache readers are the same ones used for playback. The caller
 // owns the pose buffers and can report the exact failing frame.
 bool append(const Simulation& sim,const Pose* poses,const NodeShape* cells){
  Moment at=schedule.p[index];auto& d=sim.lattice.debris;
  int head[batches];
  for(int g=0;g<groups;g++)head[g]=-1;
  if(sim.opt.fine()){
   if(!next.reserve(d.track.visible))return false;
   for(int k=d.track.visible-1;k>=0;k--){
    int id=d.track.view[k].id;
    if(id<0||id>=d.used)return false;
    int g=d.parts[id].owner/batch;
    next.p[k]=head[g];head[g]=k;
   }
  }
  for(int g=0;g<groups;g++)if(at.mask&(1ULL<<g)){
   geometry.reset(sim.scene.dims.unit());
   for(int i=g*batch;i<minv(sim.n,(g+1)*batch);i++)
    if(!sim.opt.slabChips()||!d.replaced(i,at.time))geometry.block(sim,i,poses[i],sim.opt.nodes?cells+i:nullptr);
   for(int k=head[g];k>=0;k=next.p[k]){
    auto& shard=d.track.view[k];auto& p=d.parts[shard.id];
    geometry.id=MAX_N+shard.id;
    if(p.sides){
     int base=geometry.points.n,n=p.sides;
     for(int side=0;side<2;side++)for(int j=0;j<n;j++)
      geometry.vertex(shard.pose.p+rotate(shard.pose.q,{p.edge[j].x,p.edge[j].y,side?p.half.z:-p.half.z}));
     for(int j=0;j<n;j++){
      int a=base+j,b=base+(j+1)%n;
      geometry.face(a,a+n,b+n,b);
      if(j>0&&j+1<n){
       geometry.face(base,a,b);geometry.face(base+n,b+n,a+n);
      }
     }
    }else geometry.rigid(shard.pose,p.half,97u*p.seed,p.cornerBit,sim.scene.surface[p.owner].kind);
   }
   if(!g)for(int j=0;j<sim.scene.count;j++){
    auto& e=sim.scene.events[j];auto& flight=sim.flights[j];
    if(!e.projectile||at.time<e.delay||!flight.count)continue;
    geometry.id=-1-j;
    geometry.ball({flight.sample(at.time,sim.opt).p,{0,0,0,1}},e.ballRadius());
   }
   if(!geometry.store(out,tracks[g],at.time))return false;
  }
  if(++index<total)return true;
  bool ok=finish(out,tracks,groups);
  cancel();return ok;
 }
};
}
