#pragma once
#include "world.hpp"

// Axial truss per voxel. SI units, game calibration (not engineering data).
// Yield changes the unloaded length; tensile and crushing limits are strains.
struct BeamMaterial {float stiffness,yield,flow,stretch,crush,loss;};
constexpr BeamMaterial response[materialCount]={
 { 9.0e6f,.016f, 0.f,.030f,.080f,.08f}, // concrete
 { 5.2e6f,.022f, 0.f,.037f,.075f,.10f}, // brick
 { 2.8e6f,.055f, 2.f,.140f,.190f,.12f}, // wood, fibres along X
 {22.0e6f,.012f,18.f,.190f,.250f,.06f}, // steel
 {11.0e6f,.005f, 0.f,.006f,.009f,.03f}, // glass
 {  .13e6f,.650f,0.f,.850f,.680f,.03f}, // rubber
 {13.0e6f,.015f, 0.f,.027f,.105f,.12f}, // stone
 { 3.8e6f,.015f, 0.f,.024f,.046f,.04f}  // ice
};
struct NodeLattice {
 struct Beam {float rest,original,alpha,lambda,damage;};
 struct Particle8 {V v[8],old[8],incoming[8];float inv[8],floorSpeed[8],impact[8];Beam link[28];};
 struct Corner {V lambda;float damage;};
 struct Seam {Corner joint[4];};
 Particle8 state[MAX_N];Seam seams[3*MAX_N];
 NodeShape shape[MAX_N],previous[MAX_N],snap[MAX_N];
 const Scene* scene;Options options;int n,fractures;
 float dt;bool reverse;int pass;
 static int corner(int axis,int index){
  int bit=1<<axis;
  return (index&(bit-1))|((index&~(bit-1))<<1)|bit;
 }
 void init(const Scene& src,Options o,int count){
  scene=&src;options=o;n=src.n;fractures=0;
  dt=1.f/(o.hz*o.sub*o.slices());
  memset(seams,0,count*sizeof(Seam));
  for(int i=0;i<n;i++){
   auto& b=state[i];b={};auto& s=shape[i];s.broken=0;
   Surface mat=src.surface[i];const auto& m=response[mat.kind];
   int k=0;
   for(int a=0;a<8;a++){
    s.p[a]=src.home[i]+NodeShape::corner(a);
    b.inv[a]=src.home[i].y<pitch&&mat.bond>0&&!(a&2)?0:8.f/src.kg[i];
    for(int j=a+1;j<8;j++){
     float rest=len(NodeShape::corner(a)-NodeShape::corner(j));
     float stiffness=m.stiffness*root(mat.hardness)*blockSide/rest;
     if(mat.kind==2)stiffness*=((a^j)==1?2.8f:(a^j)&1?1.f:.55f);
     b.link[k++]={rest,rest,1.f/(stiffness*dt*dt),0,0};
    }
   }
  }
 }
 void kick(int i,V center,V dir,float radius,float power,bool shot,Particle& body){
  auto& b=state[i];auto& s=shape[i];Surface mat=scene->surface[i];
  for(int k=0;k<8;k++){
   V d=s.p[k]-center;
   float hit=power*maxv(0.f,1.f-len(d)/radius);
   if(hit<=0)continue;
   if(!b.inv[k]&&hit>options.strength*(2*mat.hardness+mat.bond))b.inv[k]=8.f/scene->kg[i];
   if(!b.inv[k])continue;
   V force=shot?dir*.8f+unit(d)*.38f:unit(d)+V{0,.32f,0};
   b.v[k]+=force*(hit*blockKg/scene->kg[i]);
  }
  body.pinned=0;for(float w:b.inv)body.pinned|=w==0;
 }
 void predict(){
  for(int i=0;i<n;i++){
   auto& b=state[i];auto& s=shape[i];
   for(int k=0;k<8;k++){
    b.impact[k]=b.floorSpeed[k]=0;b.old[k]=s.p[k];b.incoming[k]={};if(!b.inv[k])continue;
    V& v=b.v[k];v.y-=options.gravity*dt;v=v*(1.f/(1+options.drag*dt));
    // Keep an extreme mass/impulse ratio from crossing a cell in one solve.
    float length=len(v)*dt;if(length>.20f)v=v*(.20f/length);
    b.incoming[k]=v;s.p[k]+=v*dt;
   }
  }
 }
 // XPBD multipliers are per substep, retained across its solver iterations.
 void internal(int i){
  NodeShape& s=shape[i];if(s.broken&NodeShape::rubble)return;
  Particle8& b=state[i];
  int k=0;
  for(int u=0;u<7;u++)for(int t=u+1;t<8;t++){
   int a=reverse?7-t:u,j=reverse?7-u:t;
   // Reversing the vertex order changes the lexicographic link index.
   int id=reverse?a*(15-a)/2+j-a-1:k++;
   if(s.broken&(1u<<id))continue;
   Beam& l=b.link[id];if(!pass)l.lambda=0;
   V d=s.p[j]-s.p[a];float length=len(d);if(length<1.e-7f)continue;
   float inc=(length-l.rest-l.alpha*l.lambda)/(b.inv[a]+b.inv[j]+l.alpha);
   V shift=d*(inc/length);l.lambda+=inc;
   s.p[a]+=shift*b.inv[a];s.p[j]+=shift*(-b.inv[j]);
  }
 }
 static void batch(void* ptr,int first,int end){
  auto& world=*(NodeLattice*)ptr;
  for(int i=first;i<end;i++)world.internal(i);
 }
 void solveCells(Pool& pool,int iteration){
  pass=iteration;reverse=iteration&1;
  if(pool.n<=1||n<64)batch(this,0,n);
  else {Work w={};w.context=this;w.batch=batch;w.n=n;pool.submit(w);}
 }
 // Four independent vector constraints at opposing corners. Extrapolate
 // half the mortar thickness along each local edge so a rigid rotation
 // of the entire assembly has exactly zero seam strain.
 void join(Masonry& g,int id,bool last){
  Joint& e=g.joints[id];if(e.broken)return;
  int i=e.a,j=e.b,mask=1<<e.axis;
  Particle8& a=state[i];Particle8& b=state[j];
  constexpr float offset=.5f*(pitch-blockSide)/blockSide,nearW=1.f+offset;
  float soft=4.f/(e.stiffness*dt*dt);
  int alive=0;V force={},moment={},center=shape[i].center();
  float peak=0;
  for(int q=0;q<4;q++){
   auto& pin=seams[id].joint[q];if(pin.damage>=1)continue;
   int u=corner(e.axis,q),v=u^mask;
   V *x=shape[i].p,*y=shape[j].p;
   if(!pass)pin.lambda={};
   V gap=(y[v]-x[u])*nearW-(y[u]-x[v])*offset;
   float w=nearW*nearW*(a.inv[u]+b.inv[v])+offset*offset*(a.inv[v]+b.inv[u]);
   V inc=(gap-pin.lambda*soft)*(1.f/(w+soft));pin.lambda+=inc;
   x[u]+=inc*(a.inv[u]*nearW);x[v]+=inc*(-a.inv[v]*offset);
   y[v]+=inc*(-b.inv[v]*nearW);y[u]+=inc*(b.inv[u]*offset);
   if(last){
    V f=pin.lambda*(1.f/(dt*dt));V axis=unit(x[u]-x[v]);
    float axial=dot(f,axis);
    float normal=axial/(axial>0?6200.f:30000.f);
    float shear=len(f-axis*axial)/11500.f;
    float demand=root(normal*normal+shear*shear)/(e.capacity*options.strength);
    peak=maxv(peak,demand);
    if(demand>1)pin.damage+=dt*18.f*(demand-1)*(demand-1);
    if(pin.damage>=1){pin.damage=1;continue;}
    force+=f;moment+=cross(x[u]-center-axis*(blockSide*.5f),f);
   }
   alive++;
  }
  if(last){
   e.force=force;e.moment=moment;e.damage=1-alive*.25f;
   e.measure(unit(shape[j].center()-center),options.strength);e.demand=peak;
   if(!alive)g.sever(id,*scene);
  }
 }
 // Plasticity and failure depend on the elastic strain after projection,
 // so increasing the number of iterations does not multiply damage.
 void finishCell(int i,Masonry& g){
  auto& s=shape[i];if(s.broken&NodeShape::rubble)return;
  auto& b=state[i];Surface mat=scene->surface[i];auto m=response[mat.kind];
  float limit=root(mat.hardness)*options.strength;
  int k=0,broken=0;bool unsafe=false;
  for(int x=0;x<7;x++)for(int y=x+1;y<8;y++,k++){
   if(s.broken&(1u<<k)){broken++;continue;}
   auto& l=b.link[k];V d=s.p[y]-s.p[x];float length=len(d);
   float strain=length/l.rest-1.f;
   float solved=l.alpha*l.lambda/l.rest;
   if(ab(solved)>ab(strain))strain=solved;
   float amount=ab(strain);
   float ratio=amount/(limit*(strain>=0?m.stretch:m.crush));
   // Include the strain energy of a fast normal impact. Without this
   // term a stiff material could lose its peak strain within one step.
   float inv=b.inv[x]+b.inv[y];
   if(inv>0&&length>1.e-7f){
    float closing=dot(b.v[y]-b.v[x],d)*(1.f/length);
    float initial=dot(b.incoming[y]-b.incoming[x],d)*(1.f/length);
    if(ab(initial)>ab(closing))closing=initial;
    float impact=(b.impact[y]-b.impact[x])*(d.y/length);
    if(ab(impact)>ab(closing))closing=impact;
    float wave=ab(closing)*dt*root(l.alpha/inv)/l.rest;
    ratio=maxv(ratio,wave/(limit*(closing<0?m.crush:m.stretch)));
    if(wave>amount&&m.flow>0){amount=wave;strain=closing<0?-wave:wave;}
   }
   if(mat.kind==4&&ratio>1.1f)l.damage=1;
   if(ratio>1)l.damage+=dt*42*(ratio-1)*(ratio-1);
   if(ratio>3||l.damage>=1){
    s.broken|=1u<<k;fractures++;broken++;continue;
   }
   if(m.flow>0&&amount>m.yield){
    float excess=(strain>0?1.f:-1.f)*(amount-m.yield);
    l.rest=clamp(l.rest*(1+excess*minv(1.f,m.flow*dt)),.55f*l.original,1.48f*l.original);
   }
   // Damping is axial only: conserve momentum and free rigid rotation.
   float w=b.inv[x]+b.inv[y];if(w<=0||length<1.e-7f)continue;
   V axis=d*(1.f/length);
   V impulse=axis*(dot(b.v[y]-b.v[x],axis)*minv(.25f,m.loss*dt*240)/w);
   b.v[x]+=impulse*b.inv[x];b.v[y]+=impulse*(-b.inv[y]);
  }
  if(!broken)return;
  for(int a=0;a<7;a++)for(int z=a+1;z<8;z++)
   if(len(s.p[z]-s.p[a])>1.65f*len(NodeShape::corner(z)-NodeShape::corner(a)))unsafe=true;
  if(broken>=(mat.kind==4?4:8)||unsafe){
   // Once too many struts are gone, release the eight nodal masses,
   // centre the chips inside the old envelope before the next contact.
   fractures+=28-broken;s.broken=(NodeShape::rubble<<1)-1;
   g.separate(i,*scene);
   V center=s.center();
   for(int a=0;a<8;a++){
    b.inv[a]=8.f/scene->kg[i];
    s.p[a]=center+(s.p[a]-center)*.58f;
    s.p[a].y=maxv(s.p[a].y,chip+.004f);
   }
  }
 }
 // A proxy is a deformed hexahedron or a loose nodal chip. Build the
 // broad phase from CURRENT positions, without filtering connected cells.
 static constexpr float chip=.104f;
 struct Hull {V lo,hi,c,axis[3];int i,node,next,x,y,z;};
 Hull hull[8*MAX_N];int head[BUCKETS],used;
 float radius(int i)const{return shape[i].broken&NodeShape::rubble?chip:0;}
 void bounds(){
  used=0;float span=1.2f;
  for(int i=0;i<n;i++){
   const auto& s=shape[i];
   if(s.broken&NodeShape::rubble){
    for(int k=0;k<8;k++){
     Hull& a=hull[used++];V r={chip,chip,chip};
     a.i=i;a.node=k;a.c=s.p[k];a.lo=a.c-r;a.hi=a.c+r;
     a.axis[0]={1,0,0};a.axis[1]={0,1,0};a.axis[2]={0,0,1};
    }
    continue;
   }
   Hull& a=hull[used++];a.i=i;a.node=-1;a.lo=a.hi=s.p[0];
   for(V p:s.p){
    a.lo={minv(a.lo.x,p.x),minv(a.lo.y,p.y),minv(a.lo.z,p.z)};
    a.hi={maxv(a.hi.x,p.x),maxv(a.hi.y,p.y),maxv(a.hi.z,p.z)};
   }
   a.c=(a.lo+a.hi)*.5f;
   V size=a.hi-a.lo;span=maxv(span,maxv(size.x,maxv(size.y,size.z)));
   for(int axis=0;axis<3;axis++){
    V edge={};for(int u=0;u<4;u++){int v=corner(axis,u);edge+=s.p[v]-s.p[v^(1<<axis)];}
    a.axis[axis]=unit(edge);
   }
  }
  memset(head,255,sizeof(head));
  for(int k=0;k<used;k++){
   auto& a=hull[k];a.x=fl(a.c.x/span);a.y=fl(a.c.y/span);a.z=fl(a.c.z/span);
   int hash=bucket(a.x,a.y,a.z);a.next=head[hash];head[hash]=k;
  }
 }
 float support(const Hull& a,V dir)const{
  auto& s=shape[a.i];
  if(a.node>=0)return dot(dir,s.p[a.node])+chip*(ab(dir.x)+ab(dir.y)+ab(dir.z));
  float d=dot(dir,s.p[0]);for(int i=1;i<8;i++)d=maxv(d,dot(dir,s.p[i]));
  return d;
 }
 struct Feature {float inv,share;V travel,velocity;int mask;};
 Feature feature(const Hull& a,V dir)const{
  auto& b=state[a.i];Feature f={};int count=0;
  float plane=support(a,dir)-.003f;
  for(int i=0;i<8;i++){
   V p=shape[a.i].p[i];
   if(a.node>=0?i!=a.node:dot(p,dir)<plane)continue;
   f.mask|=1<<i;count++;f.travel+=p-b.old[i];f.velocity+=b.v[i];f.inv+=b.inv[i];
  }
  // A contact point is the average of its supporting vertices. Its
  // effective inverse mass uses squared weights, its impulse uses one.
  if(count){f.share=1.f/count;f.inv*=f.share*f.share;f.travel=f.travel*f.share;f.velocity=f.velocity*f.share;}
  return f;
 }
 void correct(int i,int mask,V shift){
  for(int j=0;j<8;j++)if(mask&(1<<j))shape[i].p[j]+=shift*state[i].inv[j];
 }
 void contactPair(const Hull& a,const Hull& b){
  if(a.lo.x>=b.hi.x||b.lo.x>=a.hi.x||a.lo.y>=b.hi.y||b.lo.y>=a.hi.y||
     a.lo.z>=b.hi.z||b.lo.z>=a.hi.z)return;
  // Approximate SAT of warped faces using their mean edge directions.
  // The actual eight corners determine the extrema and impulse recipients.
  float best=1.e6f;V norm={};
  auto axis=[&](V d){
   float l2=dot(d,d);if(l2<1.e-8f)return true;
   d=d*((dot(d,a.c-b.c)<0?-1.f:1.f)/root(l2));
   float overlap=support(a,d*(-1))+support(b,d);
   if(overlap<=0)return false;
   if(overlap<best){norm=d;best=overlap;}
   return true;
  };
  for(int j=0;j<3;j++){
   int u=(j+1)%3,v=(j+2)%3;
   if(!axis(cross(a.axis[u],a.axis[v]))||!axis(cross(b.axis[u],b.axis[v])))return;
  }
  for(V x:a.axis)for(V y:b.axis)if(!axis(cross(x,y)))return;
  if(best>1.e5f)return;
  Feature x=feature(a,norm*(-1)),y=feature(b,norm);
  float mobility=x.inv+y.inv;if(mobility<=0)return;
  float approach=dot(x.velocity-y.velocity,norm);
  const auto& ma=scene->surface[a.i];const auto& mb=scene->surface[b.i];
  float bounce=clamp(options.restitution*(ma.restitution+mb.restitution)/.48f,0.f,1.f);
  float friction=options.friction*(ma.friction+mb.friction)/1.16f;
  V rel=x.travel-y.travel;
  V slide=rel-norm*dot(norm,rel);
  float depth=minv(best,.08f);
  if(approach<-.85f)depth=maxv(depth,minv(.08f,-bounce*approach*dt-dot(norm,rel)));
  V push=norm*depth-slide*minv(1.f,friction*depth/maxv(len(slide),1.e-7f));
  correct(a.i,x.mask,push*(x.share/mobility));correct(b.i,y.mask,push*(-y.share/mobility));
 }
 void contacts(){
  bounds();
  for(int k=0;k<used;k++){
   const auto& a=hull[k];
   for(int x=a.x-1;x<=a.x+1;x++)for(int y=a.y-1;y<=a.y+1;y++)for(int z=a.z-1;z<=a.z+1;z++)
    for(int j=head[bucket(x,y,z)];j>k;j=hull[j].next){
     auto& b=hull[j];if(b.x==x&&b.y==y&&b.z==z)contactPair(a,b);
    }
  }
 }
 void floorContact(int i){
  auto& b=state[i];auto& s=shape[i];float h=.004f+radius(i);
  auto surface=scene->surface[i];
  for(int k=0;k<8;k++){
   auto& p=s.p[k];if(b.inv[k]==0||p.y>=h)continue;
   V d=p-b.old[k];d.y=0;
   float bounce=clamp(options.restitution*surface.restitution/.24f,0.f,1.f);
   float lift=h-p.y;
   if(b.v[k].y<-.85f){b.impact[k]=-b.v[k].y;b.floorSpeed[k]=-bounce*b.v[k].y;}
   float slide=minv(1.f,options.friction*surface.friction/.58f*lift/maxv(len(d),1.e-7f));
   p+=V{0,lift,0}-d*slide;
  }
 }
 bool advance(Masonry& g,Pool& pool,Particle* body,Pose* pose){
  predict();
  int loops=options.passes()+options.iterations;
  for(int it=0;it<loops;it++){
   solveCells(pool,it);
   for(int k=0;k<g.count;k++)join(g,reverse?g.count-1-k:k,it==loops-1);
   if(it>=loops-options.iterations)contacts();
   for(int i=0;i<n;i++)floorContact(i);
  }
  for(int i=0;i<n;i++){
   auto& b=state[i];auto& s=shape[i];
   for(int k=0;k<8;k++){
    V p=s.p[k];if(!(dot(p,p)<1.e12f))return false;
    b.v[k]=(p-b.old[k])*(1.f/dt);
   }
   // Apply restitution once after projection. A flat impact excites
   // translation of the lattice, a corner impact excites individual nodes.
   float speed=0,vy=0;int hits=0;
   for(int k=0;k<8;k++){if(b.floorSpeed[k]>0){speed+=b.floorSpeed[k];hits++;}vy+=b.v[k].y*.125f;}
   if(hits>=3&&!body[i].pinned&&!(s.broken&NodeShape::rubble)){
    float correction=maxv(0.f,speed/hits-vy);
    for(auto& velocity:b.v)velocity.y+=correction;
   }else for(int k=0;k<8;k++)if(b.floorSpeed[k]>0)
    b.v[k].y=maxv(b.v[k].y,b.floorSpeed[k]);
   finishCell(i,g);
   auto& a=body[i];if(s.broken&NodeShape::rubble)a.pinned=0;
   V c=s.center(),v={};for(V u:b.v)v+=u*.125f;
   a.x=c.x;a.y=c.y;a.z=c.z;a.vx=v.x;a.vy=v.y;a.vz=v.z;
   pose[i].p=c;
   V up={};for(int k=0;k<8;k++)up+=s.p[k]*(k&2?1.f:-1.f);
   a.axis[1]=ax(0,1,0);
   if(!(s.broken&NodeShape::rubble)){
    up=unit(up);a.axis[1]=ax(up.x,up.y,up.z);
   }
  }
  return true;
 }
};
