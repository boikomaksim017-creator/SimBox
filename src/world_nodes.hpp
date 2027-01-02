#pragma once
#include "world_fracture.hpp"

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
 { 3.8e6f,.015f, 0.f,.024f,.046f,.04f}, // ice
 {11.0e6f,.012f, 0.f,.016f,.009f,.03f}  // tempered glass
};
struct NodeLattice {
 ShardWorld debris;
 struct Beam {float rest,original,alpha,lambda,damage;};
 struct Particle8 {V v[8],old[8],incoming[8];float inv[8],floorSpeed[8],impact[8];Beam link[28];};
 struct Corner {V lambda,plastic;float damage;};
 struct Seam {Corner joint[4];};
 V contactStep[MAX_N][8];
 Particle8 state[MAX_N];Seam seams[3*MAX_N];
 NodeShape shape[MAX_N],previous[MAX_N],snap[MAX_N];
 const Scene* scene;Options options;int n,fractures;
 float dt;bool reverse;int pass;
 static int corner(int axis,int index){
  int bit=1<<axis;
  return (index&(bit-1))|((index&~(bit-1))<<1)|bit;
 }
 void init(const Scene& src,Options o,int count,bool scan=false,bool retain=false){
  debris.init(src,o,scan,retain);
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
  if(debris.cells[i].retired)return;
  auto& b=state[i];auto& s=shape[i];Surface mat=scene->surface[i];
  for(int k=0;k<8;k++){
   V d=s.p[k]-center;
   float hit=power*maxv(0.f,1.f-len(d)/radius);
   if(hit<=0)continue;
   if(!b.inv[k]&&hit>options.strength*(2*mat.hardness+mat.bond))b.inv[k]=8.f/scene->kg[i];
   if(!b.inv[k])continue;
   V force=shot?dir*.8f+unit(d)*.38f:unit(d)+V{0,.32f,0};
   float speed=hit*blockKg/scene->kg[i];
   debris.cells[i].shock=maxv(debris.cells[i].shock,speed);
   b.v[k]+=force*speed;
  }
  body.pinned=0;for(float w:b.inv)body.pinned|=w==0;
 }
 // The lattice shares a clock with the shot and debris tapes. XPBD
 // compliance scales as 1/dt^2. Dyadic rescaling is exact in binary.
 void setRate(int hz){
  float next=1.f/hz;
  if(next==dt)return;
  float factor=dt/next;
  for(int i=0;i<n;i++)if(!(shape[i].broken&NodeShape::rubble))
   for(auto& beam:state[i].link)beam.alpha*=factor*factor;
  dt=next;
 }
 float requiredHz()const{
  float speed2=0;
  for(int i=0;i<n;i++)if(!debris.cells[i].retired)
   for(V v:state[i].v)speed2=maxv(speed2,dot(v,v));
  // Limit ordinary travel to one sixth of a cell. Rigid debris also
  // has an independent subcycle for motion below the lattice scale.
  float rate=root(speed2)/.10f;
  for(int i=0;i<debris.used;i++){
   auto& f=debris.parts[i];if(f.dead)continue;
   rate=maxv(rate,maxv(len(f.v)/(.65f*f.radius),len(f.spin)/.6f)/8.f);
  }
  return rate;
 }
 double beamEnergy(int i,int k,float length)const{
  auto& beam=state[i].link[k];
  double dx=length-beam.rest;
  float soft=1;
  if(options.detail.fatigue){
   // Find the two ends of the lexicographically indexed beam.
   int a=0,b=k;
   while(b>=7-a){b-=7-a;a++;}
   auto& local=debris.cells[i].local;
   soft=maxv(.12f,1.f-.7f*beam.damage-.14f*(local[a]+local[a+1+b]));
  }
  return .5*dx*dx*soft/(beam.alpha*dt*dt);
 }
 // Use the physical extension after projection. A multiplier can also
 // contain static reactions from neighbouring constraints.
 double pinEnergy(const Joint& e,int q,const Corner& p)const{
  constexpr float offset=.5f*(pitch-blockSide)/blockSide;
  const V *x=shape[e.a].p,*y=shape[e.b].p;
  int u=corner(e.axis,q),v=u^(1<<e.axis);
  V gap=(y[v]-x[u])*(1.f+offset)-(y[u]-x[v])*offset;
  if(dot(p.plastic,p.plastic)>0){
   V ex=unit(x[1]-x[0]+(x[7]-x[6]));
   V ez=unit(cross(ex,x[2]-x[0]+(x[7]-x[5]))),ey=cross(ez,ex);
   gap=gap-ex*p.plastic.x-ey*p.plastic.y-ez*p.plastic.z;
  }
  double factor=options.detail.fatigue?1.-.78*p.damage:1.;
  return .125*e.stiffness*factor*dot(gap,gap);
 }
 double seamEnergy(const Masonry& g,int id)const{
  double result=0;
  for(int q=0;q<4;q++){
   auto& pin=seams[id].joint[q];
   if(pin.damage<1)result+=pinEnergy(g.joints[id],q,pin);
  }
  return result;
 }
 // Kinetic and potential energy at an accepted state. At L0 the eight
 // loose nodes carry the mass. At finer levels the live leaves do.
 double measure(EnergyBalance& out)const{
  double potential=0;
  for(int i=0;i<n;i++)if(!debris.cells[i].retired){
   auto& s=shape[i];double m=scene->kg[i]/8.;
   for(int a=0;a<8;a++){
    V v=state[i].v[a];
    ((s.broken&NodeShape::rubble)?out.chips:out.solid)+=.5*m*dot(v,v);
    potential+=m*options.gravity*s.p[a].y;
   }
  }
  for(int i=0;i<debris.used;i++){
   auto& f=debris.parts[i];if(f.dead)continue;
   out.chips+=f.kinetic();potential+=double(f.mass)*options.gravity*f.pose.p.y;
  }
  return potential;
 }
 double strainEnergy(int i)const{
  auto& s=shape[i];double result=0;
  int k=0;
  for(int a=0;a<7;a++)for(int b=a+1;b<8;b++,k++)
   if(!(s.broken&(1u<<k)))result+=beamEnergy(i,k,len(s.p[a]-s.p[b]));
  return result;
 }
 void predict(){
  if(options.adaptive())memset(contactStep,0,n*sizeof(contactStep[0]));
  for(int i=0;i<n;i++){
   if(debris.cells[i].retired)continue;
   auto& b=state[i];auto& s=shape[i];
   for(int k=0;k<8;k++){
    b.impact[k]=b.floorSpeed[k]=0;b.old[k]=s.p[k];b.incoming[k]={};if(!b.inv[k])continue;
    V& v=b.v[k];v.y-=options.gravity*dt;
    V old=v;v=v*(1.f/(1+options.airDrag()*dt));
    if(options.adaptive())debris.energy.air+=scene->kg[i]/16.*(dot(old,old)-dot(v,v));
    // At the configured ceiling the guard remains as a last resort.
    float length=len(v)*dt;
    if(length>.20f){
     old=v;v=v*(.20f/length);
     if(options.adaptive()){
      debris.energy.clamps++;
      debris.energy.clipping+=scene->kg[i]/16.*(dot(old,old)-dot(v,v));
     }
    }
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
   float alpha=l.alpha;
   if(options.detail.fatigue){
    auto& local=debris.cells[i].local;
    alpha/=maxv(.12f,1.f-.7f*l.damage-.14f*(local[a]+local[j]));
   }
   float inc=(length-l.rest-alpha*l.lambda)/(b.inv[a]+b.inv[j]+alpha);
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
  int left=scene->surface[i].kind,right=scene->surface[j].kind;
  bool steel=left==3&&right==3;
  // Rest offsets rotate with the deformed beam. Each corner can yield
  // separately so asymmetric loads leave a permanent bend.
  V ex={},ey={},ez={};
  if(steel){
   V* x=shape[i].p;
   ex=unit(x[1]-x[0]+(x[7]-x[6]));
   ez=unit(cross(ex,x[2]-x[0]+(x[7]-x[5])));ey=cross(ez,ex);
  }
  int alive=0;V force={},moment={},center=shape[i].center();
  float peak=0;
  for(int q=0;q<4;q++){
   auto& pin=seams[id].joint[q];if(pin.damage>=1)continue;
   int u=corner(e.axis,q),v=u^mask;
   V *x=shape[i].p,*y=shape[j].p;
   if(!pass)pin.lambda={};
   V gap=(y[v]-x[u])*nearW-(y[u]-x[v])*offset;
   if(steel)gap=gap-ex*pin.plastic.x-ey*pin.plastic.y-ez*pin.plastic.z;
   float w=nearW*nearW*(a.inv[u]+b.inv[v])+offset*offset*(a.inv[v]+b.inv[u]);
   float compliance=options.detail.fatigue?soft/(1-.78f*pin.damage):soft;
   V inc=(gap-pin.lambda*compliance)*(1.f/(w+compliance));pin.lambda+=inc;
   x[u]+=inc*(a.inv[u]*nearW);x[v]+=inc*(-a.inv[v]*offset);
   y[v]+=inc*(-b.inv[v]*nearW);y[u]+=inc*(b.inv[u]*offset);
   if(last){
    V f=pin.lambda*(1.f/(dt*dt));V axis=unit(x[u]-x[v]);
    float axial=dot(f,axis);
    float normal=axial/(axial>0?6200.f:30000.f);
    float shear=len(f-axis*axial)/11500.f;
    float demand=root(normal*normal+shear*shear)/(e.capacity*options.strength);
    if(left==2||right==2){
     // Bond normal to the grain cleaves earlier. Break the symmetry
     // between four pins without time-dependent noise or camera state.
     float across=e.axis==0?.79f:axial>0?1.39f:1.08f;
     demand*=across*(.82f+.36f*rnd(id*31+q*139+3));
    }
    if(steel&&demand>.82f){
     float remaining=.085f*blockSide-len(pin.plastic);
     if(remaining>0){
      V flow=unit(f)*minv(remaining,dt*.47f*(demand-.82f));
      pin.plastic+=V{dot(flow,ex),dot(flow,ey),dot(flow,ez)};
      demand=.82f+(demand-.82f)*.72f;
     }
    }
    peak=maxv(peak,demand);
    double stored=options.adaptive()?pinEnergy(e,q,pin):0;
    if(options.fine()&&!options.detail.fatigue){if(demand>2.25f)pin.damage=1;}
    else if(demand>1)pin.damage+=dt*18.f*(demand-1)*(demand-1);
    if(options.detail.fatigue)pin.damage+=fatigueStep(demand,pin.damage,
      .5f*(laws[scene->surface[i].kind].creep+laws[scene->surface[j].kind].creep),dt);
    if(pin.damage>=1){
     pin.damage=1;debris.energy.fracture+=stored;
     if(!debris.scanning)debris.log.losePin(i,j,e.axis,q,debris.time);
     continue;
    }
    force+=f;moment+=cross(x[u]-center-axis*(blockSide*.5f),f);
   }
   alive++;
  }
  if(last){
   e.force=force;e.moment=moment;e.damage=1-alive*.25f;
   e.measure(unit(shape[j].center()-center),options.strength);e.demand=peak;
   if(!alive){expose(g,id);g.sever(id,*scene);}
  }
 }
 // Subdivide the deformed cell into 8 trilinear octants. Evaluate all
 // 28 local extension modes in each octant. The most damaged octants
 // lose stiffness first and receive higher fracture resolution.
 float localDamage(int i,float limit,BeamMaterial m){
  auto& s=shape[i];auto& c=debris.cells[i];float peak=0;
  V grid[27];
  for(int z=0;z<3;z++)for(int y=0;y<3;y++)for(int x=0;x<3;x++){
   V p={};for(int k=0;k<8;k++)p+=s.p[k]*(.125f*(k&1?x:2-x)*(k&2?y:2-y)*(k&4?z:2-z));
   grid[x+y*3+z*9]=p;
  }
  constexpr int offsets[]={0,1,3,4,9,10,12,13};
  for(int oct=0;oct<8;oct++){
   V* p=grid+offsets[oct];float stress=0;int k=0;
   for(int a=0;a<7;a++)for(int b=a+1;b<8;b++,k++){
    float strain=2*len(p[offsets[a]]-p[offsets[b]])/state[i].link[k].rest-1;
    stress=maxv(stress,ab(strain)/(limit*(strain>=0?m.stretch:m.crush)));
   }
   float hit=state[i].impact[oct]/debris.threshold(i);
   float load=maxv(stress,hit);peak=maxv(peak,load);
   float f=maxv(load-.8f,0.f);
   if(options.detail.fatigue)c.local[oct]=minv(1.f,c.local[oct]+dt*f*f*7);
   else c.local[oct]=clamp(f*.5f,0.f,1.f);
  }
  return peak;
 }
 void expose(Masonry& g,int id){
  if(debris.scanning)return;
  auto& e=g.joints[id];int face=e.axis*2;
  auto& t=debris.log.marks[e.a].face[face];if(t<=debris.time)return;
  t=float(debris.time);debris.log.marks[e.b].face[face+1]=t;
  debris.event(e.a,(shape[e.a].center()+shape[e.b].center())*.5f,e.direction(),.35f,CRACK);
 }
 void releaseCell(int i,Masonry& g,int broken){
  auto& s=shape[i];
  // Contact and fracture are independent of the mesh used to display
  // debris. Keep records for coarse nodal chips too, even at depth zero.
  if(!debris.scanning){
   for(int side=0;side<6;side++){
    int id=g.link[i][side];if(id<0)continue;
    auto& joint=g.joints[id];int other=joint.a==i?joint.b:joint.a;
    if(!debris.cells[other].retired&&len(s.center()-shape[other].center())<1.2f*pitch)
     debris.log.marks[other].rim[side^1]=debris.time;
    if(!joint.broken)expose(g,id);
   }
  }
  if(options.adaptive()){
   debris.energy.fracture+=strainEnergy(i);
   for(int id:g.link[i])if(id>=0&&!g.joints[id].broken)
    debris.energy.fracture+=seamEnergy(g,id);
  }
  fractures+=28-broken;s.broken=(NodeShape::rubble<<1)-1;
  g.separate(i,*scene);
 }
 // Plasticity and failure depend on the elastic strain after projection,
 // so increasing the number of iterations does not multiply damage.
 void finishCell(int i,Masonry& g){
  auto& s=shape[i];if(s.broken&NodeShape::rubble)return;
  auto& b=state[i];Surface mat=scene->surface[i];auto m=response[mat.kind];
  float limit=root(mat.hardness)*options.strength;
  auto& c=debris.cells[i];int kind=mat.kind;
  bool direct=c.direct>debris.threshold(i);
  float collision=c.peak,impact=maxv(c.peak,c.shock);
  // A blast splits fibres through differential velocity, not by
  // translating all eight nodes at the same speed.
  float cleavage=0;
  if(kind==2&&c.shock>0){
   for(int a=0;a<8;a++)for(int bit=2;bit<=4;bit*=2)if(!(a&bit))
    cleavage=maxv(cleavage,len(b.incoming[a]-b.incoming[a|bit]));
   collision=maxv(collision,cleavage);
   impact=maxv(collision,c.direct);
  }
  c.direct=0;
  float load=impact/debris.threshold(i);
  if(options.fine()&&options.detail.crumbs)c.wear+=laws[kind].wear*c.slide*dt*minv(1.f,c.peak)*.18f;
  if(impact>1.8f&&debris.time>=debris.log.marks[i].nextSound){
   debris.event(i,s.center(),{0,1,0},impact*.055f,c.slide>impact?SCRAPE:STRIKE);
   debris.log.marks[i].nextSound=debris.time+.05f;
  }
  c.peak=c.slide=c.shock=0;
  int k=0,broken=0,from=-1,to=-1;float peakDamage=0;bool unsafe=false;
  bool capacity=!debris.enabled||debris.room(8);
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
   if(kind==2){
    int span=x^y;
    float grain=span==1?.62f:(span&1)?1.05f:strain>=0?1.85f:1.24f;
    ratio*=grain*(.90f+.20f*rnd(157*i+31*k+7));
   }
   load=maxv(load,ratio);
   if(options.detail.fatigue)l.damage+=fatigueStep(ratio,l.damage,laws[kind].creep,dt);
   if(glazing(mat.kind)&&ratio>1.1f)l.damage=1;
   if(options.fine()&&!options.detail.fatigue){if(ratio>1.6f)l.damage=1;}
   else if(ratio>1)l.damage+=dt*42*(ratio-1)*(ratio-1);
   l.damage=minv(1.f,l.damage);
   if(l.damage>peakDamage){peakDamage=l.damage;from=x;to=y;}
   c.damage=maxv(c.damage,l.damage);
   if(capacity&&(ratio>3||l.damage>=1)){
    if(options.adaptive())debris.energy.fracture+=beamEnergy(i,k,length);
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
   if(options.adaptive())debris.energy.damping+=dot(b.v[y]-b.v[x],impulse)-.5*w*dot(impulse,impulse);
   b.v[x]+=impulse*b.inv[x];b.v[y]+=impulse*(-b.inv[y]);
  }
  c.risk=maxv(c.risk,maxv(load,c.damage));
  if(debris.enabled&&!c.refined&&(!options.detail.adaptive||c.risk>.83f)){
   c.refined=true;debris.refined++;
  }
  if(c.refined&&(load>.12f||broken)){
   float local=localDamage(i,limit,m);
   load=maxv(load,local*.72f);
  }
  c.damage=maxv(c.damage,maxv(c.wear,float(broken)/8.f));
  if(!debris.scanning)debris.log.mark(i,debris.time,s.center(),kind,peakDamage,from,to);
  // Detail selects the debris representation. A crushing impact is
  // allowed to destroy a cell even when fine fragments are disabled.
  bool crushed=direct||cleavage>debris.threshold(i)||(debris.enabled&&(c.wear>=1||load>=1.8f||impact>debris.threshold(i)));
  if(!capacity&&(crushed||c.damage>=1)){
   // No leaf slots remain. Release the cell as a coarse body so the
   // budget cannot turn the rest of the damaged wall into a rigid slab.
   if(!c.coarse&&crushed){
    c.coarse=true;debris.blocked++;
    for(int id:g.link[i])if(id>=0&&!g.joints[id].broken)expose(g,id);
    g.separate(i,*scene);
    for(float& inv:b.inv)inv=8.f/scene->kg[i];
   }
   return;
  }
  if(!broken&&!crushed)return;
  for(int a=0;a<7;a++)for(int z=a+1;z<8;z++)
   if(len(s.p[z]-s.p[a])>1.65f*len(NodeShape::corner(z)-NodeShape::corner(a)))unsafe=true;
  if(broken>=(glazing(mat.kind)?4:8)||unsafe||crushed){
   if(debris.enabled){
    if(!debris.retire(i,s,b.v,load,collision))return;
    if(c.wear>=1)debris.wearBreaks++;
   }
   releaseCell(i,g,broken);
   if(debris.enabled)return;
   // Centre the eight loose chips inside the old contact envelope.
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
 Hull hull[8*MAX_N];int head[BUCKETS],used;float span;
 float radius(int i)const{return shape[i].broken&NodeShape::rubble?chip:0;}
 void bounds(){
  used=0;span=1.2f;
  for(int i=0;i<n;i++){
   if(debris.cells[i].retired)continue;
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
  for(int j=0;j<8;j++)if(mask&(1<<j)){
   V change=shift*state[i].inv[j];
   shape[i].p[j]+=change;
   if(options.adaptive())contactStep[i][j]+=change;
  }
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
  if(approach<0){
   float speed=len(slide)/dt;
   debris.observe(a.i,-approach*x.inv/mobility,speed);
   debris.observe(b.i,-approach*y.inv/mobility,speed);
   if(!debris.scanning&&ma.kind==3&&mb.kind==3&&(-approach>1.5f||speed>1.5f)&&debris.time>=debris.log.marks[a.i].nextSound){
    debris.event(a.i,(a.c+b.c)*.5f,norm,(speed-approach)*.15f,SPARK);debris.log.marks[a.i].nextSound=debris.time+.042f;
   }
  }
  float depth=minv(best,.08f);
  if(approach<-.85f)depth=maxv(depth,minv(.08f,-bounce*approach*dt-dot(norm,rel)));
  // XPBD displacement divided by inverse mass and dt gives N·s
  // in solver coordinates. Do not include the tangential correction.
  float j=depth/(mobility*dt);
  debris.normalImpulse[a.i]+=j;debris.normalImpulse[b.i]+=j;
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
  if(debris.cells[i].retired)return;
  auto& b=state[i];auto& s=shape[i];float h=.004f+radius(i);
  auto surface=scene->surface[i];
  for(int k=0;k<8;k++){
   auto& p=s.p[k];if(b.inv[k]==0||p.y>=h)continue;
   V d=p-b.old[k];d.y=0;
   float bounce=clamp(options.restitution*surface.restitution/.24f,0.f,1.f);
   float lift=h-p.y;
   debris.normalImpulse[i]+=lift/(b.inv[k]*dt);
   debris.observe(i,maxv(0.f,-b.v[k].y),len(d)/dt);
   if(b.v[k].y<-.85f){b.impact[k]=-b.v[k].y;b.floorSpeed[k]=-bounce*b.v[k].y;}
   float slide=minv(1.f,options.friction*surface.friction/.58f*lift/maxv(len(d),1.e-7f));
   if(options.adaptive())contactStep[i][k]+=V{0,lift,0}-d*slide;
   p+=V{0,lift,0}-d*slide;
  }
 }
 bool advance(Masonry& g,Pool& pool,Particle* body,Pose* pose,int ticks=1){
  debris.substep+=ticks;
  debris.time=float(debris.substep)/options.clockHz();
  // Classic nodes release before projection. Nodes+ transfer the load
  // through intact seams first, then evaluate damage in finishCell.
  if(!options.adaptive())for(int i=0;i<n;i++)if(debris.cells[i].direct>0&&debris.cells[i].direct>debris.threshold(i)){
   for(int id:g.link[i])if(id>=0&&!g.joints[id].broken)expose(g,id);
   g.separate(i,*scene);
  }
  predict();
  int loops=options.passes()+options.iterations;
  for(int it=0;it<loops;it++){
   solveCells(pool,it);
   for(int k=0;k<g.count;k++)join(g,reverse?g.count-1-k:k,it==loops-1);
   if(it>=loops-options.iterations)contacts();
   for(int i=0;i<n;i++)floorContact(i);
  }
  for(int i=0;i<n;i++){
   if(debris.cells[i].retired)continue;
   auto& b=state[i];auto& s=shape[i];
   for(int k=0;k<8;k++){
    V p=s.p[k];if(!(dot(p,p)<1.e12f))return false;
    // Do not turn float rounding of a tiny free displacement into
    // artificial drag when increasing the frequency.
    b.v[k]=options.adaptive()?b.incoming[k]+(p-(b.old[k]+b.incoming[k]*dt))*(1.f/dt):
                             (p-b.old[k])*(1.f/dt);
   }
   // Apply restitution once after projection. A flat impact excites
   // translation of the lattice, a corner impact excites individual nodes.
   float speed=0,vy=0;int hits=0;
   for(int k=0;k<8;k++){if(b.floorSpeed[k]>0){speed+=b.floorSpeed[k];hits++;}vy+=b.v[k].y*.125f;}
   auto& changes=contactStep[i];
   if(options.adaptive()&&hits)for(int k=0;k<8;k++)changes[k].y-=b.v[k].y*dt;
   if(hits>=3&&!body[i].pinned&&!(s.broken&NodeShape::rubble)){
    float correction=maxv(0.f,speed/hits-vy);
    for(auto& velocity:b.v)velocity.y+=correction;
   }else for(int k=0;k<8;k++)if(b.floorSpeed[k]>0)
    b.v[k].y=maxv(b.v[k].y,b.floorSpeed[k]);
   if(options.adaptive()){
    // The contact and seam projections alternate. Intermediate velocities
    // are not physical states. Compute the net work once, using the mean
    // of the incoming and solved velocity for each nodal impulse.
    for(int k=0;k<8;k++){
     if(hits)changes[k].y+=b.v[k].y*dt;
     debris.energy.contacts-=scene->kg[i]/(16.*dt)*dot(changes[k],b.incoming[k]+b.v[k]);
    }
   }
   finishCell(i,g);
  }
  if(debris.enabled&&!debris.advance(*this,dt))return false;
  for(int i=0;i<n;i++){
   auto& b=state[i];auto& s=shape[i];
   auto& a=body[i];if((s.broken&NodeShape::rubble)||debris.cells[i].coarse)a.pinned=0;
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
