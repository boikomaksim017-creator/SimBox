#pragma once
#include "world.hpp"

// Persistent IDs survive parent replacement. Only live poses are written.
// Every binary edge chip or octree split adds at least one leaf. There
// can never be more internal nodes than leaves, even at mixed depths.
constexpr int maxLeaves=100000,maxPieces=2*maxLeaves;
struct ShardSample {int id;Pose pose;};
struct ShardTrack {
 struct Page {ShardSample* ram;u64 offset;int count;};
 Page pages[60001];RecordingFile disk;
 int frames,loaded[2],visible;bool seekWrite;
 u64 freeBytes,bytes,diskBytes;
 ShardSample buffer[2][maxLeaves],view[maxLeaves];
 int readFault;
 void truncate(int keep){
  while(frames>keep){
   auto& p=pages[--frames];u64 size=u64(p.count)*sizeof(ShardSample);
   if(p.ram){free(p.ram);freeBytes+=size;}else diskBytes-=size;
   bytes-=size;
  }
  visible=0;loaded[0]=loaded[1]=-1;seekWrite=disk.f!=nullptr;
 }
 void clear(){
  truncate(0);bytes=diskBytes=0;disk.close();
 }
 bool write(int count){
  if(frames>=60001||count>maxLeaves)return false;
  loaded[0]=-1; // capture reuses the even playback buffer
  auto& page=pages[frames];page={nullptr,diskBytes,count};
  u32 size=count*sizeof(ShardSample);
  if(size&&size<=freeBytes)page.ram=(ShardSample*)malloc(size);
  if(page.ram){
   memcpy(page.ram,buffer[0],size);freeBytes-=size;
  }else if(size){
   if(!disk.f&&!disk.open())return false;
   // A preview or checkpoint read moved the shared file cursor.
   // Resume at the logical tail, including after a truncated recording.
   if(seekWrite&&!disk.seek(diskBytes))return false;
   seekWrite=false;
   if(!disk.put(buffer[0],size))return false;
   diskBytes+=size;
  }
  bytes+=size;++frames;return true;
 }
 ShardSample* at(int frame){
  auto& p=pages[frame];if(p.ram)return p.ram;
  int i=frame&1;
  if(p.count&&loaded[i]!=frame){
   loaded[i]=-1;
   seekWrite=true;
   if(!disk.get(p.offset,buffer[i],p.count*sizeof(ShardSample))){readFault=frame;return nullptr;}
   loaded[i]=frame;
  }
  return buffer[i];
 }
 bool sample(double time,int hz){
  readFault=-1;visible=0;if(!frames)return true;
  double frame=replayFrame(time,hz,frames);int a=int(frame),b=minv(a+1,frames-1);
  auto x=at(a);if(!x)return false;
  if(frame==a){
   visible=pages[a].count;
   if(visible)memcpy(view,x,visible*sizeof(ShardSample));
   return true;
  }
  auto y=at(b);if(!y)return false;
  // Do not blend different generations across a topology change.
  for(int k=0,j=0;k<pages[a].count;k++){
   view[k]=x[k];while(j<pages[b].count&&y[j].id<x[k].id)j++;
   if(j<pages[b].count&&y[j].id==x[k].id)view[k].pose=blend(x[k].pose,y[j].pose,float(frame-a));
  }
  visible=pages[a].count;return true;
 }
};
enum ImpactType {CRACK,CRUSH,STRIKE,SCRAPE,SPARK,FASTENER_BREAK};
// A fastener uses its substep time and FastenerKind. Other cues use the
// fracture clock and the material index of the fragment.
struct ImpactCue {double time;V p,normal;float power;int kind,type;};
struct FractureLog {
 // Rigid and node recordings are mutually exclusive. Leave room for
 // every explicit joint without raising the node debris event budget.
 static constexpr int nodeLimit=65536,capacity=MAX_CONNECTIONS>nodeLimit?MAX_CONNECTIONS:nodeLimit;
 ImpactCue cues[capacity];int count,dropped;
 struct Marks {float cracks[4],face[6],rim[6],nextSound;int crackFaces;};
 Marks marks[MAX_N];
 // Four corner links per joint can fail on different substeps. Both
 // incident cells use the same tangent-axis order as NodeLattice::corner.
 float lost[MAX_N][6][4];
 void reset(int n){
  count=dropped=0;
  for(int i=0;i<n;i++){
   for(float& t:marks[i].cracks)t=1000;
   for(auto& side:lost[i])for(float& t:side)t=1000;
   for(float& t:marks[i].face)t=1000;
   for(float& t:marks[i].rim)t=1000;
   marks[i].nextSound=0;marks[i].crackFaces=0;
  }
 }
 int first(double time)const{
  int a=0,b=count;
  while(a<b){int m=(a+b)/2;if(cues[m].time<time)a=m+1;else b=m;}
  return a;
 }
 void add(double t,V p,V normal,float power,int kind,int type){
  if(count>=(type==FASTENER_BREAK?capacity:nodeLimit)){dropped++;return;}
  cues[count++]={t,p,normal,clamp(power,.03f,1.f),kind,type};
 }
 void mark(int i,float t,V p,int kind,float level,int x,int y){
  if(level<.30f||x<0)return;
  // Limit a surface mark to the faces intersected by the damaged strut.
  if(!marks[i].crackFaces){
   for(int a=0;a<3;a++)if(!((x^y)&(1<<a)))
    marks[i].crackFaces|=1<<(2*a+1-((x>>a)&1));
   // An internal diagonal terminates at the corner, not on all six faces.
   if(!marks[i].crackFaces)marks[i].crackFaces=1<<(5-(x>>2));
  }
  int k=clamp(int(4*level),0,3);
  if(marks[i].cracks[k]>t){
   if(marks[i].cracks[0]>t)add(t,p,{0,1,0},level,kind,CRACK);
   for(int a=0;a<=k;a++)marks[i].cracks[a]=minv(marks[i].cracks[a],t);
  }
 }
 float crack(int i,float time)const{
  float f=0;for(float t:marks[i].cracks)if(t<=time)f+=.25f;return f;
 }
 void losePin(int a,int b,int axis,int q,float time){
  lost[a][2*axis][q]=lost[b][2*axis+1][q]=time;
 }
 // Four 6-bit fade weights in one exactly representable float per face.
 // A complete tear or a shattered neighbour releases all four corners.
 int profile(int i,int face,float time)const{
  float all=minv(marks[i].face[face],marks[i].rim[face]);
  int bits=0;
  for(int q=0;q<4;q++){
   float age=time-minv(lost[i][face][q],all);
   bits|=int(63*clamp(60*age,0.f,1.f)+.5f)<<(6*q);
  }
  return bits;
 }
 int rim(int i,float time)const{
  int mask=0;for(int k=0;k<6;k++)if(marks[i].rim[k]<=time)mask|=1<<k;return mask;
 }
 int exposed(int i,float time)const{
  int mask=0;for(int k=0;k<6;k++)if(marks[i].face[k]<=time)mask|=1<<k;return mask;
 }
};
struct BreakLaw {float impact,wear,creep,roughness;};
// Peak normal speed in m/s at preset strength, abrasion, delayed damage,
// and internal roughness. Axial plasticity is solved in the node lattice.
constexpr BreakLaw laws[materialCount]={
 {12,.95f,.48f,.33f},{9,.78f,.42f,.23f},{13,.28f,.22f,.26f},{38,.06f,.08f,.10f},
 {5,.14f,.12f,.58f},{48,.03f,.05f,.09f},{15,.61f,.26f,.41f},{7,.32f,.33f,.45f},{12,.14f,.12f,.29f}
};
inline float fatigueStep(float ratio,float damage,float rate,float dt){
 float stress=maxv(0.f,ratio-.59f);
 return dt*rate*stress*stress*(1+2*damage);
}
inline Q deltaSpin(Q q,V omega,float dt){
 V a=omega*(dt*.5f),b={q.x,q.y,q.z},v=b+a*q.w+cross(a,b);
 return normalized({v.x,v.y,v.z,q.w-dot(a,b)});
}
// Energies are in kg * (solver unit / s)^2. Convert once for display.
// The residual includes projections, plastic flow and unmetered contacts.
// Never distribute it back into the velocities or call it fracture work.
struct EnergyBalance {
 double launch,charge,gravity,balls,solid,chips,elastic,fracture,air,damping,contacts,clipping;
 double deform,crush,surfaces;
 int clamps,steps,peakHz,retries;
 double residual()const{
  return launch+charge+gravity-balls-solid-chips-elastic-fracture-air-damping-contacts-clipping-deform-crush-surfaces;
 }
};
struct ShardWorld {
 float normalImpulse[MAX_N];
 EnergyBalance energy;
 struct Fragment {
  Pose pose,birthPose;int born,died;V v,spin,axis[3],half;
  void beginLife(int step){born=step;died=0;birthPose=pose;}
  void retireAt(int step){died=step;dead=true;}
  float mass,radius,peak,wear,age,slideWork,residual,compaction;
  int seed,cornerBit,wornCorner;
  int owner,level,next;bool dead;
  struct Point{float x,y;} edge[12];
  byte sides;
  float still;
  V restPoint;
  bool asleep()const{return still<0;}
  void wake(){still=0;}
  void observeFloor(float dt,float scale){
   if(asleep()){still+=dt;if(still>=0)wake();return;}
   // Only the permanent floor is an unconditional support. A shard
   // balancing on a movable object must continue to follow that object.
   float gap=pose.p.y-support({0,-1,0})-.004f;
   if(ab(gap)>.001f||len(v)*scale>.018f||len(spin)*radius*scale>.012f){
    wake();return;
   }
   if(!still)restPoint=pose.p;
   if(len(pose.p-restPoint)*scale>.00045f){wake();return;}
   still+=dt;
   if(still>=.5f){v=spin={};still=-2;}
  }
  V corner(int k)const{return axis[0]*edge[k].x+axis[1]*edge[k].y;}
  V angularMomentum()const{
   V L={};float h[]={half.x,half.y,half.z};
   for(int j=0;j<3;j++){
    float a=h[(j+1)%3],b=h[(j+2)%3];
    L+=axis[j]*(dot(axis[j],spin)*mass*(a*a+b*b)/3);
   }
   return L;
  }
  float support(V dir)const{
   if(!sides)return extent(dir);
   float h=0;
   for(int k=0;k<sides;k++)h=maxv(h,dot(dir,corner(k)));
   return h+half.z*ab(dot(dir,axis[2]));
  }
  float extent(V d)const{return ab(dot(d,axis[0]))*half.x+ab(dot(d,axis[1]))*half.y+ab(dot(d,axis[2]))*half.z;}
  V arm(V d)const{
   if(sides){
    float z=dot(d,axis[2]),best=-1.e20f;
    for(int k=0;k<sides;k++)best=maxv(best,dot(d,corner(k)));
    V point={};int count=0;
    for(int k=0;k<sides;k++)if(dot(d,corner(k))>=best-.0001f*radius){point+=corner(k);count++;}
    return point*(1.f/count)+axis[2]*(ab(z)<.0001f?0:z>0?half.z:-half.z);
   }
   // Centroid of the support feature. A face-on collision has no false torque.
   V arm={};float h[]={half.x,half.y,half.z};
   for(int k=0;k<3;k++){
    float s=dot(d,axis[k]);if(ab(s)>.045f)arm+=axis[k]*(s>0?h[k]:-h[k]);
   }
   return arm;
  }
  void axes(){
   axis[0]=rotate(pose.q,{1,0,0});axis[1]=rotate(pose.q,{0,1,0});axis[2]=rotate(pose.q,{0,0,1});
  }
  double kinetic()const{
   // Inertia about the three principal axes of a rectangular fragment.
   double spin2=0;
   float h[]={half.x,half.y,half.z};
   for(int k=0;k<3;k++){
    double w=dot(axis[k],spin);
    spin2+=w*w*(h[(k+1)%3]*h[(k+1)%3]+h[(k+2)%3]*h[(k+2)%3])/3.;
   }
   return .5*mass*(dot(v,v)+spin2);
  }
  V invI(V d)const{
   float a=half.x*half.x,b=half.y*half.y,c=half.z*half.z;
   return (axis[0]*(dot(d,axis[0])/(b+c))+axis[1]*(dot(d,axis[1])/(a+c))+axis[2]*(dot(d,axis[2])/(a+b)))*(3/mass);
  }
  float mobility(V r,V dir)const{
   V t=cross(r,dir);return 1/mass+dot(t,invI(t));
  }
  void kick(V r,V impulse){if(asleep()&&dot(impulse,impulse)>0)wake();v+=impulse*(1/mass);spin+=invI(cross(r,impulse));}
 } parts[maxPieces];
 struct Cell {
  float risk,peak,slide,wear,shock,damage,local[8],direct,compaction;bool refined,retired,coarse,localCut;int leaves,born;
  V sum,contact,normal;float patch,glassLoad;
 } cells[MAX_N];
 int used,live,hot,splits,secondary,chips,refined,blocked,deepest,wearBreaks,heads[BUCKETS];
 // Size bands avoid treating every fine contact as a half-block pair.
 struct Bin {int x,y,z,band,next;} bins[maxPieces];
 int substep,quota,reserve;float time;
 bool enabled,scanning;
 Options opt;const Scene* scene;
 ShardTrack track;FractureLog log;
 bool replaced(int id,double t)const{
  return cells[id].retired&&int(t*opt.clockHz()+1.e-8)>=cells[id].born;
 }
 void init(const Scene& src,Options settings,bool scan,bool retain=false){
  memset(normalImpulse,0,src.n*sizeof(float));
  energy={};scene=&src;opt=settings;time=0;substep=0;scanning=scan;enabled=settings.fine()&&!scan;
  used=live=hot=splits=secondary=chips=refined=blocked=deepest=wearBreaks=0;
  track.clear();log.reset(src.n);
  u64 budget=u64(settings.ramMB)*1048576,base=settings.bytes(src.n);
  track.freeBytes=(!settings.disk&&budget>base)?budget-base:0;
  for(int i=0;i<src.n;i++){
   auto& c=cells[i];float risk=retain?c.risk:0;c={};c.risk=risk;
   if(risk>.74f){hot++;c.refined=true;refined++;}
  }
  // Share the leaf budget across predicted damage sites. Without a survey
  // reserve room for multiple sites even if the first impact is extreme.
  int sites=minv(src.n,maxv(hot,int(2*root(float(src.n)))));
  int limit=settings.detail.limit;
  reserve=minv(sites,limit/16);
  quota=maxv(8,limit/maxv(sites,1));
  if(settings.detail.adaptive)quota=maxv(quota,8+7*maxv(0,settings.levels()-1));
 }
 // Poses are cached at the chosen recording rate. Birth/death steps
 // are exact, even for chips that split again before the next snapshot.
 bool sample(double t,int hz){
  if(!track.sample(t,hz))return false;
  if(!track.frames)return true;
  int a=int(replayFrame(t,hz,track.frames)),b=a+1;
  if(a<0||b>=track.frames)return true;
  int frequency=opt.clockHz();
  int left=int((long long)a*frequency/hz);
  int current=int(t*frequency+1.e-8);
  if(current<=left)return true;
  int count=0;
  for(int j=0;j<track.visible;j++){
   auto item=track.view[j];auto& p=parts[item.id];
   if(p.dead&&p.died<=current)continue;
   if(p.dead&&double(p.died)*hz<=double(b)*frequency){
    double span=double(p.died)/frequency-double(a)/hz;
    if(span>0)item.pose=blend(item.pose,p.pose,float((t-double(a)/hz)/span));
   }
   track.view[count++]=item;
  }
  int start=0,end=used;
  while(start<end){
   int m=(start+end)/2;if(parts[m].born<=left)start=m+1;else end=m;
  }
  auto next=track.at(b);if(!next)return false;
  int j=0;
  for(int id=start;id<used&&parts[id].born<=current;id++){
   auto& p=parts[id];if(p.dead&&p.died<=current)continue;
   while(j<track.pages[b].count&&next[j].id<id)j++;
   bool recorded=j<track.pages[b].count&&next[j].id==id;
   double birth=double(p.born)/frequency,until=recorded?double(b)/hz:double(p.died)/frequency;
   float f=until>birth?clamp(float((t-birth)/(until-birth)),0.f,1.f):0.f;
   if(count>=maxLeaves)return false;
   track.view[count++]={id,blend(p.birthPose,recorded?next[j].pose:p.pose,f)};
  }
  track.visible=count;return true;
 }
 int capture(){
  int count=0;
  for(int k=0;k<used;k++)if(!parts[k].dead)track.buffer[0][count++]={k,parts[k].pose};
  return count;
 }
 bool save(int before=0,float fraction=1){
  if(fraction>=1)return track.write(capture());
  for(int k=0;k<before;k++){
   auto& record=track.buffer[0][k];auto& a=parts[record.id];
   if(!a.dead)record.pose=blend(record.pose,a.pose,fraction);
  }
  return track.write(before);
 }
 float threshold(int i)const{
  auto m=scene->surface[i];return laws[m.kind].impact*root(m.hardness/palette[m.kind].paint.surface.hardness)*opt.strength;
 }
 void observe(int i,float impact,float slide){
  auto& c=cells[i];c.peak=maxv(c.peak,impact);c.slide=maxv(c.slide,slide);
 }
 void event(int i,V p,V n,float power,int type){
  if(opt.nodes&&!scanning)log.add(time,p,n,power,scene->surface[i].kind,type);
 }
 bool room(int cost)const{return live+cost<=opt.detail.limit&&used+cost+1<=maxPieces;}
 // Use the same cut for both neighbours. First split runs along X,
 // then finer levels shorten and subdivide individual splinters.
 static float cut(int k,int count,u32 seed){
  if(k==0)return -1;
  if(k==count)return 1;
  return (2.f*k+.72f*(rnd(seed+217*k)-.5f))/count-1;
 }
 #include "world_glass.hpp"
 void splitLayer(Fragment parent,float energy,const V* nodal,float release){
  int i=parent.owner,kind=scene->surface[i].kind,start=used;
  cells[i].leaves+=parent.level?7:8;
  if(parent.level){live--;splits++;}
  deepest=maxv(deepest,parent.level+1);
  bool directional=(kind==2||kind==3)&&!cells[i].localCut;
  u32 pattern=1237*i+97*start+29;
  int nx=2,ny=2,nz=2;
  if(!opt.nodes&&kind==5){
   nx=2;ny=parent.half.y>parent.half.z?4:1;nz=4/ny;
  }else if(!opt.nodes&&kind==2&&(!parent.level||parent.half.x<2.8f*maxv(parent.half.y,parent.half.z))){
   nx=1;
   if(parent.half.y>parent.half.z)ny=4;else nz=4;
  }else if(!opt.nodes&&glazing(kind)){
   // Cut thin slivers from the broad face, with fewer subdivisions
   // through very thin panes to avoid vanishingly small inertias.
   if(parent.half.z*3<minv(parent.half.x,parent.half.y)){
    nz=1;if(parent.half.x>parent.half.y)nx=4;else ny=4;
   }else if(!parent.level){
    nz=4;if(parent.half.x>parent.half.y)ny=1;else nx=1;
   }
  }else if(directional&&!parent.level){
   nx=1;
   if(rnd(pattern)<.5f)ny=4;else nz=4;
  }
  V mean={};
  for(int a=0;a<8;a++){
   V h=parent.half*.5f;
   V offset={a&1?h.x:-h.x,a&2?h.y:-h.y,a&4?h.z:-h.z};
   float fraction=.125f;
   V speed=nodal?nodal[a]:parent.v;
   if(!opt.nodes&&(kind==0||kind==1||kind==6)){
    // Three successive binary cuts. Resample the longest dimension
    // of each child, instead of inheriting the aspect ratio of a tile.
    // Addresses with a common prefix evaluate exactly the same plane.
    h=parent.half;offset={};fraction=1;
    u32 node=1;
    for(int bit=2;bit>=0;--bit){
     u32 key=pattern+node*857;
     float x=h.x*(.94f+.12f*rnd(key)),y=h.y*(.94f+.12f*rnd(key+1)),z=h.z*(.94f+.12f*rnd(key+2));
     int axis=x>=y&&x>=z?1:y>=z?2:3;
     float spread=kind==1?.18f:kind==6?.42f:.34f;
     float cut=.5f+spread*(rnd(key+3)-.5f);
     int upper=(a>>bit)&1;node=node*2+upper;
     float share=upper?1-cut:cut;
     V shrink=directionOf(axis)*(component(h,axis)*(1-share));
     offset+=shrink*(upper?1.f:-1.f);h=h-shrink;
     fraction*=share;
    }
   }else if(directional||!opt.nodes){
    int ix=a%nx,iy=a/nx%ny,iz=a/(nx*ny);
    V lo={cut(ix,nx,pattern+37),cut(iy,ny,pattern+89),cut(iz,nz,pattern+129)};
    V hi={cut(ix+1,nx,pattern+37),cut(iy+1,ny,pattern+89),cut(iz+1,nz,pattern+129)};
    // Stagger the split between growth layers. Neighbouring strips
    // share boundaries inside one layer, retaining its exact volume.
    if(!opt.nodes&&kind==2){
     if(ny>=nz){
      lo.y=cut(iy,ny,pattern+89+iz*613);hi.y=cut(iy+1,ny,pattern+89+iz*613);
     }else{
      lo.z=cut(iz,nz,pattern+129+iy*613);hi.z=cut(iz+1,nz,pattern+129+iy*613);
     }
    }
    V size=(hi-lo)*.5f,mid=(lo+hi)*.5f;
    fraction=size.x*size.y*size.z;
    h={size.x*parent.half.x,size.y*parent.half.y,size.z*parent.half.z};
    offset={mid.x*parent.half.x,mid.y*parent.half.y,mid.z*parent.half.z};
    if(nodal){
     speed={};
     for(int k=0;k<8;k++){
      float weight=(1+(k&1?mid.x:-mid.x))*(1+(k&2?mid.y:-mid.y))*(1+(k&4?mid.z:-mid.z))*.125f;
      speed+=nodal[k]*weight;
     }
    }
   }
   V r=rotate(parent.pose.q,offset);
   auto& f=parts[used++];live++;f={};f.seed=used-1;f.owner=i;f.level=parent.level+1;
   f.mass=parent.mass*fraction;f.pose={parent.pose.p+r,parent.pose.q};
   f.half=h;f.axes();f.radius=len(h);f.beginLife(substep);
   f.v=nodal?parent.v+(speed-parent.v)*.62f:parent.v+cross(parent.spin,r);
   f.spin=parent.spin;
   // Radial release of a small share of the energy lost in a hard
   // collision. Opposite children get paired impulses and torques.
   if(release>0){
    u32 seed=u32(i*4789+start*29+minv(a,7-a)*239);
    V axis=unit(V{rnd(seed)-.5f,rnd(seed+5)-.5f,rnd(seed+7)-.5f});
    float recoil=release*(.65f+.35f*rnd(seed+17));
    V eject=directional?unit(unit(r)+axis*.93f):unit(r);
    f.v+=eject*recoil;
    f.spin+=axis*((a<4?1.f:-1.f)*recoil*(directional?1.12f:.53f)/f.radius);
   }
   mean+=f.v*fraction;
  }
  for(int a=start;a<start+8;a++){
   auto& f=parts[a];f.v+=parent.v-mean;
   float local=nodal?cells[i].local[a-start]:0.f;
   f.residual=energy*.57f+minv(1.f,local)*.45f;
  }
 }
 bool canRefine(int owner,int cost)const{
  return cells[owner].leaves+cost<=quota&&live+cost<=opt.detail.limit-8*reserve;
 }
 void split(Fragment parent,float energy,const V* nodal=nullptr,float release=0){
  int start=used;
  splitLayer(parent,energy,nodal,release);
  // Keep the finest scale at the most damaged corner even if there
  // is not enough budget to refine the entire block to the next level.
  // A damage score is used only to choose resolution, never as a force.
  if(opt.detail.adaptive){
   int group=start;
   while(parts[group].level<opt.levels()&&room(7)&&canRefine(parent.owner,7)){
    int best=group;float score=0;
    for(int k=group;k<group+8;k++){
     float s=parts[k].residual*(.85f+.15f*rnd(k*117+29));
     if(s>score){score=s;best=k;}
    }
    if(score<1.05f)break;
    auto& f=parts[best];f.retireAt(substep);group=used;
    splitLayer(f,f.residual*1.25f,nullptr,0);
   }
  }
  // Spread the remainder breadth-first, skipping the priority path.
  for(int a=start;a<used;a++){
   auto& f=parts[a];if(f.dead||f.level>=opt.levels())continue;
   if(opt.detail.adaptive&&f.residual<1.05f+.48f*rnd(a*117+29))continue;
   if(!room(7)){blocked++;break;}
   if(!canRefine(f.owner,7))break;
   f.retireAt(substep);splitLayer(f,f.residual,nullptr,0);
  }
 }
 bool retire(int i,NodeShape& s,const V* velocities,float load,float impact=0,bool local=false){
  if(!room(8)){blocked++;return false;}
  auto& c=cells[i];c.retired=true;if(reserve)reserve--;
  Fragment root={};root.pose.p=s.center();root.mass=scene->kg[i];root.owner=i;
  root.half={.296f,.296f,.296f};
  V x={},y={};
  for(int a=0;a<8;a++){
   x+=s.p[a]*(a&1?1.f:-1.f);y+=s.p[a]*(a&2?1.f:-1.f);
   root.v+=velocities[a]*.125f;
  }
  x=unit(x);V z=unit(cross(x,y));y=cross(z,x);
  // Recover the deformed parent's orthonormal frame even near a half turn.
  float tr=x.x+y.y+z.z;
  if(tr>0)root.pose.q=normalized({y.z-z.y,z.x-x.z,x.y-y.x,1+tr});
  else if(x.x>y.y&&x.x>z.z)root.pose.q=normalized({1+x.x-y.y-z.z,y.x+x.y,z.x+x.z,y.z-z.y});
  else if(y.y>z.z)root.pose.q=normalized({x.y+y.x,1+y.y-x.x-z.z,z.y+y.z,z.x-x.z});
  else root.pose.q=normalized({x.z+z.x,y.z+z.y,1+z.z-x.x-y.y,x.y-y.x});
  for(int k=0;k<8;k++)root.spin+=cross(s.p[k]-root.pose.p,velocities[k]-root.v)*(.25f/(blockSide*blockSide));
  float loss=1.f-clamp(opt.restitution*scene->surface[i].restitution/.24f,0.f,1.f);
  float release=loss*minv(3.f,impact*.32f*laws[scene->surface[i].kind].roughness);
  if(scene->surface[i].kind==3)release=maxv(release,minv(2.4f,loss*load*.64f));
  if(local){c.localCut=true;splitLayer(root,0,nullptr,0);}
  else split(root,load,velocities,release);
  event(i,root.pose.p,{0,1,0},.6f*load,CRUSH);return true;
 }
 // A glancing scrape may release one corner before the whole fragment
 // fails. Allocate two new IDs: seeking backwards restores the old surface.
 void spall(Fragment& a){
  int delta=minv(2,opt.levels()-a.level);
  if(delta<=0||!room(1)||!canRefine(a.owner,1))return;
  cells[a.owner].leaves++;
  float scale=1.f/(1<<delta),fraction=scale*scale*scale;
  auto& core=parts[used++];auto& flake=parts[used++];
  core=flake=a;a.retireAt(substep);live++;chips++;
  core.wear=core.slideWork=flake.wear=flake.slideWork=0;
  core.cornerBit=1<<a.wornCorner;
  flake.cornerBit=0;flake.level+=delta;flake.age=0;flake.seed=used-1;
  deepest=maxv(deepest,flake.level);
  flake.mass*=fraction;core.mass-=flake.mass;
  flake.half=flake.half*scale;flake.radius=len(flake.half);
  V edge=NodeShape::corner(a.wornCorner)*(2/blockSide);
  V offset={edge.x*a.half.x,edge.y*a.half.y,edge.z*a.half.z};
  // Separate along a lateral axis to keep a chip from being born in the
  // floor. Offset the core in proportion to the mass removed.
  int side=ab(a.axis[0].y)<ab(a.axis[2].y)?0:2;
  float lateral=side==0?offset.x:offset.z;
  V drift=rotate(a.pose.q,offset)*(1-scale)+a.axis[side]*(2*scale*lateral);
  if(a.pose.p.y+drift.y*(1-fraction)<flake.extent({0,1,0})+.004f)
   drift.y=(flake.extent({0,1,0})+.004f-a.pose.p.y)/(1-fraction);
  V v=cross(a.spin,drift)+unit(drift)*minv(1.f,a.slideWork*2);
  core.pose.p+=drift*(-fraction);flake.pose.p+=drift*(1-fraction);
  core.v+=v*(-fraction);flake.v+=v*(1-fraction);
  core.beginLife(substep);flake.beginLife(substep);
  event(a.owner,flake.pose.p,unit(drift),.26f,SCRAPE);
 }
 // Impulse at the contact patch. The opposite impulse is applied to
 // another fragment, a weighted set of live nodes, or the immovable floor.
 template<class Target>
 void resolve(Fragment& a,V n,float depth,V ra,V vb,float wb,Surface mb,Target& target,int other=-1,float* dissipated=nullptr){
  Surface ma=scene->surface[a.owner];
  float wa=1/a.mass;
  V relative=a.v+cross(a.spin,ra)-vb;
  float approach=-dot(relative,n);
  V fix=n*(minv(depth,.45f*a.radius)*.86f/(wa+wb));
  a.pose.p+=fix*wa;
  V impulse={};
  if(approach>0){
   float restitution=approach<.75f?0:clamp(opt.restitution*(ma.restitution+mb.restitution)/.48f,0.f,.85f);
   float j=(1+restitution)*approach/(a.mobility(ra,n)+target.angular(n));
   impulse=n*j;
   V slide=relative+n*approach;float speed=len(slide);
   if(speed>.0001f){
    V t=slide*(1/speed);
    float mu=opt.friction*(ma.friction+mb.friction)/1.16f;
    float jt=minv(mu*j,speed/(a.mobility(ra,t)+target.angular(t)));
    impulse+=t*(-jt);
    if(opt.detail.crumbs&&speed>1.f){
     float wear=jt*speed*wa*.018f*laws[ma.kind].wear;
     a.wear+=wear;a.slideWork+=wear;
     V leading=ra+t*(.24f*a.radius);
     a.wornCorner=(dot(leading,a.axis[0])>0?1:0)|(dot(leading,a.axis[1])>0?2:0)|(dot(leading,a.axis[2])>0?4:0);
    }
   }
   if(opt.adaptive()||!opt.nodes){
    V t=cross(ra,impulse);
    double work=dot(relative,impulse)+.5*(dot(impulse,impulse)*wa+dot(t,a.invI(t)));
    if(dot(impulse,impulse)>0)work+=.5*dot(impulse,impulse)*target.angular(unit(impulse));
    // A diagonal rotational inertia couples the normal and friction
    // impulses. Shorten the pair together if it would create energy.
    if((opt.local()||!opt.nodes)&&work>0){
     double linear=dot(relative,impulse);
     double quad=work-linear;
     float scale=quad>0?clamp(float(-linear/quad)*.99f,0.f,1.f):0.f;
     impulse=impulse*scale;j*=scale;work=scale*(linear+scale*quad);
    }
    if(dissipated)*dissipated=float(maxv(0.,-work));
    energy.contacts-=work;
   }
   if(a.owner!=other){
    normalImpulse[a.owner]+=j;
    if(other>=0)normalImpulse[other]+=j;
   }
   a.kick(ra,impulse);
   a.peak=maxv(a.peak,j*wa);
   if(approach>2.2f&&time>=log.marks[a.owner].nextSound){
    int type=ma.kind==3&&mb.kind==3?SPARK:speed>approach?SCRAPE:STRIKE;
    event(a.owner,a.pose.p+ra,n,approach*.038f,type);log.marks[a.owner].nextSound=time+.04f;
   }
  }
  target.react(fix*(-1),impulse*(-1));
 }
 void ground(Fragment& a){
  V up={0,1,0};float depth=a.support({0,-1,0})+.004f-a.pose.p.y;if(depth<=0)return;
  struct Floor {
   float angular(V)const{return 0;}
   void react(V,V){}
  } floor;
  resolve(a,up,depth,a.arm({0,-1,0}),{},0,palette[0].paint.surface,floor);
  if(len(a.v)<.18f&&len(a.spin)*a.radius<.15f){a.spin=a.spin*.86f;a.v=a.v*.90f;}
 }
 static bool fragmentOverlap(const Fragment& a,const Fragment& b,V& normal,float& overlap){
  V delta=a.pose.p-b.pose.p;float radius=a.radius+b.radius;
  if(dot(delta,delta)>=radius*radius)return false;
  overlap=1.e20f;normal={};
  auto axis=[&](V d){
   float r=dot(d,d);if(r<1.e-7f)return true;d=d*(1/root(r));
   float s=dot(d,delta),o=a.extent(d)+b.extent(d)-ab(s);
   if(a.sides||b.sides){
    V back=d*(-1);
    float pos=a.support(back)+b.support(d)-s,neg=a.support(d)+b.support(back)+s;
    s=pos<neg?1.f:-1.f;o=minv(pos,neg);
   }
   if(o<=0)return false;
   if(o<overlap){overlap=o;normal=s<0?d*(-1):d;}return true;
  };
  if(a.sides||b.sides){
   if(!axis(a.axis[2])||!axis(b.axis[2]))return false;
   auto faces=[&](const Fragment& f){
    if(!f.sides)return axis(f.axis[0])&&axis(f.axis[1]);
    for(int j=0;j<f.sides;j++)
     if(!axis(cross(f.axis[2],f.corner((j+1)%f.sides)-f.corner(j))))return false;
    return true;
   };
   if(!faces(a)||!faces(b))return false;
   auto dir=[](const Fragment& f,int j){
    return !f.sides?f.axis[j]:j==f.sides?f.axis[2]:unit(f.corner((j+1)%f.sides)-f.corner(j));
   };
   for(int j=0;j<(a.sides?a.sides+1:3);j++)for(int k=0;k<(b.sides?b.sides+1:3);k++)
    if(!axis(cross(dir(a,j),dir(b,k))))return false;
  }else{
   for(int i=0;i<3;i++)if(!axis(a.axis[i])||!axis(b.axis[i]))return false;
   for(V x:a.axis)for(V y:b.axis)if(!axis(cross(x,y)))return false;
  }
  return true;
 }
 void collide(Fragment& a,Fragment& b){
  if(a.asleep()&&b.asleep())return;
  V normal;float overlap;
  if(!fragmentOverlap(a,b,normal,overlap))return;
  if(a.asleep()||b.asleep()){a.wake();b.wake();}
  V ra=a.arm(normal*(-1)),rb=b.arm(normal);
  // A common contact point limits artificial torque on glancing impacts.
  V point=(a.pose.p+ra+b.pose.p+rb)*.5f;
  ra=point-a.pose.p;rb=point-b.pose.p;
  struct Other {
   Fragment& b;V r;
   float angular(V d)const{return b.mobility(r,d);}
   void react(V fix,V j){
    b.pose.p+=fix*(1/b.mass);b.kick(r,j);b.peak=maxv(b.peak,len(j)/b.mass);
   }
  } target{b,rb};
  resolve(a,normal,overlap,ra,b.v+cross(b.spin,rb),1/b.mass,scene->surface[b.owner],target,b.owner);
 }
 template<class Lattice,class Hull>
 void touch(Fragment& a,Lattice& world,const Hull& box){
  if(cells[box.i].retired)return;
  V d=a.pose.p-box.c;
  if(ab(d.x)>box.hi.x-box.c.x+a.radius||ab(d.y)>box.hi.y-box.c.y+a.radius||
     ab(d.z)>box.hi.z-box.c.z+a.radius)return;
  float best=10;V normal={};
  auto axis=[&](V u){
   float r=dot(u,u);if(r<1.e-7f)return true;
   u=u*((dot(d,u)<0?-1.f:1.f)/root(r));
   float depth=world.support(box,u)-dot(a.pose.p,u)+a.extent(u);
   if(depth<=0)return false;
   if(depth<best){best=depth;normal=u;}return true;
  };
  for(int j=0;j<3;j++)
   if(!axis(cross(box.axis[(j+1)%3],box.axis[(j+2)%3]))||!axis(a.axis[j]))return;
  for(V x:a.axis)for(V y:box.axis)if(!axis(cross(x,y)))return;
  auto f=world.feature(box,normal);
  struct Nodes {
   Lattice& lattice;int id;decltype(f) contact;
   float angular(V)const{return contact.inv;}
   void react(V fix,V j){
    lattice.correct(id,contact.mask,fix*contact.share);
    auto& b=lattice.state[id];
    for(int k=0;k<8;k++)if(contact.mask&(1<<k))b.v[k]+=j*(contact.share*b.inv[k]);
   }
  } target{world,box.i,f};
  V before=a.v;
  resolve(a,normal,best,a.arm(normal*(-1)),f.velocity,f.inv,scene->surface[box.i],target,box.i);
  float load=len(a.v-before)*a.mass/scene->kg[box.i];observe(box.i,load,0);
 }
 void impulse(V center,V dir,float radius,float power,bool shot){
  for(int k=0;k<used;k++){
   auto& f=parts[k];if(f.dead)continue;
   V d=f.pose.p-center;float p=power*maxv(0.f,1.f-len(d)/radius)*blockKg/scene->kg[f.owner];
   V dv=(shot?dir*.8f+unit(d)*.38f:unit(d)+V{0,.32f,0})*p;
   f.kick(f.arm(unit(d)*(-1)),dv*f.mass);f.peak=maxv(f.peak,len(dv));
  }
 }
 template<class Lattice> bool advance(Lattice& world,float dt){
  if(!live)return true;
  int sub=1;float span=.01f;bool sleepers=false;
  for(int k=0;k<used;k++)if(!parts[k].dead){
   auto& a=parts[k];span=maxv(span,2.01f*a.radius);
   if constexpr(requires{world.sleepDisabled;})
    if(world.sleepDisabled||world.trial)a.wake();
   sleepers|=a.asleep();
   if(opt.adaptive()||!opt.nodes){
    float step=opt.nodes?.65f*a.radius:maxv(.12f*a.radius,minv(a.half.x,minv(a.half.y,a.half.z)));
    float demand=maxv(len(a.v)*dt/step,len(a.spin)*dt/.6f);
    sub=maxv(sub,1+int(minv(63.f,demand)));
   }else sub=maxv(sub,clamp(1+int(minv(7.f,len(a.v)*dt/(.65f*a.radius))),1,8));
  }
  constexpr int bands=9;
  int first[bands];memset(first,255,sizeof(first));
  if(opt.local())for(int k=used-1;k>=0;k--)if(!parts[k].dead){
   int b=0;
   while(b+1<bands&&2.01f*parts[k].radius<=span/(2<<b))b++;
   bins[k].band=b;bins[k].next=first[b];first[b]=k;
  }
  float h=dt/sub;
  for(int s=0;s<sub;s++){
   for(int k=0;k<used;k++){
    auto& a=parts[k];if(a.dead)continue;
    a.age+=h;
    if(a.asleep()){normalImpulse[a.owner]+=a.mass*opt.gravity*h;continue;}
    a.v.y-=opt.gravity*h;
    float spinDrag=1.f/(1+(.08f/.12f)*opt.airDrag()*h);
    double before=opt.adaptive()?a.kinetic():0;
    a.v=a.v*(1.f/(1+opt.airDrag()*h));
    if(opt.adaptive()){
     a.spin=a.spin*spinDrag;
     double after=a.kinetic();energy.air+=before-after;
     if(len(a.v)*h>.8f*a.radius||len(a.spin)*h>.7f){
      a.v=a.v*minv(1.f,.8f*a.radius/maxv(1.e-8f,len(a.v)*h));
      a.spin=a.spin*minv(1.f,.7f/maxv(1.e-8f,len(a.spin)*h));
      energy.clipping+=after-a.kinetic();energy.clamps++;
     }
    }else{
     a.v=a.v*minv(1.f,.8f*a.radius/maxv(1.e-8f,len(a.v)*h));
     a.spin=a.spin*minv(spinDrag,.7f/maxv(1.e-8f,len(a.spin)*h));
    }
    a.pose.p+=a.v*h;a.pose.q=deltaSpin(a.pose.q,a.spin,h);a.axes();
    if(!(dot(a.pose.p,a.pose.p)<1.e10f))return false;
   }
   for(int iter=0;iter<opt.iterations;iter++){
    memset(heads,255,sizeof(heads));
    // Put stationary shards in the grid first. Only the moving shards
    // need a 27-cell query. Remember membership for this sweep because
    // a collision can wake a later shard already linked into the grid.
    if(sleepers)for(int k=0;k<used;k++){
     auto& a=parts[k];
     if(!a.dead&&a.asleep()&&!s&&!iter){
      if constexpr(requires{world.shardContact(*this,a);})world.shardContact(*this,a);
     }
     bins[k].band=!a.dead&&a.asleep();
     if(!bins[k].band)continue;
     int id=bucket(fl(a.pose.p.x/span),fl(a.pose.p.y/span),fl(a.pose.p.z/span));
     a.next=heads[id];heads[id]=k;
    }
    // Insert coarse first. Each fine leaf queries its own band and
    // every coarser one. A pair is tested only once per iteration.
    for(int b=0;b<(opt.local()?bands:1);b++)
    for(int k=opt.local()?first[b]:0;k>=0&&k<used;k=opt.local()?bins[k].next:k+1){
     auto& a=parts[k];if(a.dead||(sleepers&&bins[k].band))continue;
     auto near=[&](float size,auto each){
      int i=fl(a.pose.p.x/size),j=fl(a.pose.p.y/size),l=fl(a.pose.p.z/size);
      for(int x=i-1;x<=i+1;x++)for(int y=j-1;y<=j+1;y++)for(int z=l-1;z<=l+1;z++)each(x,y,z);
     };
     if(opt.local()){
      for(int r=0;r<=b;r++)if(first[r]>=0){
       float scale=(1<<r)/span,pad=.5f+a.radius*scale;
       V p=a.pose.p*scale;
       for(int x=fl(p.x-pad);x<=fl(p.x+pad);x++)
       for(int y=fl(p.y-pad);y<=fl(p.y+pad);y++)
       for(int z=fl(p.z-pad);z<=fl(p.z+pad);z++){
        for(int j=heads[bucket(x,y,z)^r];j>=0;j=parts[j].next){
         auto& loc=bins[j];
         if(loc.band==r&&loc.x==x&&loc.y==y&&loc.z==z)collide(a,parts[j]);
        }
       }
      }
      V p=a.pose.p*(float(1<<b)/span);auto& loc=bins[k];
      loc.x=fl(p.x);loc.y=fl(p.y);loc.z=fl(p.z);
      int hash=bucket(loc.x,loc.y,loc.z)^b;
      a.next=heads[hash];heads[hash]=k;
     }else{
      near(span,[&](int x,int y,int z){
       for(int j=heads[bucket(x,y,z)];j>=0;j=parts[j].next){
        auto& b=parts[j];V p=b.pose.p;
        if(fl(p.x/span)==x&&fl(p.y/span)==y&&fl(p.z/span)==z)collide(a,b);
       }
      });
      int id=bucket(fl(a.pose.p.x/span),fl(a.pose.p.y/span),fl(a.pose.p.z/span));
      a.next=heads[id];heads[id]=k;
     }
     if constexpr(requires{world.shardContact(*this,a);})world.shardContact(*this,a);
     else if(world.used)near(world.span,[&](int x,int y,int z){
      for(int j=world.head[bucket(x,y,z)];j>=0;j=world.hull[j].next){
       auto& b=world.hull[j];if(b.x==x&&b.y==y&&b.z==z)touch(a,world,b);
      }
     });
     if(!a.asleep())ground(a);
    }
   }
  }
  int end=used;
  for(int k=0;k<end;k++){
   auto& a=parts[k];if(a.dead)continue;
   if constexpr(requires{world.sleepDisabled;})
    if(!world.sleepDisabled&&!world.trial)a.observeFloor(dt,opt.unitScale);
   float load=a.peak/(threshold(a.owner)*(.9f+.16f*a.level));
   float release=minv(1.f,a.peak*.12f*laws[scene->surface[a.owner].kind].roughness);a.peak=0;
   if(opt.detail.fatigue)a.wear+=.1f*load*load;
   if(!opt.nodes||cells[a.owner].localCut||!opt.detail.secondary||a.age<dt*.95f||a.level>=opt.levels())continue;
   if(load<1.f&&a.wear<1){
    if(opt.detail.crumbs&&a.slideWork>.11f&&!a.cornerBit){
     if(room(1))spall(a);else {blocked++;a.slideWork=0;}
    }
    continue;
   }
   if(!room(7)){if(load>=1.f)blocked++;continue;}
   if(!canRefine(a.owner,7))continue;
   if(a.wear>=1)wearBreaks++;
   secondary++;
   a.retireAt(substep);split(a,load,nullptr,release);event(a.owner,a.pose.p,{0,1,0},load*.34f,CRUSH);
  }
  // Keep the retired source pose at its mass centroid for inspection.
  for(int i=0;i<scene->n;i++)if(cells[i].retired)cells[i].sum={};
  for(int j=0;j<used;j++)if(!parts[j].dead){
   auto& a=parts[j];cells[a.owner].sum+=a.pose.p*(a.mass/scene->kg[a.owner]);
  }
  if constexpr(requires{world.shape[0].p;})
   for(int i=0;i<scene->n;i++)if(cells[i].retired)
    for(V& p:world.shape[i].p)p=cells[i].sum;
  return true;
 }
};
