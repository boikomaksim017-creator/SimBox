#pragma once
// Solver lengths, velocities and impulses use scene units. Convert once
// to SI when sealing a replay frame. This observer never writes to the solver.
struct ProbeTrack {
 float held[MAX_N],integrated[MAX_N],compression[MAX_N],transferred[MAX_N];
 int patch[MAX_CONNECTIONS];
 float push[MAX_CONNECTIONS];
 Probe sample[MAX_N];
 float staticRate[MAX_N];
 // Convert patch forces to equivalent impulses on the reference area.
 // This keeps the existing integration, sleep and SI conversion common.
 void supports(const Scene& scene,const LoadPath& loads,const FrameRest& rest,float u){
  memset(staticRate,0,scene.n*sizeof(float));
  if(!rest.enabled)return;
  for(int i=0;i<scene.n;i++)if(rest.active(i)){
   const auto& r=loads.item[i];
   float floorArea=0;
   if(r.ground>0)loads.patches(i,-1,[&](const FacePatch& f){floorArea+=f.area;});
   float peak=floorArea>0?float(r.ground)/floorArea:0;
   for(int k=r.begin;k<r.end;k++){
    const auto& e=loads.links[k];
    if(e.force<=0||e.area<=0)continue;
    float q=float(e.force)/e.area;
    peak=maxv(peak,q);
    staticRate[e.below]=maxv(staticRate[e.below],q);
   }
   staticRate[i]=maxv(staticRate[i],peak);
  }
  for(int i=0;i<scene.n;i++)if(rest.active(i))
   staticRate[i]=staticRate[i]>0?staticRate[i]*area(scene,i)/(u*u*u):rest.force[i];
 }
 float contact(const Scene& s,int i,const Particle& p,float u,float impact,float patches)const{
  if(p.form!=CUBOID||p.sections)return impact+patches*area(s,i)/(u*u);
  float footprint=BearingSolver::faceArea(p,{0,1,0});
  return (patches+impact/maxv(footprint,1.e-8f))*area(s,i)/(u*u);
 }

 static double rigidEnergy(const Particle& a){
  Axis w=a.omega;
  double spin=product(w,w)/(a.form==SPHERE?28.5336:17.12);
  if(a.form==SPHERE&&primitiveHalf(&a)!=.296f)spin=product(w,w)*.4*primitiveHalf(&a)*primitiveHalf(&a);
  if(a.sections||a.form==MITRE_FORM){
   Axis p=a.diagonal,q=a.offDiagonal;
   double x=product(w,a.axis[0]),y=product(w,a.axis[1]),z=product(w,a.axis[2]);
   spin=p.x*x*x+p.y*y*y+p.z*z*z+2*(q.x*x*y+q.y*x*z+q.z*y*z);
  }else if(a.form==CUBOID){
   spin=0;
   for(int k=0;k<3;k++){
    double u=boxSize(&a,(k+1)%3),v=boxSize(&a,(k+2)%3),speed=product(w,a.axis[k]);
    spin+=(u*u+v*v)*speed*speed/3.;
   }
  }else if(prismForm(a.form)){
   // Reciprocal principal coefficients of inverseTurn in contact.h.
   double x=product(w,prismAxis(&a,0)),y=product(w,prismAxis(&a,1)),z=product(w,prismAxis(&a,2));
   spin=4.f*primitiveHalf(&a)*primitiveHalf(&a)*(x*x/7.2+y*y/8.+z*z*7./72.);
  }
  return .5*a.kg*(a.vx*a.vx+a.vy*a.vy+a.vz*a.vz+spin);
 }
 static float area(const Scene& scene,int i){
  // Reference area for a cuboid is its initial XZ footprint.
  if(scene.form[i]==CUBOID){
   V size=scene.span[i]*scene.dims.unit();return size.x*size.z;
  }
  float edge=scene.side(i)*scene.dims.unit();
  return edge*edge*(scene.form[i]==SPHERE?.7853981634f:1.f);
 }
 void reset(const Scene& scene,const Connections& links){
  int n=scene.n;
  memset(integrated,0,n*sizeof(float));
  memset(transferred,0,n*sizeof(float));
  memset(sample,0,n*sizeof(Probe));
  // A layer and several fasteners can share a single patch. Index the
  // unordered body pairs once, after flexible members have been split.
  constexpr int slots=4096;
  int head[slots];memset(head,255,sizeof(head));
  auto pair=[](Connection c){return minv(c.a,c.b)*MAX_N+maxv(c.a,c.b);};
  for(int k=0;k<links.firstCut;k++){
   if(tetherJoint(scene.joints[k].kind))continue;
   int id=pair(scene.joints[k]);
   auto& bucket=head[hash32(id)%slots];
   int j=bucket;
   while(j>=0&&pair(scene.joints[j])!=id)j=patch[j];
   if(j<0){patch[k]=bucket;bucket=k;}
   else patch[k]=j;
  }
  // Only representatives were chained in the buckets.
  for(int j:head)while(j>=0){int next=patch[j];patch[j]=j;j=next;}
 }
 // Intact sections and bonded faces bypass ordinary collision response.
 // Observe only the impulses accepted after the solver's last retry, before
 // updating the body axes. Demand in kN also includes tension and moments.
 void transmitted(const Scene& scene,const Connections& links,const Particle* body){
  if(links.broken==scene.jointCount)return;
  memset(compression,0,scene.n*sizeof(float));
  float unit=scene.dims.unit();
  bool local=links.typed||links.firstCut<scene.jointCount;
  memset(push,0,links.firstCut*sizeof(float));
  for(int k=0;k<links.firstCut;k++)if(links.brokenAt[k]<0){
   if(tetherJoint(scene.joints[k].kind))continue;
   // The all-weld rigid solver reports world vectors, the coupled
   // solver reports them in A's frame. The face normal points A to B.
   V impulse=links.impulse[k].x;
   if(!local)impulse=Connections::local(body[scene.joints[k].a],impulse);
   push[patch[k]]-=dot(impulse,links.seam[k].normal);
  }
  for(int k=0;k<scene.jointCount;k++){
   auto c=scene.joints[k];
   float value;
   if(k>=links.firstCut){
    if(links.brokenAt[k]>=0)continue;
    // Internal cuts run from the negative end toward the positive end
    // of the member's local axis. Exclude voids of hollow profiles.
    const auto& section=links.section[k];
    value=-component(links.impulse[k].x,section.along)/section.areaSI;
   }else{
    if(push[k]<=0)continue;
    value=push[k]/(links.seam[k].area*unit*unit);
   }
   compression[c.a]=maxv(compression[c.a],value);
   compression[c.b]=maxv(compression[c.b],value);
  }
  // Keep the equivalent impulse on the probe's reference area. Each
  // substep contributes once, even in a column loaded at both ends.
  for(int i=0;i<scene.n;i++)if(compression[i]>0)
   transferred[i]+=compression[i]*area(scene,i);
 }
 void forces(const Scene& scene,const Options& opt,const Masonry& graph,const Particle* body,
             const NodeLattice& lattice,float dt,float fraction,bool seal,float frozen=0,const bool* asleep=nullptr){
  int n=scene.n;
  memset(compression,0,n*sizeof(float));
  for(int k=0;k<graph.count;k++){
   const auto& j=graph.joints[k];if(j.broken)continue;
   compression[j.a]=maxv(compression[j.a],j.compression);
   compression[j.b]=maxv(compression[j.b],j.compression);
  }
  for(int i=0;i<n;i++){
   // Avoid counting the same transmitted load at two opposite faces.
   bool anchored=body[i].pinned==1;
   if(opt.nodes){
    anchored=false;
    if(!lattice.debris.cells[i].retired)
     for(float inv:lattice.state[i].inv)if(inv==0){anchored=true;break;}
   }
   float support=anchored?scene.kg[i]*opt.gravity:0;
   float step=maxv(lattice.debris.normalImpulse[i],maxv(compression[i],support)*dt);
   step=maxv(step,transferred[i]);transferred[i]=0;
   // Keep the last equilibrium reaction during sleep, including the
   // skipped fraction of a tick when a projectile wakes the structure.
   if(frozen==1||(asleep&&asleep[i]))step=held[i];
   else if(frozen>0)step+=frozen*held[i];
   else held[i]=step;
   integrated[i]+=fraction*step;
   if(seal){
    sample[i].pascals=integrated[i]*opt.unitScale*opt.rate/area(scene,i);
    integrated[i]=step*(1-fraction);
   }
  }
 }
 void energyAt(const Scene& scene,const Options& opt,const Particle* body,const NodeLattice& lattice){
  const auto& d=lattice.debris;
  double scale2=double(opt.unitScale)*opt.unitScale;
  for(int i=0;i<scene.n;i++){
   // Capture the same physical sample for velocity and energy. Pose
   // deltas also contain split contact corrections and replay interpolation.
   V v={};
   if(!opt.nodes)v=vel(body[i]);
   else if(!d.cells[i].retired)
    for(auto node:lattice.state[i].v)v+=node*.125f;
   sample[i].velocity=v*opt.unitScale;
   double energy=0;
   if(!opt.nodes)energy=rigidEnergy(body[i]);
   else if(!d.cells[i].retired){
    for(auto v:lattice.state[i].v)energy+=scene.kg[i]*dot(v,v)/16.;
   }
   sample[i].joules=float(energy*scale2);
  }
  if(opt.nodes||opt.slabChips())for(int k=0;k<d.used;k++){
   auto& f=d.parts[k];
   if(!f.dead){
    sample[f.owner].joules+=float(f.kinetic()*scale2);
    sample[f.owner].velocity+=f.v*(opt.unitScale*f.mass/scene.kg[f.owner]);
   }
  }
 }
 void addPressure(const Scene& scene,const Options& opt,const Flight* flights,int frame){
  // Inspect accepted flight keys only. Rejected adaptive trials leave
  // no pressure; a CCD impulse goes into exactly one recording window.
  double end=double(frame)/opt.rate,begin=double(frame-1)/opt.rate;
  for(int k=0;k<scene.count;k++){
   const auto& flight=flights[k];
   for(int j=flight.indexAt(end);j>0&&flight.keys[j].time>begin;j--){
    const auto& hit=flight.keys[j];int i=hit.target;
    if(i>=0&&i<scene.n)sample[i].pascals+=hit.normalImpulse*opt.unitScale*opt.rate/area(scene,i);
   }
  }
 }
};

// One reading per authored attachment at the last completed substep
// of a recorded frame. Do not copy the full solver or internal cuts.
struct FastenerTrack {
 struct Sample {
  float load,seat,damage; // fraction of each independent limit
 };
 int count,loaded;
 Sample buffer[MAX_CONNECTIONS],*ram;
 RecordingFile file;
 u32 stride()const{return count*sizeof(Sample);}
 void clear(){
  if(ram)free(ram);
  ram=nullptr;file.close();count=0;loaded=-1;
 }
 bool init(int joints,const Options& o,int bodies){
  clear();count=joints;
  if(!count)return true;
  u64 bytes=u64(stride())*o.frames();
  if(!o.disk&&bytes<=16*1048576&&bytes+(o.video?0:o.bytes(bodies))<=u64(o.ramMB)*1048576)
   ram=(Sample*)malloc(usize(bytes));
  return ram||file.open();
 }
 Sample* at(int frame){
  if(!count||frame<0)return nullptr;
  if(ram)return ram+usize(frame)*count;
  if(loaded!=frame){
   loaded=-1;
   if(!file.get(u64(frame)*stride(),buffer,stride()))return nullptr;
   loaded=frame;
  }
  return buffer;
 }
 bool append(int frame){
  if(!count)return true;
  if(ram){memcpy(ram+usize(frame)*count,buffer,stride());return true;}
  if(loaded>=0&&!file.toEnd())return false;
  loaded=-1;return file.put(buffer,stride());
 }
 static Sample sample(const Scene& scene,const Connections& links,int k,bool peak=false){
  return {(peak?links.peak[k]:links.demand[k])/scene.joints[k].limit,
          peak?links.seatPeak[k]:links.seatRatio[k],links.damage[k]};
 }
 bool record(int frame,const Scene& scene,const Connections& links){
  for(int k=0;k<count;k++)buffer[k]=sample(scene,links,k);
  return append(frame);
 }
};
