#pragma once
// Solver lengths, velocities and impulses use scene units. Convert once
// to SI when sealing a replay frame. This observer never writes to the solver.
struct ProbeTrack {
 float integrated[MAX_N],compression[MAX_N];
 Probe sample[MAX_N];

 static double rigidEnergy(const Particle& a){
  Axis w=a.omega;
  double spin=product(w,w)/(a.form==SPHERE?28.5336:17.12);
  if(a.form==SPHERE&&primitiveHalf(&a)!=.296f)spin=product(w,w)*.4*primitiveHalf(&a)*primitiveHalf(&a);
  if(a.sections){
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
 void reset(int n){
  memset(integrated,0,n*sizeof(float));
  memset(sample,0,n*sizeof(Probe));
 }
 void forces(const Scene& scene,const Options& opt,const Masonry& graph,const Particle* body,
             const NodeLattice& lattice,float dt,float fraction,bool seal){
  int n=scene.n;
  memset(compression,0,n*sizeof(float));
  for(int k=0;k<graph.count;k++){
   const auto& j=graph.joints[k];if(j.broken)continue;
   compression[j.a]=maxv(compression[j.a],j.compression);
   compression[j.b]=maxv(compression[j.b],j.compression);
  }
  for(int i=0;i<n;i++){
   // Avoid counting the same transmitted load at two opposite faces.
   bool anchored=body[i].pinned!=0;
   if(opt.nodes){
    anchored=false;
    if(!lattice.debris.cells[i].retired)
     for(float inv:lattice.state[i].inv)if(inv==0){anchored=true;break;}
   }
   float support=anchored?scene.kg[i]*opt.gravity:0;
   float step=maxv(lattice.debris.normalImpulse[i],maxv(compression[i],support)*dt);
   integrated[i]+=fraction*step;
   if(seal){
    sample[i].pascals=integrated[i]*opt.unitScale*opt.rate/area(scene,i);
    integrated[i]=step*(1-fraction);
   }
  }
 }
 void capture(const Scene& scene,const Options& opt,const Particle* body,const NodeLattice& lattice,
              const Flight* flights,int frame){
  const auto& d=lattice.debris;
  double scale2=double(opt.unitScale)*opt.unitScale;
  for(int i=0;i<scene.n;i++){
   double energy=0;
   if(!opt.nodes)energy=rigidEnergy(body[i]);
   else if(!d.cells[i].retired){
    for(auto v:lattice.state[i].v)energy+=scene.kg[i]*dot(v,v)/16.;
   }
   sample[i].joules=float(energy*scale2);
  }
  if(opt.nodes)for(int k=0;k<d.used;k++){
   auto& f=d.parts[k];
   if(!f.dead)sample[f.owner].joules+=float(f.kinetic()*scale2);
  }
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
