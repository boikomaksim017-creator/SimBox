#pragma once
#include "mass.hpp"

// One six-degree-of-freedom weld per shared face. Positive axial force
// means tension. Forces on 'a' are evaluated at the same world point as
// the opposite forces on 'b'. Couples are in Nm, forces in N.
struct Joint {
 int a,b,axis;
 float capacity,stiffness;
 V preload,preMoment,force,moment;
 float tension,compression,shear,bending,twist,demand,damage;
 bool broken;
 // E == 0 selects the original lattice law, including its legacy units.
 MaterialLaw law;
 float areaFactor; // Newton per solver force, divided by face area in m²
 V plastic;
 static constexpr float torsionShape=1.f/3-.21f*(1.f-1.f/12);
 float shearRatio()const{return law.G()/law.E;}
 float twistRatio()const{return 12*torsionShape*shearRatio();}
 void physical(Surface left,Surface right,float scale){
  law=faceLaw(left,right);
  stiffness=law.E*blockSide*blockSide*scale/pitch;
  areaFactor=1/(blockSide*blockSide*scale);
 }
 static constexpr float gyration=blockSide*blockSide/12.f;
 static constexpr float invInertia=1.f/(2*gyration); // mass / I_cube
 V direction()const{return {float(axis==0),float(axis==1),float(axis==2)};}
 void measure(V n,float strength,Q orientation={0,0,0,1},float h=0){
  float axial=dot(force,n),torsion=dot(moment,n);
  tension=maxv(axial,0.f);compression=maxv(-axial,0.f);
  shear=len(force-n*axial);
  bending=len(moment-n*torsion);twist=ab(torsion);
  if(law.E){
   V bend=rotate(unturn(orientation),moment-n*torsion);
   float edge=6*(ab(bend.x)+ab(bend.y)+ab(bend.z))*areaFactor/blockSide;
   float slide=(shear+twist/(torsionShape*blockSide))*areaFactor;
   demand=law.utilization(axial*areaFactor,edge,slide)/strength;
   if(h>0)plasticBend(plastic,bend,edge,law.yield*strength,h);
   return;
  }
  // Stress at the outer fibre of a square section. Compare forces
  // integrated over one face. In compression a cracked face may close.
  float ref=blockKg*9.81f*strength*capacity;
  float edge=6.f*bending/blockSide;
  float normal=maxv((axial+edge)/50.f,(edge-axial)/250.f);
  float slide=(shear+4.8f*twist/blockSide)/100.f;
  demand=root(normal*normal+slide*slide)/ref;
 }
};

struct Degrees {
 V x,r;
 void add(Degrees a,float f){x+=a.x*f;r+=a.r*f;}
 double product(Degrees a)const{return double(dot(x,a.x))+dot(r,a.r);}
};

// Self-weight preload, so an equilibrated building starts at its edit
// pose. Solve K u = weight for translation and rotation with a matrix-free,
// diagonally preconditioned CG iteration. Only grounded graphs participate.
struct Preload {
 Degrees u[MAX_N],res[MAX_N],dir[MAX_N],out[MAX_N];
 float diag[MAX_N];
 static Degrees reaction(const Joint& j,const Degrees* state){
  Degrees a=state[j.a],b=state[j.b];
  V arm=j.direction()*(pitch*.5f);
  if(j.law.E){
   V n=j.direction(),d=b.x-a.x-cross(a.r+b.r,arm),r=b.r-a.r;
   float q=j.shearRatio();
   return {(d*q+n*((1-q)*dot(d,n)))*j.stiffness,
           (r+n*((j.twistRatio()-1)*dot(r,n)))*(Joint::gyration*j.stiffness)};
  }
  return {(b.x-a.x-cross(a.r+b.r,arm))*j.stiffness,
          (b.r-a.r)*(Joint::gyration*j.stiffness)};
 }
 void multiply(Joint* edges,int count,int n){
  memset(out,0,sizeof(Degrees)*n);
  for(int k=0;k<count;k++){
   auto& j=edges[k];if(j.broken)continue;
   Degrees f=reaction(j,dir);
   V arm=cross(j.direction()*(pitch*.5f),f.x);
   auto& a=out[j.a];auto& b=out[j.b];
   a.x+=f.x*(-1);b.x+=f.x;
   a.r+=(arm+f.r)*(-1);b.r+=f.r-arm;
  }
 }
 double precondition(int n){
  double q=0;
  for(int i=0;i<n;i++){
   out[i]={res[i].x*diag[i],res[i].r*(diag[i]*11.f)};
   q+=res[i].product(out[i]);
  }
  return q;
 }
 void solve(Joint* edges,int count,Particle* body,int n,float gravity){
  memset(u,0,sizeof(Degrees)*n);memset(diag,0,sizeof(float)*n);
  for(int k=0;k<count;k++){
   auto& j=edges[k];if(j.broken)continue;
   diag[j.a]+=j.stiffness;diag[j.b]+=j.stiffness;
  }
  for(int i=0;i<n;i++){
   diag[i]=(diag[i]>0&&!body[i].pinned&&!body[i].live)?1.f/diag[i]:0.f;
   res[i]={{0,-gravity*body[i].kg,0},{}};
  }
  double q=precondition(n),stop=q*1.e-10;
  memcpy(dir,out,sizeof(Degrees)*n);
  for(int pass=0;pass<480&&q>stop;pass++){
   multiply(edges,count,n);
   double p=0;for(int i=0;i<n;i++)p+=dir[i].product(out[i]);
   if(!(p>0))break;
   float step=float(q/p);
   for(int i=0;i<n;i++)if(diag[i]){
    u[i].add(dir[i],step);res[i].add(out[i],-step);
   }
   double next=precondition(n);
   for(int i=0;i<n;i++){out[i].add(dir[i],float(next/q));dir[i]=out[i];}
   q=next;
  }
  for(int k=0;k<count;k++){
   auto& j=edges[k];if(j.broken)continue;
   auto f=reaction(j,u);
   j.force=j.preload=f.x;j.moment=j.preMoment=f.r;
   j.measure(j.direction(),1);
  }
 }
};

// Soft impulse constraint. Backward Euler on the face displacement and
// the shortest relative rotation gives a bounded response even for steel
// joined to light wood. Warm start with the previous solved reaction.
struct Weld {
 V arm,normal,target,spin;
 float invA,invB,axial,transverse,angular,soft,softRot;
 float softShear,softTwist,torsional;
 void apply(Degrees& a,Degrees& b,V impulse,V couple)const{
  V torque=cross(arm,impulse);
  a.x+=impulse*invA;b.x+=impulse*(-invB);
  a.r+=(torque+couple)*(invA*Joint::invInertia);
  b.r+=(torque-couple)*(invB*Joint::invInertia);
 }
 void prepare(Joint& j,Degrees* v,const Pose* pose,const Particle* body,float h){
  const auto& a=pose[j.a];const auto& b=pose[j.b];
  invA=(body[j.a].pinned||body[j.a].part)?0:1.f/body[j.a].kg;
  invB=(body[j.b].pinned||body[j.b].part)?0:1.f/body[j.b].kg;
  V n=j.direction();
  V span=(rotate(a.q,n)+rotate(b.q,n))*(pitch*.5f);
  normal=unit(span);arm=(b.p-a.p)*.5f;
  V gap=(b.p-a.p)-span;
  V va={a.q.x,a.q.y,a.q.z},vb={b.q.x,b.q.y,b.q.z};
  V rot=(vb*a.q.w-va*b.q.w+cross(va,vb))*((a.q.w*b.q.w+dot(va,vb))>=0?2.f:-2.f);
  // Scale axial damping with reduced mass. The common application
  // point ensures no artificial torque under rigid translation.
  float m=invA+invB;
  float tau=j.law.E?h+.018f:h+.25f/root(j.stiffness*maxv(m,1.e-6f));
  soft=1.f/(h*tau*j.stiffness);softRot=soft/Joint::gyration;
  if(j.law.E){
   // EA/L, GA/L, EI/L, GJ/L. The equilibrium preload initializes
   // impulses only, allowing actual deformation under self-weight.
   softShear=soft/j.shearRatio();softTwist=softRot/j.twistRatio();
   axial=1.f/(m+soft);
   transverse=1.f/(m*(1.f+Joint::invInertia*dot(arm,arm))+softShear);
   angular=1.f/(m*Joint::invInertia+softRot);
   torsional=1.f/(m*Joint::invInertia+softTwist);
   target=gap*(1.f/tau);
   spin=(rot-rotate(a.q,j.plastic))*(1.f/tau);
   // Limit warm start memory on large, stiff graphs. Feed the original
   // static solution only while supported, never after separation.
   j.force=(j.force*.35f+rotate(a.q,j.preload)*.65f)*h;
   j.moment=(j.moment*.35f+rotate(a.q,j.preMoment)*.65f)*h;
   apply(v[j.a],v[j.b],j.force,j.moment);
   return;
  }
  axial=1.f/(m+soft);
  transverse=1.f/(m*(1.f+Joint::invInertia*dot(arm,arm))+soft);
  angular=1.f/(m*Joint::invInertia+softRot);
  target=gap*(1.f/tau)+rotate(a.q,j.preload)*(h*soft);
  spin=rot*(1.f/tau)+rotate(a.q,j.preMoment)*(h*softRot);
  j.force=(j.force*.35f+rotate(a.q,j.preload)*.65f)*h;j.moment=(j.moment*.35f+rotate(a.q,j.preMoment)*.65f)*h;
  apply(v[j.a],v[j.b],j.force,j.moment);
 }
 void iterate(Joint& j,Degrees* v)const{
  auto& a=v[j.a];auto& b=v[j.b];
  if(j.law.E){
   V d=b.x-a.x-cross(a.r+b.r,arm)+target;
   V f=(d-j.force*softShear)*transverse;
   f+=normal*(dot(d-j.force*soft,normal)*axial-dot(f,normal));
   j.force+=f;apply(a,b,f,{});
   V w=b.r-a.r+spin;
   V t=(w-j.moment*softRot)*angular;
   t+=normal*(dot(w-j.moment*softTwist,normal)*torsional-dot(t,normal));
   j.moment+=t;apply(a,b,{},t);
   return;
  }
  V dv=b.x-a.x-cross(a.r+b.r,arm)+target-j.force*soft;
  V f=dv*transverse+normal*(dot(dv,normal)*(axial-transverse));
  j.force+=f;apply(a,b,f,{});
  V t=(b.r-a.r+spin-j.moment*softRot)*angular;
  j.moment+=t;apply(a,b,{},t);
 }
};
