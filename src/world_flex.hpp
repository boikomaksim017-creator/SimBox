#pragma once
#include "mass.hpp"

// Two small-angle bending coordinates, measured as tilts toward +X and +Z.
// The same 2x2 system describes the distribution of elastic joint stiffness
// and the inertia of the load. The cross term matters for diagonal damage.
struct PlaneMatrix {
 double xx,xz,zz;
 V times(V q)const{return {float(xx*q.x+xz*q.z),0,float(xz*q.x+zz*q.z)};}
 V solve(V v)const{
  double det=xx*zz-xz*xz;
  if(det<=0)return {};
  return {float((zz*v.x-xz*v.z)/det),0,float((xx*v.z-xz*v.x)/det)};
 }
 void add(double w,V d,double local){
  xx+=w*(d.x*d.x+local);zz+=w*(d.z*d.z+local);xz+=w*d.x*d.z;
 }
};
inline V bendMoment(V arm,V force){
 return {arm.y*force.x-arm.x*force.y,0,arm.y*force.z-arm.z*force.y};
}
inline V bendAngular(V rate){return {rate.z,0,-rate.x};}
inline Q bendRotation(V q){
 float a=len(q);
 if(a<1.e-9f)return {0,0,0,1};
 V u=bendAngular(q)*float(sin(.5*a)/a);
 return {u.x,u.y,u.z,float(cos(.5*a))};
}

struct ElasticSection {
 V pivot,cm;
 PlaneMatrix faces,inertia;
 float mass,area,score,load,restMargin;
 int level,count;
 static constexpr double localArea=double(blockSide)*blockSide/12.;
 // Effective axial stiffness of one intact game joint, in N/m.
 static constexpr float spring=680000.f;
 float demand(V d,V slope,float axial,float strength)const{
  // Resolve the normal force at the most loaded edges of a square joint.
  // Compression and tension have different limits. Capacity weights already
  // enter both section area and its second moments.
  float avg=axial+dot(slope,d);
  float span=(ab(slope.x)+ab(slope.z))*.5f*blockSide;
  float ref=blockKg*9.81f*strength;
  return maxv((avg+span)/(110.f*ref),(span-avg)/(16.f*ref));
 }
};

// A damaged support can move the critical joint to a different course.
// The new joint accounts for its own relative rotation only. Store the
// part of each block's motion outside that mode, including the motion
// below the new joint. This state belongs to the solver, never the player.
struct FlexRemainder {
 V shift,velocity,tilt,rate;
 float frequency;
 bool moving()const{
  return dot(shift,shift)+dot(velocity,velocity)+dot(tilt,tilt)+dot(rate,rate)>1.e-14f;
 }
 // Exact unforced solution of x'' + 2 w x' + w^2 x = 0. Unloading the
 // previous joint dissipates energy at its own natural time scale. It
 // cannot supply another kick each time the contact graph is rebuilt.
 void advance(float dt){
  float decay=float(exp(-frequency*dt));
  auto relax=[&](V& x,V& v){
   V drift=(v+x*frequency)*dt;
   x=(x+drift)*decay;
   v=(v-drift*frequency)*decay;
  };
  relax(shift,velocity);relax(tilt,rate);
  if(!moving())*this={};
 }
};

struct Bending {
 ElasticSection section;
 V tilt,rate,kick;
 float peak,frequency;
 bool active;
 void bind(const ElasticSection& s,bool excited,V angle,V speed,float strength){
  section=s;tilt=angle;rate=speed;kick={};
  active=excited||s.load>1||dot(tilt,tilt)>0||dot(rate,rate)>0;
  peak=s.load;
  double det=s.inertia.xx*s.inertia.zz-s.inertia.xz*s.inertia.xz;
  double trace=s.inertia.xx*s.faces.zz+s.inertia.zz*s.faces.xx-2*s.inertia.xz*s.faces.xz;
  frequency=root(float(ElasticSection::spring*strength*trace/det));
 }
 void advance(float dt,const Options& opt,V residualCM){
  const auto& s=section;
  if(dot(kick,kick)>0){rate+=s.inertia.solve(kick);kick={};active=true;}
  if(!active)return;
  float k=ElasticSection::spring*opt.strength;
  // Bound the integration step using trace(I^-1 K), an upper bound on
  // both natural frequencies. A small joint can be much stiffer than a tower.
  float freq=frequency;
  int steps=clamp(int(freq*dt*3)+1,1,64);
  float h=dt/steps;
  // Implicit midpoint for the spring and viscous terms. This remains
  // bounded when a light cap is supported by extremely stiff joints.
  double drag=1.+.5*h*(.12*freq+opt.drag),c=.25*h*h*k;
  PlaneMatrix system={drag*s.inertia.xx+c*s.faces.xx,drag*s.inertia.xz+c*s.faces.xz,
                      drag*s.inertia.zz+c*s.faces.zz};
  for(int j=0;j<steps;j++){
   V arm=rotate(bendRotation(tilt),s.cm-s.pivot)+residualCM;
   V moment=bendMoment(arm,{0,-s.mass*opt.gravity,0});
   V middle=system.solve(s.inertia.times(rate)+(moment-s.faces.times(tilt)*k)*(.5f*h));
   tilt+=middle*h;rate=middle*2-rate;
   if(dot(tilt,tilt)>.04f){tilt=unit(tilt)*.2f;break;}
  }
 }
};
