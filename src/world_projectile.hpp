#pragma once
#include "base.hpp"

// Free flight has a closed form under gravity and linear drag. Record the
// changes of velocity at contact, independently of the scene snapshot rate.
struct FlightPoint {
 V p,v;double time;bool resting;float depth;
 // An inward-moving contact must wait for the other body to advance.
 // The next sweep resumes with the velocity from impulse exchange.
 double resume;
 // Only a recorded contact carries impulse. at() samples free flight.
 float normalImpulse;int target;
 FlightPoint at(double t,const Options& settings)const{
  double start=maxv(time,resume);
  if(resting||t<=start)return {p,v,t,resting,depth,resume};
  double h=t-start,k=settings.airDrag();
  double decay=k*h>.00001?exp(-k*h):1.-k*h+.5*k*k*h*h;
  double length=k*h>.00001?(1.-decay)/k:h*(1.-.5*k*h);
  double fall=k*h>.00001?(h-length)/k:.5*h*h;
  V g={0,-settings.gravity,0};
  return {p+v*float(length)+g*float(fall),v*float(decay)+g*float(length),t,false,depth,0};
 }
};
// Keep exact impulse times independently of recording Hz. Grow the
// pointer table, never copy a long trajectory on a late allocation.
// Rollback can rewind count and re-use pages without losing earlier keys.
struct FlightPages {
 static constexpr int pageSize=1024;
 // Simulation has static storage. Keep default construction trivial so
 // the compiler can leave the entire simulation in zero-filled storage.
 FlightPoint** data;
 int pages,capacity;
 bool put(int index,FlightPoint p){
  if(index/pageSize==pages){
   if(pages==capacity){
    int next=capacity?capacity*2:8;
    auto table=(FlightPoint**)malloc(sizeof(FlightPoint*)*next);
    if(!table)return false;
    if(data){memcpy(table,data,pages*sizeof(FlightPoint*));free(data);}
    data=table;capacity=next;
   }
   auto page=(FlightPoint*)malloc(pageSize*sizeof(FlightPoint));
   if(!page)return false;
   data[pages++]=page;
  }
  data[index/pageSize][index%pageSize]=p;return true;
 }
 const FlightPoint& operator[](int i)const{return data[i/pageSize][i%pageSize];}
 void clear(){
  while(pages)free(data[--pages]);
  if(data)free(data);
  data=nullptr;capacity=0;
 }
};
struct Flight {
 FlightPages keys;
 int count,first,ground;V contact;
 void reset(){keys.clear();count=0;first=ground=-1;contact={};}
 bool record(FlightPoint point,bool floor=false){
  if(!keys.put(count,point))return false;
  if(count>0&&!floor&&first<0)first=count;
  if(floor&&ground<0)ground=count;
  ++count;return true;
 }
 int indexAt(double t)const{
  int a=-1,b=count;
  while(a+1<b){int mid=(a+b)/2;if(keys[mid].time>t)b=mid;else a=mid;}
  return a;
 }
 void trim(double end){
  count=indexAt(end)+1;
  if(first>=count){first=-1;contact={};}
  if(ground>=count)ground=-1;
 }
 FlightPoint sample(double t,const Options& options)const{
  if(!count)return {};
  return keys[maxv(0,indexAt(t))].at(t,options);
 }
 float pressure(double t,const Options& settings,float diameter,float mass)const{
  if(!count||t<keys[0].time)return 0;
  // Trajectory keys resolve even a contact shorter than one replay frame.
  int last=indexAt(t);double start=t-1./settings.rate;
  double j=0;
  for(int i=last;i>0&&keys[i].time>start;i--)j+=keys[i].normalImpulse;
  if(last>=0&&keys[last].resting)
   j+=mass*settings.gravity*minv(t-keys[last].time,1./settings.rate);
  return float(j*settings.unitScale*settings.rate/(.7853981634*diameter*diameter));
 }
 int impactKey()const{return first>=0?first:ground;}
};
inline FlightPoint launch(const Event& e){
 V p=e.p;p.y=maxv(p.y,e.ballRadius()+.004f);
 return {p,e.dir*e.speed,e.delay,false,0};
}

// Sweep a sphere over the actual surface triangles, including rounded
// edge and corner contacts. Coordinates use the target's translating frame.
struct BallHit {
 float fraction=2,depth=0;
 int id=-1,fragment=-1,chip=-1;
 V normal={},point={};
};
struct BallSweep {
 V origin,travel,translation;
 float radius;
 int id,fragment,chip;
 BallHit* best;
 bool near(V center,float bound)const{
  V to=center-origin;
  float u=clamp(dot(to,travel)/maxv(1.e-12f,dot(travel,travel)),0.f,1.f);
  V d=to-travel*u;return dot(d,d)<=(radius+bound)*(radius+bound);
 }
 void accept(float t,V surface){
  if(t<0||t>1||t>=best->fraction)return;
  V d=origin+travel*t-surface;float distance=len(d);
  if(distance<1.e-7f)return;
  V n=d*(1/distance);
  if(dot(n,travel)>=-1.e-8f&&distance>radius-.0001f)return;
  *best={t,maxv(0.f,radius-distance),id,fragment,chip,n,surface+translation*t};
 }
 // Earliest root for the distance to a point or an infinite line.
 float crossing(V d,V v)const{
  float a=dot(v,v),b=dot(v,d),c=dot(d,d)-radius*radius;
  if(c<=0)return 0;
  if(a<1.e-14f||b>=0)return 2;
  float disc=b*b-a*c;if(disc<0)return 2;
  return c/(-b+root(disc));
 }
 void edge(V a,V b){
  V d=origin-a,u=b-a;float size=dot(u,u);
  if(size<1.e-10f)return;
  V normalD=d-u*(dot(d,u)/size),normalV=travel-u*(dot(travel,u)/size);
  float t=crossing(normalD,normalV);
  if(t>1||t>=best->fraction)return;
  float f=dot(d+travel*t,u)/size;
  if(f>=0&&f<=1)accept(t,a+u*f);
 }
 void triangle(V a,V b,V c,V center){
  V n=unit(cross(b-a,c-a));if(dot(n,a-center)<0)n=n*(-1);
  float distance=dot(origin-a,n),speed=dot(travel,n);
  if(distance<0||(speed>=0&&distance>=radius))return;
  float t=distance<=radius?0:(radius-distance)/speed;
  if(t<0||t>1||t>=best->fraction)return;
  V p=origin+travel*t-n*(distance+t*speed);
  float x=dot(n,cross(b-a,p-a)),y=dot(n,cross(c-b,p-b)),z=dot(n,cross(a-c,p-c));
  if(minv(x,minv(y,z))>=-1.e-7f||maxv(x,maxv(y,z))<=1.e-7f)accept(t,p);
 }
 void surface(const V* p,V center){
  for(int axis=0;axis<3;axis++)for(int side=0;side<2;side++){
   int u=1<<((axis+2)%3),v=1<<((axis+1)%3),a=side?(1<<axis):u;
   triangle(p[a],p[a^u],p[a^u^v],center);
   triangle(p[a],p[a^u^v],p[a^v],center);
   edge(p[a],p[a^u^v]);
  }
  for(int j=0;j<8;j++){
   accept(crossing(origin-p[j],travel),p[j]);
   for(int k=1;k<=4;k<<=1)if(!(j&k))edge(p[j],p[j^k]);
  }
 }
 void solid(V center,Q q,int form){
  constexpr float b=blockSide*.5f;
  if(!form){box(center,q,{b,b,b});return;}
  if(!near(center,.52f))return;
  if(form==SPHERE){
   float r=radius;radius+=b;
   float t=crossing(origin-center,travel);radius=r;
   if(t<=1)accept(t,center+unit(origin+travel*t-center)*b);
   return;
  }
  V p[6];
  for(int k=0;k<6;k++){
   float x=k%3==2?0:k%3==1?b:-b,y=k%3==2?4*b/3:-2*b/3,z=k>=3?b:-b;
   p[k]=center+rotate(q,form==PRISM?V{x,y,z}:V{z,y,x});
   accept(crossing(origin-p[k],travel),p[k]);
  }
  triangle(p[0],p[1],p[2],center);triangle(p[3],p[4],p[5],center);
  for(int i=0;i<3;i++){
   int j=(i+1)%3;
   triangle(p[i],p[j],p[j+3],center);triangle(p[i],p[j+3],p[i+3],center);
   edge(p[i],p[i+3]);edge(p[i],p[j]);edge(p[i+3],p[j+3]);
  }
 }
 void box(V center,Q q,V half){
  if(!near(center,len(half)))return;
  V p[8];for(int j=0;j<8;j++)p[j]=center+rotate(q,{j&1?half.x:-half.x,j&2?half.y:-half.y,j&4?half.z:-half.z});
  surface(p,center);
 }
};
