#pragma once
#include "base.hpp"

// Mass, first moment and inertia about an arbitrary support line, SI units.
// All positions belong to the same undeformed rigid component. Accumulate in
// double precision so mirrored components do not acquire a spurious torque.
struct MassProperties {
 double kg,mx,my,mz;
 void add(V p,double m){kg+=m;mx+=m*p.x;my+=m*p.y;mz+=m*p.z;}
 V center()const{
  return kg>0?V{float(mx/kg),float(my/kg),float(mz/kg)}:V{};
 }
 static MassProperties of(const Scene& scene,const int* ids,int count){
  MassProperties result={};
  for(int k=0;k<count;k++){
   int i=ids[k];result.add(scene.home[i],scene.kg[i]);
  }
  return result;
 }
 static double inertia(const Scene& scene,const int* ids,int count,V pivot,V unitAxis){
  double I=0;
  for(int k=0;k<count;k++){
   int i=ids[k];
   V radial=cross(scene.home[i]-pivot,unitAxis);
   // I_axis = I_cube,CM + m * perpendicular_distance^2.
   I+=double(scene.kg[i])*(double(dot(radial,radial))+double(blockSide)*blockSide/6.);
  }
  return I;
 }
};

struct Balance {
 MassProperties mass;
 V pivot,axis;
 float margin;
 int level;
 bool unstable()const{return margin < -.00001f;}
};

// Convex hull of the actual square bearing faces, in the horizontal XZ
// plane. Only the extreme z values in each x-column can belong to the hull.
// The columns are already sorted by the masonry grid, so no heap allocation.
struct Footprint {
 static constexpr int bins=96;
 struct Column {float x,low,high;bool used;};
 Column columns[bins];
 V hull[4*bins+2];
 int count;
 void reset(){memset(columns,0,sizeof(columns));count=0;}
 void support(int cellX,V p){
  Column& c=columns[cellX];
  if(!c.used){c={p.x,p.z,p.z,true};return;}
  c.low=minv(c.low,p.z);c.high=maxv(c.high,p.z);
 }
 static double turn(V a,V b,V p){
  return double(b.x-a.x)*(p.z-a.z)-double(b.z-a.z)*(p.x-a.x);
 }
 void vertex(V v,int base){
  while(count>=base+2&&turn(hull[count-2],hull[count-1],v)<=1.e-9)--count;
  hull[count++]=v;
 }
 void finish(float y){
  const float h=.5f*blockSide;
  for(int i=0;i<bins;i++)if(columns[i].used){
   Column c=columns[i];
   vertex({c.x-h,y,c.low-h},0);
   vertex({c.x+h,y,c.low-h},0);
  }
  int top=count;
  for(int i=bins-1;i>=0;i--)if(columns[i].used){
   Column c=columns[i];
   vertex({c.x+h,y,c.high+h},top);
   vertex({c.x-h,y,c.high+h},top);
  }
 }
 Balance evaluate(MassProperties m,int level)const{
  Balance b={m,{},{},0,level};
  if(count<3)return b;
  V p=m.center();p.y=hull[0].y;
  bool outside=false;float nearest=1.e30f;
  for(int i=0;i<count;i++){
   V a=hull[i],end=hull[(i+1)%count],edge=end-a;
   float denom=dot(edge,edge);if(denom<1.e-12f)continue;
   if(turn(a,end,p)<0)outside=true;
   V foot=a+edge*clamp(dot(p-a,edge)/denom,0.f,1.f);
   float d=dot(p-foot,p-foot);
   if(d<nearest){nearest=d;b.pivot=foot;}
  }
  b.margin=(outside?-1.f:1.f)*root(nearest);
  // Closest point handles both an edge and a single loaded corner.
  if(b.unstable())b.axis=unit(cross(p-b.pivot,V{0,-1,0}));
  return b;
 }
};
