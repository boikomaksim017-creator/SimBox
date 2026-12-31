#pragma once
// Signed axes 1,2,3 are X,Y,Z. u and v give the directions of the
// section's width and height. This also preserves handedness in stamps.
enum MemberKind {PLAIN,BEAM,COLUMN,SLAB,I_BEAM,CHANNEL,ANGLE,TEE,TUBE};
inline const char* memberName(int kind){
 constexpr const char* names[]={"Брус","Балка","Колонна","Плита","Двутавр","Швеллер","Уголок","Тавр","Проф. труба"};
 return names[kind];
}
inline int axisIndex(int n){return n<0?-n:n;}
inline float component(V size,int axis){
 return axisIndex(axis)==1?size.x:axisIndex(axis)==2?size.y:size.z;
}
inline V directionOf(int axis){
 return {float((axis==1)-(axis==-1)),float((axis==2)-(axis==-2)),float((axis==3)-(axis==-3))};
}
inline int yawAxis(int n){
 return n==1?3:n==-1?-3:n==3?-1:n==-3?1:n;
}
struct Member {
 int kind,u,v;
 float wall; // common web and flange thickness in solver units
 bool operator==(const Member&)const=default;
 bool profile()const{return kind>=I_BEAM;}
 int axis()const{return 6-axisIndex(u)-axisIndex(v);}
 void align(int along){
  u=along==1?3:1;
  v=along==2?3:2;
 }
 void yaw(){u=yawAxis(u);v=yawAxis(v);}
 float maxWall(V span)const{return .49f*minv(component(span,u),component(span,v));}
 bool valid(V span)const{
  if(!kind)return !u&&!v&&wall==0;
  if(kind<BEAM||kind>TUBE||!u||!v||u< -3||u>3||v< -3||v>3||axisIndex(u)==axisIndex(v))return false;
  return profile()?wall>=.0005f&&wall<=maxWall(span):wall==0;
 }
};
static_assert(sizeof(Member)==16);
struct ProfileBox {V center,half;};
struct Profile {
 ProfileBox boxes[4];
 int count;
 V centroid;
 float volume;
 // Non-overlapping rectangles. Every centre returned to the caller is
 // relative to the actual centre of mass, including channels and angles.
 static Profile build(Member m,V span){
  Profile g={};
  if(!m.profile())return g;
  const int a=m.axis();
  const float w=component(span,m.u),h=component(span,m.v),l=component(span,a),t=m.wall;
  auto add=[&](float x,float y,float width,float height){
   V pos=directionOf(m.u)*x+directionOf(m.v)*y;
   V size=directionOf(axisIndex(m.u))*width+directionOf(axisIndex(m.v))*height+directionOf(a)*l;
   g.boxes[g.count++]={pos,size*.5f};
   float vol=l*width*height;g.centroid+=pos*vol;g.volume+=vol;
  };
  float x=(w-t)*.5f,y=(h-t)*.5f;
  if(m.kind!=TEE)add(0,-y,w,t);
  if(m.kind!=ANGLE)add(0,y,w,t);
  if(m.kind==ANGLE)add(-x,t*.5f,t,h-t);
  else if(m.kind==TEE)add(0,-t*.5f,t,h-t);
  else{
   add(m.kind==I_BEAM?0:-x,0,t,h-2*t);
   if(m.kind==TUBE)add(x,0,t,h-2*t);
  }
  g.centroid=g.centroid*(1.f/g.volume);
  for(int k=0;k<g.count;k++)g.boxes[k].center=g.boxes[k].center-g.centroid;
  return g;
 }
 // Diagonal and xy, xz, yz entries of I / mass. Parallel-axis terms
 // matter for open sections whose centroid is outside their material.
 void tensor(V& diag,V& off)const{
  diag=off={};
  for(int i=0;i<count;i++){
   V p=boxes[i].center,h=boxes[i].half;
   float f=8*h.x*h.y*h.z/volume;
   float x=h.x*h.x/3+p.x*p.x,y=h.y*h.y/3+p.y*p.y,z=h.z*h.z/3+p.z*p.z;
   diag+=V{y+z,x+z,x+y}*f;
   off+=V{-p.x*p.y,-p.x*p.z,-p.y*p.z}*f;
  }
 }
};
