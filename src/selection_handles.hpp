#pragma once
#include "transform_handles.hpp"

inline V Application::selectionCenter(){
 V lo={},hi={};bool first=true;
 for(int i=0;i<scene.n;i++)if(map.selected(scene,i)){
  auto b=envelope(scene.home[i],scene.paint(i));
  V p=b.center-b.half,q=b.center+b.half;
  lo=first?p:V{minv(lo.x,p.x),minv(lo.y,p.y),minv(lo.z,p.z)};
  hi=first?q:V{maxv(hi.x,q.x),maxv(hi.y,q.y),maxv(hi.z,q.z)};
  first=false;
 }
 return (lo+hi)*.5f+(map.movingXZ?map.moveDelta:V{});
}
inline Point Application::handlePoint(int axis){
 V center=selectionCenter(),dir=directionOf(axis);
 float z=dot(center-cam.p,cam.d);
 if(z<.13f)return {-500,-500};
 // Maintain a useful on-screen length without moving an end through the eye.
 float c=dot(cam.d,dir),across=root(maxv(0.f,1.f-c*c));
 float span=minv(.42f,96.f/(Ht*cam.focal*maxv(across,.3f)))*z;
 return cam.project(center+dir*span,W,Ht);
}
static bool usableHandle(Point center,Point p){
 float dx=p.x-center.x,dy=p.y-center.y;
 return dx*dx+dy*dy>34*34&&p.x>255&&p.x<W-322&&p.y>82&&p.y<Ht-124;
}
inline int Application::handleHit(){
 if(!map.selection.active||input.key[16]||input.key[17]||hidden||map.groupBrush())return 0;
 Point c=cam.project(selectionCenter(),W,Ht);
 for(int axis=1;axis<=3;axis++){
  Point p=handlePoint(axis);
  if(!usableHandle(c,p))continue;
  float x=p.x-input.x,y=p.y-input.y;
  if(x*x+y*y<=16*16)return axis;
 }
 return 0;
}
// Signed parameter of the closest point on the world axis to a pointer
// ray. Remember its press value so an off-centre click causes no jump.
static bool axisGrip(V eye,V ray,V anchor,int axis,float& result){
 V dir=directionOf(axis),delta=eye-anchor;
 float k=dot(dir,ray),d=1-k*k;
 if(d<.0004f)return false;
 result=(dot(dir,delta)-k*dot(ray,delta))/d;
 return true;
}
inline void Application::drawHandles(){
 auto& m=map;
 if(m.tool!=SELECT||!m.screenMode||!m.selection.active||m.dragging||m.groupBrush()||
    meter.loads||meter.ruler||hidden||m.itemEdit.open||(!m.transform.active&&(input.key[16]||input.key[17])))return;
 if(m.handleMode){TransformHandles(cam,m,scene).draw(m);return;}
 Point c=cam.project(selectionCenter(),W,Ht);
 if(c.x<248||c.x>W-316||c.y<82||c.y>Ht-120)return;
 const u32 colors[]={0xff8061,0x68ebb3,0x6bbaff};
 const char* names[]={"X","Y","Z"};
 int hot=m.movingXZ?m.moveAxis:handleHit();
 for(int axis=1;axis<=3;axis++){
  Point p=handlePoint(axis);
  if(!usableHandle(c,p))continue;
  u32 tint=m.movingXZ&&m.blocked?0xff6855:colors[axis-1];
  float d=1/root((p.x-c.x)*(p.x-c.x)+(p.y-c.y)*(p.y-c.y));
  float u=(p.x-c.x)*d,v=(p.y-c.y)*d;
  line(c.x,c.y,p.x,p.y,6,0xc4151c24);
  line(c.x,c.y,p.x,p.y,hot==axis?4:2.6f,tint);
  tri({p.x-13*u,p.y-13*v},{p.x-24*u+6*v,p.y-24*v-6*u},{p.x-24*u-6*v,p.y-24*v+6*u},tint);
  circle(p.x,p.y,hot==axis?15.f:13.f,0x101921);
  circle(p.x,p.y,hot==axis?13.f:11.f,hot==axis?white:tint);
  label(p.x,p.y,names[axis-1],15,0x111921,1);
 }
 circle(c.x,c.y,6,0x101921);circle(c.x,c.y,3.5f,white);
}
