#pragma once
#include "selection_handles.hpp"

inline void Application::screenSelect(){
 auto& m=map;
 if(input.blurred){m.cancel();return;}
 V ray=cam.ray(input.x,input.y,W,Ht);
 if(m.transform.active){TransformHandles::drag(*this,ray);return;}
 if(m.movingXZ){
  if(m.moveAxis){
   float position;
   if(!axisGrip(cam.p,ray,m.grip,m.moveAxis,position)){m.cancel();return;}
   m.moveDelta=directionOf(m.moveAxis)*(position-m.gripPosition);
  }else{
   float t=ab(ray.y)>.00001f?(m.grip.y-cam.p.y)/ray.y:-1.f;
   if(t<=0||t>300){m.cancel();return;}
   m.moveDelta=cam.p+ray*t-m.grip;m.moveDelta.y=0;
  }
  m.snapMove(scene,input.key[18]);
  m.blocked=!m.canShift(scene,m.moveDelta);
  if(!input.hold){
   m.movingXZ=false;m.edgeSnap={};
   if(m.blocked)notify("Перемещение отменено. Место занято или достигнут край карты");
   else if(m.fineMove(scene,m.moveDelta))mapChanged();
  }
  return;
 }
 if(!m.dragging){
  auto hit=hitCell(scene,m,cam.p,ray);
  mapHover=hit.index;
  if(mapHover>=0)m.tip=gridCell(scene.home[mapHover],scene.phase);
  if(!input.click)return;
  if(m.handleMode&&m.selection.active&&input.hold&&!hidden&&!input.key[16]&&!input.key[17]&&
     TransformHandles(cam,m,scene).start(m,scene,ray)){
   notice=fault=nullptr;return;
  }
  m.edgeSnap={};m.moveAxis=m.handleMode?0:handleHit();
  if(m.moveAxis){
   m.grip=selectionCenter();m.moveDelta={};
   m.movingXZ=input.hold&&axisGrip(cam.p,ray,m.grip,m.moveAxis,m.gripPosition);
   notice=fault=nullptr;return;
  }
  if(input.key[17]&&mapHover>=0&&input.hold){
   if(!m.selected(scene,mapHover)){m.additive=false;m.screenClick(scene,mapHover);}
   m.grip=cam.p+ray*hit.distance;m.moveDelta={};m.movingXZ=true;
   notice=fault=nullptr;return;
  }
  m.pressX=input.x;m.pressY=input.y;
  m.beginScreen(scene,input.key[16]);m.screenClick(scene,mapHover);
  notice=fault=nullptr;
 }
 float dx=(input.x-m.pressX)*S,dy=(input.y-m.pressY)*S;
 if(m.paintedDrag||dx*dx+dy*dy>=16){
  renderer.pickVisible(scene,m,cam,widthPx,heightPx,m.pressX,m.pressY,input.x,input.y);
  m.screenDrag(scene,[&](int i){return renderer.visible[i];});
 }
 if(!input.hold)m.dragging=false;
}

inline void Application::drawSelection(){
 auto& m=map;
 if(!m.dragging||!m.paintedDrag||m.tool!=SELECT||!m.screenMode)return;
 float x=minv(m.pressX,input.x),y=minv(m.pressY,input.y);
 float w=ab(input.x-m.pressX),h=ab(input.y-m.pressY);
 u32 tint=m.additive?0x8cf5cb:0x84d8ff;
 rect(x,y,w,h,0x31000000|tint);
 rect(x,y,w,1.5f,tint);rect(x,y+h-1.5f,w,1.5f,tint);
 rect(x,y,1.5f,h,tint);rect(x+w-1.5f,y,1.5f,h,tint);
 char count[64];formatText(count,"%sВыбрано   %d",m.additive?"+   ":"",m.selectionCount(scene));
 float size=width(count,14)+24;
 float left=clamp(input.x+12,0.f,W-size),top=clamp(input.y+14,0.f,Ht-30);
 box(left,top,size,30,panel);label(left+12,top+15,count,14,tint);
}
