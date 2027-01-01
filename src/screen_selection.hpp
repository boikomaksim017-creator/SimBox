#pragma once

inline void Application::screenSelect(){
 auto& m=map;
 if(input.blurred){m.cancel();return;}
 if(!m.dragging){
  mapHover=hitCell(scene,m,cam.p,cam.ray(input.x,input.y,W,Ht)).index;
  if(mapHover>=0)m.tip=gridCell(scene.home[mapHover],scene.phase);
  if(!input.click)return;
  m.pressX=input.x;m.pressY=input.y;
  m.beginScreen(scene,input.key[16]);m.screenClick(scene,mapHover);
  notice=fault=nullptr;
 }
 float dx=(input.x-m.pressX)*S,dy=(input.y-m.pressY)*S;
 if(m.paintedDrag||dx*dx+dy*dy>=16){
  float x=W*(.5f+.5f*cam.xoff),y=Ht*.5f,f=Ht*cam.focal;
  ScreenMarquee area(cam.p,cam.r,cam.u,cam.d,(m.pressX-x)/f,(input.x-x)/f,
                      (y-m.pressY)/f,(y-input.y)/f);
  m.screenDrag(scene,[&](int i){return area.hits(scene,i);});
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
