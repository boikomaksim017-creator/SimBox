#pragma once
// Both tools pick from the committed scene. A temporary sketch must never
// intercept the second click or obscure the choice of a different target.
inline void Application::dockPointer(){
 auto& m=map;auto& d=m.dock;
 V ray=cam.ray(input.x,input.y,W,Ht);
 RayCell h=hitCell(scene,m,cam.p,ray,d.mode!=m.FACE_DOCK);
 bool span=d.mode==m.SPAN_DOCK,second=d.source.valid();
 int i=mapHover=h.index;
 V cursor=cam.p+ray*h.distance;
 if(i<0){
  if(d.mode==m.FACE_DOCK||ray.y>=-.00001f)return;
  float t=(m.floorPlane-cam.p.y)/ray.y;
  if(t<=0||t>300)return;
  cursor=cam.p+ray*t;
  if(!inside(gridCell(cursor,scene.phase)))return;
  d.hover=m.groundFace(cursor);
 }else d.hover=m.pickedFace(scene,i,h.localSide*(h.localAxis+1),h.part,cursor);
 if(m.addingMember()||d.mode==m.CUT_DOCK){bracePointer(*this);return;}
 if(!d.hover.valid())d.error="Выберите плоскую грань куба или детали каркаса";
 else if(span){
  // The chosen post may be easier to hit on the side. Show its top.
  if(i>=0){
   int axis=2;
   for(int j=1;j<=3;j++)if(ab(rotate(scene.rotation(i),directionOf(j)).y)>
                               ab(rotate(scene.rotation(i),directionOf(axis)).y))axis=j;
   if(rotate(scene.rotation(i),directionOf(axis)).y<0)axis=-axis;
   d.hover=m.pickedFace(scene,i,axis,h.part,cursor);
  }
  if(second){
   if(i>=0&&i==d.source.id)d.error="Выберите другую опору";
   else{
    Paint ink=m.brush;Cell target={};
    int firstAxis=0,lastAxis=0;
    bool ground=d.source.ground()||d.hover.ground();
    d.error=ground?m.groundSpan(scene,d.source,d.hover,ink,target):m.spanBeam(scene,d.source.id,i,ink,target,&firstAxis,&lastAxis);
    if(!d.error){
     if(!ground)d.source=m.pickedFace(scene,d.source.id,firstAxis,d.source.part,d.source.point);
     if(!ground)d.hover=m.pickedFace(scene,i,lastAxis,h.part,cursor);
     m.previewFree(scene,target,ink);m.changes(scene);
     if(m.overflow)d.error="Проверьте границы и лимит деталей";
     else if(m.blocked)d.error="Балка пересекает другую деталь";
     else d.ready=true;
    }
   }
  }
 }else if(!second){
  if(!m.selected(scene,i))d.error="Сначала укажите грань выделенной детали";
 }else if(m.selected(scene,i))d.error="Укажите грань другой детали";
 else d.error=m.previewDock(scene,d.hover);
 if(d.error){m.blocked=true;return;}
 if(!input.click)return;
 notice=fault=nullptr;
 if(!second){d.source=d.hover;d.hover={};return;}
 if(!d.ready)return;
 if(span){
  bool first=!scene.hasMembers();
  if(!m.apply(scene))return;
  if(first)options.flex=1;
  m.cancel();mapChanged();notify("Балка установлена. Нагрузки    U");
 }else if(m.commitDock(scene)){
  mapChanged();notify(m.dockWeld?"Грани соединены. Нагрузки    U":"Грани совмещены. Нагрузки    U");
 }
}

inline void Application::drawDock(){
 auto& m=map;auto& d=m.dock;
 if(m.addingMember()||d.mode==m.CUT_DOCK){drawBrace(*this);return;}
 auto face=[&](MapEditor::PickFace f,u32 color,bool moving){
  if(!f.valid())return;
  V p=f.center;
  Point v[4];
  for(int j=0;j<4;j++){
   v[j]=cam.project(p+f.u*(j==1||j==2?1.f:-1.f)+f.v*(j<2?-1.f:1.f),W,Ht);
   if(v[j].x<248||v[j].x>W-314||v[j].y<76||v[j].y>Ht-102)return;
  }
  tri(v[0],v[1],v[2],0x38000000|color);tri(v[0],v[2],v[3],0x38000000|color);
  for(int j=0;j<4;j++){
   Point a=v[j],b=v[(j+1)%4];
   line(a.x,a.y,b.x,b.y,4,0xb0111c27);line(a.x,a.y,b.x,b.y,2,color);
  }
  Point c=cam.project(m.dockPoint&&d.mode==m.FACE_DOCK?f.point:p,W,Ht);
  circle(c.x,c.y,10,0x141d26);circle(c.x,c.y,8,color);
  label(c.x,c.y,moving?"1":"2",12,0x131b24,1);
 };
 if(!d.show)face(d.source,0x68e8de,true);
 face(d.hover,d.error?0xff785c:d.ready?0x71edbb:orange,!d.source.valid());
}
