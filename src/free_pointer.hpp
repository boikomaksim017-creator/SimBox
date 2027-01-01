#pragma once

// A free brush follows the ray all the way to a physical surface. Its
// grid address is assigned *after* computing the position of the solid.
inline void Application::continuousPointer(V ray,int hit,int axis,int side,float distance){
 auto& m=map;
 bool furniture=m.tool==FIXTURE;
 if(m.ignoreCap(scene,hit,axis,side))hit=-1;
 bool exact=m.placingBar()&&m.atHeight;
 bool replacing=m.replace&&hit>=0&&!furniture&&!exact;
 if(replacing&&((scene.form[hit]==CUBOID)!=m.construction)){
  if(input.click||m.placingFree)notify("Замена доступна только в пределах одного режима");
  m.cancel();return;
 }
 V cursor;
 if(hit<0||exact){
  if(ab(ray.y)<.00001f){m.cancel();return;}
  float height=m.floorPlane+(exact?m.heightM/scene.dims.unit():0);
  float t=(height-cam.p.y)/ray.y;
  if(t<0||t>300){m.cancel();return;}
  cursor=cam.p+ray*t;
 }else cursor=cam.p+ray*distance;
 Paint ink=m.brush;ink.shift={};
 Cell target={};
 if(furniture){
  m.normal=axis;m.faceSide=side;
  if(hit>=0&&scene.turned(hit))m.worldFace(scene.rotation(hit),m.normal,m.faceSide);
  m.placeObject(scene,{});ink=m.inks[0];m.clearPlan();
 }
 Paint proxy=ink;
 if(proxy.form!=CUBOID){
  proxy=palette[0].paint;proxy.form=CUBOID;proxy.span=V{1,1,1}*ink.side();
 }
 bool fit=true,box=!furniture&&(ink.form==CUBOID||ink.form==BLOCK);
 if(replacing){
  m.edgeSnap={};
  auto ref=envelope(scene.home[hit],scene.paint(hit));
  target=gridCell(scene.home[hit],scene.phase);
  V center=ref.center;center.y+=proxy.span.y*.5f-ref.half.y;
  proxy.shift=center-envelope(scene.home[hit],proxy).center;
 }else{
  bool saved=m.atHeight,axes=m.keepAxes;m.atHeight=exact;m.keepAxes=axes||!box;
  int mode=m.alignMode;
  if(input.key[18]&&mode==0)m.alignMode=2;
  fit=m.placeFree(scene,hit,axis,side,cursor,target,proxy,ink.form==CUBOID);
  m.alignMode=mode;
  m.atHeight=saved;m.keepAxes=axes;
 }
 if(ink.form==CUBOID)ink=proxy;
 else{
  // The address-to-centre offset of a sized primitive need not match
  // the one of the temporary cuboid used to position it.
  ink.orientation=proxy.orientation;
  ink.shift=envelope({},proxy).center;
 }
 m.tip=target;mapHover=hit;
 m.previewFree(scene,target,ink,replacing?hit:-1);
 if(!fit&&box&&!m.overflow)m.blocked=true;
 m.changes(scene);
 if(input.click)m.placingFree=true;
 if(m.placingFree&&!input.hold){
  m.placingFree=false;
  bool first=m.framing()&&!scene.hasMembers();
  if(m.overflow)notify("За границей карты или превышен лимит деталей");
  else if(m.blocked)notify("Детали пересекаются. Измените положение или высоту");
  else if(m.apply(scene)){
   if(first)options.flex=1;
   mapChanged();m.clearPlan();
  }
  m.strokeChanged=false;
 }
}
