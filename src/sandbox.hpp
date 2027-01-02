#pragma once

// Building tools live in EDIT. The same Scene is used for impacts and baking.
inline void Application::mapFocus(bool top){
 V a={},b={};
 if(scene.n){
  a=b=scene.center(0);
  for(int i=0;i<scene.n;i++){
   auto bounds=fitBounds(scene.home[i],scene.paint(i));
   V p=bounds.center-bounds.half,q=bounds.center+bounds.half;
   a={minv(a.x,p.x),minv(a.y,p.y),minv(a.z,p.z)};
   b={maxv(b.x,q.x),maxv(b.y,q.y),maxv(b.z,q.z)};
  }
 }
 cam.yaw=top?0.f:-.54f;cam.tilt=top?-1.534f:-.43f;cam.speed=10;cam.basis();
 V center=(a+b)*.5f;
 float fit=0;
 for(int corner=0;corner<8;corner++){
  V p={corner&1?a.x-.3f:b.x+.3f,corner&2?a.y-.3f:b.y+.3f,corner&4?a.z-.3f:b.z+.3f};
  V r=p-center;
  float required=maxv(ab(dot(r,cam.r))*Ht/maxv(240.f,(W-590.f)*.46f),ab(dot(r,cam.u))/.34f);
  fit=maxv(fit,required-dot(r,cam.d));
 }
 cam.p=center-cam.d*maxv(scene.n?9.f:18.f,fit);
}
inline void Application::enterStudio(){
 fastener.open=false;
 meter.reset();field.finish(true);building=true;hidden=false;dragItem=0;selected=mapHover=-1;notice=nullptr;
 map.reset(scene);shownJoint=-1;mapFocus();
}
inline void Application::buildMode(bool parts){
 fastener.open=false;
 field.finish(true);notice=nullptr;
 map.switchWorkspace(scene,parts,meter.densityInput);
 mapHover=shownJoint=-1;materialTab=false;
 meter.reset();
}
inline void Application::mapChanged(bool focus){
 if(focus)fastener.open=false;
 fastener.index=-2;shownJoint=-1;
 map.partCount=map.partSeed=0;
 meter.locked=meter.focus=-1;
 sim.estimate=0;selected=mapHover=-1;
 options.unitScale=scene.dims.unit();
 if(map.brush.form==CUBOID)map.syncSize(scene);
 if(options.nodes&&(scene.freeForms()||scene.hasFasteners())){
  options.nodes=false;options.impact.enabled=0;
  notify(scene.hasFasteners()?"Крепёж    /    Включена модель Блоки":"Свободные тела    /    Включена модель Блоки");
 }
 eventIndex=scene.count?0:-1;tool=0;tab=0;
 if(focus){map.reset(scene);shownJoint=-1;mapFocus();}
}
inline void Application::changeTool(int next){
 fastener.open=false;
 if(map.construction&&(next==LINE||next==BOX||next==FRAME||next==FIXTURE)){
  notify("Этот инструмент доступен в режиме Кубы    K");return;
 }
 if(next==STAMP&&!map.copied){notify("Сначала выделите область и скопируйте её");return;}
 map.cancel();notice=nullptr;
 if(map.tool==SELECT&&map.selection.active&&next>=COAT&&next<=FILL){
  map.groupTool=next;materialTab=false;
  return;
 }
 map.groupTool=0;map.tool=next;
 if(next!=SELECT)map.handleMode=0;
 if(next==SELECT){map.screenMode=true;materialTab=false;shownJoint=-1;}
 if(!map.construction&&next==FILL&&map.fillMode==EMPTY_FILL)map.onSurface=false;
 if(next!=SELECT&&next!=STAMP)map.selection.active=false;
}
inline void Application::fileCommand(bool save,bool quick){
 map.cancel();
#ifdef _WIN32
 if(!quick){
  bool chosen=file.choose(save,owner,map.slot);input.blur();if(!chosen)return;
 }
#else
 quick=true;
#endif
 if(quick)file.quick(map.slot);
 if(save){
  if(quick&&(confirmSlot!=map.slot||clock>=confirmUntil)&&file.exists()){
   confirmSlot=map.slot;confirmUntil=clock+4;
   notify("В слоте уже есть карта. Повторите сохранение для замены");return;
  }
  if(!file.encode(mapScene(),options)||!file.write()){fault="Ошибка записи .sbx. Проверьте папку и параметры карты";return;}
 }else{
  if(!file.read()){fault="Карта не найдена или файл .sbx повреждён";return;}
  map.history.mark(scene,&options);file.unpack(scene,options);if(!options.wear.flags)options.wear=WearSettings::standard();map.copied=0;
  bool parts=false,blocks=false;
  for(int i=0;i<scene.n;i++){
   if(scene.form[i]==CUBOID)parts=true;else blocks=true;
  }
  if(parts!=blocks&&map.construction!=parts)buildMode(parts);
  changeTool(BRUSH);syncTools();mapChanged(true);
 }
 map.dirty=false;confirmUntil=0;
 if(quick){
  static char info[110];formatText(info,"%s    SimBox-Map-%02d.sbx",save?"Сохранено":"Открыто",map.slot);notify(info);
 }else notify(save?"Карта сохранена":"Карта открыта");
}

struct RayCell {int index,axis,side;float distance;int localAxis,localSide,part;};
static RayCell hitCell(const Scene& scene,const MapEditor& m,V eye,V ray,bool physical=false){
 float best=300;RayCell hit={-1,1,1};
 for(int i=0;i<scene.n;i++){
  if(!m.inSlice(scene,i))continue;
  int axis,sign,part=0;
  Q inv=unturn(scene.rotation(i));
  V p=rotate(inv,eye-scene.center(i)),dir=rotate(inv,ray);
  float t=scene.mitre[i].any()?mitreEntry(p,dir,scene.paint(i),axis,sign):
   scene.member[i].profile()?profileEntry(p,dir,scene.paint(i).profile(),axis,sign,&part):
   solidEntry(p,dir,scene.form[i],axis,sign,
                      physical||scene.form[i]||scene.shifted(i)?scene.side(i)*.5f:pitch*.5f,scene.halfSize(i));
  if(t>=best)continue;
  int localAxis=axis,localSide=sign;
  if(scene.turned(i)||scene.mitre[i].any()){
   V n=scene.mitre[i].any()?m.pickedFace(scene,i,sign*(axis+1),0,eye+ray*t).normal:
    rotate(scene.rotation(i),directionOf(axis+1)*float(sign));
   axis=ab(n.y)>=maxv(ab(n.x),ab(n.z))?1:ab(n.x)>ab(n.z)?0:2;
   sign=component(n,axis+1)<0?-1:1;
  }
  best=t;hit={i,axis,sign,t,localAxis,localSide,part};
 }
 return hit;
}
#include "screen_selection.hpp"
#include "free_pointer.hpp"
#include "part_pointer.hpp"
#include "brace_pointer.hpp"
#include "dock_pointer.hpp"
#include "assembly_panel.hpp"

static bool planeCell(const Scene& scene,V p,V ray,Cell origin,int axis,Cell& out,float offset=0){
 V d=position(origin,scene.phase)-p;
 float side=axis==0?ray.x:axis==1?ray.y:ray.z;
 if(ab(side)<.00001f)return false;
 float t=((axis==0?d.x:axis==1?d.y:d.z)+offset)/side;
 if(t<0||t>300)return false;
 out=gridCell(p+ray*t,scene.phase);
 if(axis==0)out.x=origin.x;else if(axis==1)out.y=origin.y;else out.z=origin.z;
 return inside(out);
}
inline void Application::studioPointer(){
 MapEditor& m=map;mapHover=-1;m.partCount=0;m.clearPlan();m.flushRow=m.aligned=false;m.propShift={};
 if(m.transform.active){
  if(input.blurred||input.right||hidden||meter.loads||meter.ruler)m.cancel();
  else screenSelect();
  return;
 }
 bool over=hidden||(input.y>63&&input.y<Ht-71&&input.x>247&&input.x<W-315&&
   !hover(W*.5f-222,73,400,44)&&!hover(W*.5f-306,Ht-122,560,39));
 if(m.dock.mode){
  auto& d=m.dock;d.hover={};d.show=d.ready=false;d.error=nullptr;
  if(input.blurred||hidden||meter.ruler||meter.loads)m.cancel();
  else if(over&&!overInstruments()&&!input.right&&!field.active())dockPointer();
  return;
 }
 bool marquee=m.dragging&&m.tool==SELECT&&m.screenMode;
 if(input.blurred||(!marquee&&(!over||overInstruments()))||input.right||field.active()||meter.ruler||meter.loads){
  if(m.groupStroke||m.movingXZ||m.placingFree||!input.hold||input.right||input.blurred)m.cancel();
  return;
 }
 if(input.click){
  notice=nullptr;
  if(input.key[16]&&(m.tool!=SELECT||!m.screenMode))changeTool(SELECT);
 }
 if(m.groupBrush()){
  if(input.click&&input.key[16])changeTool(SELECT);
  else{
   int hit=hitCell(scene,m,cam.p,cam.ray(input.x,input.y,W,Ht)).index;
   mapHover=hit;
   if(input.click){m.groupStroke=true;m.strokeChanged=false;}
   // Never repeat an eraser click onto the newly exposed layer.
   if(m.groupStroke&&(input.click||(m.groupTool==COAT&&input.hold))){
    if(hit>=0&&m.selected(scene,hit)){
     if(m.brushSelection(scene,m.groupTool,hit))mapChanged();
    }else if(input.click)notify("Эта деталь вне выделения");
   }
   if(!input.hold)m.groupStroke=m.strokeChanged=false;
   if(!m.selection.active)changeTool(SELECT);
   return;
  }
 }
 if(m.tool==SELECT&&m.screenMode){screenSelect();return;}
 V ray=cam.ray(input.x,input.y,W,Ht);Cell target={};
 Paint proposed=m.brush;V stampPoint={};bool freeStamp=m.onSurface&&m.floatingStamp();
 bool valid=false;
 bool stroke=(m.tool==BRUSH&&!m.placingBar())||m.tool==COAT||m.tool==ERASE;
 bool point=m.placingBar()||m.tool==FIXTURE||m.tool==PICK||m.tool==FILL||m.tool==STAMP;
 if(m.dragging){
  // A press, a hold and a release at the same pixel are one action.
  // Keep the original intersection plane, including the half-cell offset.
  float dx=(input.x-m.pressX)*S,dy=(input.y-m.pressY)*S;
  if(!m.paintedDrag&&dx*dx+dy*dy<16){target=m.anchor;valid=true;}
  else{
   m.paintedDrag=true;
   valid=planeCell(scene,cam.p,ray,m.anchor,m.normal,target,m.planeOffset);
  }
 }else{
  RayCell hit=hitCell(scene,m,cam.p,ray);
  m.normal=1;m.negative=false;m.planeOffset=0;m.faceSide=1;
  if(m.partBrush()){partPointer(hit.index);return;}
  if(m.tool==PICK){
   mapHover=hit.index;
   if(input.click&&mapHover>=0){
    bool whole=m.sampleBrush(scene,mapHover);
    changeTool(BRUSH);
    notify(whole?"Материал и свойства скопированы":"Скопирован материал. Форма кисти сохранена");
   }
   return;
  }
  bool singleCube=m.tool==BRUSH&&!m.brush.form&&!m.radius&&m.height==1&&!m.mirrorX&&!m.mirrorZ;
  if(m.continuous()||(m.onSurface&&singleCube&&hit.index>=0&&
       (scene.form[hit.index]==CUBOID||scene.shifted(hit.index)))){
   continuousPointer(ray,hit.index,hit.localAxis,hit.localSide,hit.distance);return;
  }
  bool empty=m.tool==FILL&&m.fillMode==EMPTY_FILL;
  bool needsBlock=m.tool==PICK||m.tool==COAT||m.tool==ERASE||(m.tool==FILL&&!empty);
  if(needsBlock&&m.onSurface&&hit.index>=0&&scene.form[hit.index]==CUBOID){
   if(input.click)notify("Для работы с этой деталью выберите Конструкции    K");
   return;
  }
  if(freeStamp){
   if(hit.index>=0){
    m.normal=hit.axis;m.faceSide=hit.side;stampPoint=cam.p+ray*hit.distance;
    if(scene.form[hit.index]==BLOCK)
     stampPoint+=directionOf(hit.axis+1)*(hit.side*(blockSide-pitch)*.5f);
   }else{
    float t=ab(ray.y)>.00001f?(m.floorPlane-cam.p.y)/ray.y:-1.f;
    if(t<=0||t>300){m.cancel();return;}
    stampPoint=cam.p+ray*t;
   }
   target=gridCell(stampPoint,scene.phase);valid=true;
  }else if((m.onSurface||m.tool==PICK)&&hit.index>=0){
   target=gridCell(scene.home[hit.index],scene.phase);
   m.normal=hit.axis;m.negative=hit.side<0;m.faceSide=hit.side;
   bool adjacent=!needsBlock&&m.tool!=SELECT&&(!m.replace||empty);
   if(m.tool==FIXTURE&&m.object<5)adjacent=hit.axis==1&&!m.aperture();
   m.planeOffset=hit.side*pitch*(adjacent?-.5f:.5f);
   if(m.replace||needsBlock)m.negative=!m.negative;
   if(scene.form[hit.index]==CUBOID&&adjacent){
    Cell end=lastCell(target,footprint(scene.paint(hit.index)));
    Cell at=gridCell(cam.p+ray*hit.distance,scene.phase);
    target=upper(target,lower(end,at));
    Cell face=hit.side>0?end:gridCell(scene.home[hit.index],scene.phase);
    if(hit.axis==0)target.x=face.x;else if(hit.axis==1)target.y=face.y;else target.z=face.z;
   }
   if(adjacent){
    if(m.placingBar()&&hit.side<0){
     Cell size=footprint(m.brush);
     if(hit.axis==0)target.x-=size.x-1;else if(hit.axis==1)target.y-=size.y-1;else target.z-=size.z-1;
    }
    if(hit.axis==0)target.x+=hit.side;else if(hit.axis==1)target.y+=hit.side;else target.z+=hit.side;
   }
   if(m.replace&&m.tool==BRUSH&&(m.placingBar()||(!m.radius&&m.height==1&&!m.mirrorX&&!m.mirrorZ)))
    proposed.shift=scene.shift[hit.index];
   if(m.tool==STAMP||m.tool==SELECT){
    if(hit.axis!=1&&ab(ray.y)>.00001f){
     V delta=scene.home[hit.index]-cam.p;
     float t=((hit.axis==0?delta.x:delta.z)+hit.side*.5f*pitch)/(hit.axis==0?ray.x:ray.z);
     m.planeOffset=ray.y*t-delta.y;
    }
    m.normal=1;m.negative=false;
   }
   valid=inside(target);
  }else if(!m.onSurface||!needsBlock){
   valid=planeCell(scene,cam.p,ray,{0,m.level,0},1,target);
  }
 }
 if(!valid){if(!input.hold)m.cancel();return;}
 m.tip=target;mapHover=m.at(target);
 if(input.click&&!m.dragging){
  m.anchor=m.last=target;m.dragging=true;m.strokeChanged=m.paintedDrag=false;
  m.pressX=input.x;m.pressY=input.y;
 }
 Cell a=m.dragging?(stroke?m.last:m.anchor):target;
 if(m.tool==SELECT){
  if(m.dragging)m.select(a,target);
 }else{
  Paint original=m.brush;
  m.brush=proposed;m.preview(scene,a,target,freeStamp?&stampPoint:nullptr);m.brush=original;m.propShift={};
  int count=m.changes(scene);
  if(m.dragging&&(stroke||point||!input.hold)){
   bool firstMember=m.framing()&&!scene.hasMembers();
   if(m.overflow)notify("За границей карты или превышен лимит деталей    P");
   else if(m.blocked)notify("Здесь уже есть деталь. Выберите другую точку");
   else if(m.apply(scene)){
    if(firstMember&&scene.hasMembers())options.flex=1;
    if(m.tool==FILL){
     static char done[100];formatText(done,"Готово    /    %d блоков        Z    Отменить",count);notify(done);
    }
    mapChanged();m.clearPlan();
   }
   else if(input.click&&m.tool==FIXTURE)notify(m.aperture()?"Выберите стену для проёма":"Здесь уже стоит объект");
   else if(input.click&&m.tool==STAMP)fault="Место занято. Включите замену или выберите другое место";
  }
 }
 m.last=target;
 if(!input.hold||point){m.dragging=false;m.strokeChanged=false;}
}

static void toolGlyph(float x,float y,int k,u32 c){
 auto l=[=](float a,float b,float d,float e){line(x+a,y+b,x+d,y+e,1.8f,c);};
 auto square=[=](float r){l(-r,-r,r,-r);l(r,-r,r,r);l(r,r,-r,r);l(-r,r,-r,-r);};
 switch(k){
 case BRUSH:l(-3,1,5,-7);l(-1,4,8,-5);l(5,-7,8,-5);circle(x-4,y+4,3.8f,c);break;
 case LINE:l(-6,6,6,-6);circle(x-6,y+6,2.7f,c);circle(x+6,y-6,2.7f,c);break;
 case BOX:cube(x,y,8,c);break;
 case FRAME:square(7);square(3);break;
 case COAT:rect(x-8,y-7,13,6,c);l(5,-4,8,-4);l(8,-4,8,1);l(8,1,0,1);l(0,1,0,8);break;
 case ERASE:l(-7,2,2,-7);l(2,-7,8,-1);l(8,-1,0,7);l(-2,7,-7,2);l(-3,-2,3,4);l(-2,7,8,7);break;
 case FILL:l(-7,0,0,-7);l(0,-7,7,0);l(7,0,0,7);l(0,7,-7,0);l(-5,-7,0,-2);l(-6,1,6,1);circle(x+8,y+5,2,c);break;
 case PICK:l(-6,4,3,-5);l(-4,6,5,-3);l(0,-6,6,0);circle(x+5,y-5,3,c);circle(x-6,y+6,1.8f,c);break;
 case SELECT:for(float j=-7;j<7;j+=5){l(j,-7,j+3,-7);l(j,7,j+3,7);l(-7,j,-7,j+3);l(7,j,7,j+3);}break;
 case STAMP:l(-7,6,7,6);l(-7,3,7,3);l(-7,3,-2,-1);l(7,3,2,-1);circle(x,y-4,4,c);break;
 }
}
static void swatch(float x,float y,u32 c){
 auto dark=[=](int v){return ((c>>16)*v/100<<16)|(((c>>8)&255)*v/100<<8)|((c&255)*v/100);};
 Point t{x,y-11},l{x-10,y-6},r{x+10,y-6},o{x,y-1},a{x-10,y+5},b{x,y+11},d{x+10,y+5};
 tri(t,l,o,c);tri(t,o,r,c);tri(l,a,o,dark(89));tri(a,b,o,dark(89));tri(r,o,d,dark(64));tri(d,b,o,dark(64));
}

// End-view symbols for the sections in the member catalogue.
static void sectionGlyph(float x,float y,int k,u32 c){
 if(k==PLAIN){rect(x-9,y-5,18,10,c);return;}
 if(k<=SLAB){
  if(k==COLUMN)rect(x-4,y-9,8,18,c);
  else if(k==BEAM)rect(x-10,y-3,20,6,c);
  else{rect(x-10,y-6,20,10,c);rect(x-10,y+6,20,2,c);}
  return;
 }
 if(k!=ANGLE)rect(x-9,y-9,18,3,c);
 if(k!=TEE)rect(x-9,y+6,18,3,c);
 rect(x+(k==TEE||k==I_BEAM?-1.5f:-9.f),y-9,3,18,c);
 if(k==TUBE)rect(x+6,y-9,3,18,c);
}

inline void Application::studioUI(){
 showingExtension=false;
 MapEditor& m=map;auto& key=input.press;bool ctrl=input.key[17];
 char s[192];
 rect(0,0,W,59,0x11171e);rect(0,58,W,1,border);
 cube(30,29,15,orange);label(56,28,"SimBox",24);
 rect(160,15,1,29,border);label(178,29,m.dirty?"Карта  *":"Карта",16,orange);
 bool fresh=btn(258,12,83,34,"Новая",0,14)||(ctrl&&key['N']);
 bool example=btn(347,12,106,34,"Павильон",0,14);
 bool open=btn(459,12,95,34,"Открыть",0,14)||(ctrl&&key['O']);
 bool save=btn(560,12,110,34,"Сохранить",0,14)||(ctrl&&key['S']);
 if(fresh||example){
  m.history.mark(scene,&options);options.flex=0;
  Limits limits=scene.limits;Recipes previous=scene.recipes;
  if(example){if(m.construction)buildMode(false);pavilion(scene,m);}
  else{
   scene.make(3);scene.dims={1.f,1.f};
   m.atHeight=m.replace=false;
   if(m.construction){m.resizeBar(scene,false);m.syncSize(scene);}
   else{m.brush=palette[0].paint;setMaterial(0);}
  }
  scene.recipes=previous;scene.limits=limits;scene.limits.blocks=maxv(scene.n,limits.blocks);
  syncTools();
  if(!m.construction)setMaterial(m.brush.surface.kind);
  mapChanged(true);m.dirty=true;m.onSurface=true;changeTool(BRUSH);
 }
 if(open||save)fileCommand(save,false);
 rect(687,15,1,29,border);
 bool undo=btn(704,12,104,34,"Отмена   Z",0,14)||key['Z'];
 bool redo=btn(814,12,106,34,"Повтор   Y",0,14)||key['Y'];
 if(undo||redo){
  float oldEdge=scene.dims.edge;
  if(m.undo(scene,redo,options)){
   if(oldEdge!=scene.dims.edge&&!m.brush.recipe)setMaterial(m.brush.surface.kind);
   syncTools();
   mapChanged();
  }else notify("История пуста");
 }
 if(btn(W-274,12,142,34,"К сцене    Esc",0,14)||key[27]){m.cancel();building=false;edit();return;}
 if(btn(W-124,12,108,34,"Запечь",2,15)||key[32]){start(false);return;}
 const char* names[]={"Кисть","Линия","Блок","Контур","Покраска","Ластик","Заливка","Пипетка","Выделение","Штамп"};
 const char* keys[]={"1","2","3","4","5","6","7","8","9","V"};
 float x=16,y=75,w=218;
 box(x,y,w,391,panel,9);
 const char* objects[]={"Стеклянная панель","Окно","Оконный проём","Дверь","Дверной проём","Стол","Стул","Растение","Светильник","Стеллаж"};
 auto selectMember=[&](int kind){
  if(!m.recallTool(scene,kind,meter.densityInput)){
   m.chooseMember(scene,kind);meter.densityInput=true;
  }
  m.onSurface=true;m.replace=false;notice=nullptr;
 };
 // The mode bar is always visible, including during selection or a
 // material operation. Input is routed in studioFrame before placement.
 btn(x+7,y+7,72,30,"Кубы",!m.construction,14);
 btn(x+83,y+7,128,30,"Конструкции  K",m.construction,13);
 if(!ctrl&&key['O']){
  if(m.construction)notify("Объекты находятся в режиме Кубы    K");
  else if(m.tool==FIXTURE)changeTool(BRUSH);
  else{m.chooseObject(1);m.orientation=0;}
 }
 bool catalog=m.tool==FIXTURE;
 if(!catalog)for(int i=0;i<10;i++)if(key[int(keys[i][0])]&&(!ctrl||i==STAMP))changeTool(i);
 if(m.construction&&m.tool==BRUSH){
  for(int row=0;row<=TUBE;row++){
   int k=row==TUBE?PLAIN:row+1;
   float t=y+43+row*30;
   float rowWidth=k==BEAM||k==COLUMN?103:w-16;
   bool active=m.brush.member.kind==k&&!m.addingMember(),hot=hover(x+8,t,rowWidth,29);
   if(active||hot)box(x+8,t,rowWidth,29,active?0x523522:0x303a45);
   if(active)rect(x+8,t+4,3,21,orange);
   sectionGlyph(x+27,t+14,k,active?orange:muted);
   label(x+48,t+14,memberName(k),14,active?orange:white);
   if(hot&&input.click)selectMember(k);
   if(k==COLUMN&&btn(x+115,t,95,29,"Вставка",m.dock.mode==m.INSERT_DOCK,14)){
    if(m.dock.mode==m.INSERT_DOCK)m.cancel();
    else{
     if(m.brush.member.kind!=BEAM)selectMember(BEAM);
     m.toggleDock(m.INSERT_DOCK);notice=nullptr;
    }
   }
   if(k==BEAM&&btn(x+115,t,95,29,"Подкос",m.dock.mode==m.BRACE_DOCK,14)){
    if(m.dock.mode==m.BRACE_DOCK)m.cancel();
    else{
     if(m.brush.member.kind!=BEAM)selectMember(BEAM);
     beginBrace(m);notice=nullptr;
    }
   }
  }
  Member& r=m.brush.member;
  if(m.dock.mode==m.INSERT_DOCK){
   label(x+14,y+329,"Вставка по двум граням",14,orange);
  }else if(m.dock.mode==m.BRACE_DOCK){
   label(x+14,y+329,"Подкос по двум точкам",14,orange);
  }else if(r.kind){
   label(x+12,y+329,r.kind==SLAB?"Нормаль":"Ось",13,muted);
   const char* axes[]={"X","Y","Z"};
   float prev=paintVolume(m.brush,scene.dims.edge);
   for(int i=1;i<=3;i++)if(btn(x+77+(i-1)*45,y+315,41,27,axes[i-1],r.axis()==i,14)&&i!=r.axis()){
    m.orientMember(i,false);m.resizeBar(scene,meter.densityInput,prev);m.syncSize(scene);
   }
  }else label(x+14,y+329,"Сплошное сечение",13,muted);
  if(m.dock.mode==m.INSERT_DOCK){
   label(x+14,y+361,"Размеры по краям опор",13,muted);
  }else if(m.dock.mode==m.BRACE_DOCK){
   label(x+14,y+361,"Запилы по опорам",14,muted);
  }else if(r.profile()){
   float u=scene.dims.unit();
   number(x+10,y+346,198,"Стенка, мм",m.wallMM,.5f*u,r.maxWall(m.brush.span)*1000*u,1,"%.2f");
  }else{
   formatText(s,"Объём    %.5g м³",double(paintVolume(m.brush,scene.dims.edge)));
   label(x+14,y+361,s,14,muted);
  }
 }else if(m.construction){
  const int edits[]={BRUSH,SELECT,COAT,ERASE,FILL,PICK,STAMP};
  for(int i=0;i<7;i++){
   int op=edits[i];float t=y+44+i*36;
   bool active=(m.groupBrush()?m.groupTool:m.tool)==op,hot=hover(x+8,t,w-16,34);
   if(active||hot)box(x+8,t,w-16,34,active?0x523522:0x303a45);
   if(active)rect(x+8,t+4,3,26,orange);
   u32 c=active?orange:muted;
   if(op==BRUSH)sectionGlyph(x+27,t+17,m.brush.member.kind,c);
   else toolGlyph(x+27,t+17,op,c);
   label(x+49,t+17,op==BRUSH?"К деталям":names[op],14,active?orange:white);
   label(x+w-22,t+17,keys[op],13,c,2);
   if(hot&&input.click)changeTool(op);
  }
  rect(x+12,y+306,194,1,border);
  label(x+14,y+327,"Текущая деталь",13,muted);
  label(x+14,y+355,m.brush.shapeTitle(),16,white);
  label(x+w-14,y+355,palette[m.brush.surface.kind].title,13,muted,2);
 }else for(int i=0;i<10;i++){
  float t=y+44+i*34;
  bool active=catalog?m.object==i:(m.groupBrush()?m.groupTool:m.tool)==i,hot=hover(x+8,t,w-16,32);
  if(active||hot)box(x+8,t,w-16,32,active?0x523522:0x303a45);
  if(active)rect(x+8,t+4,3,24,orange);
  u32 c=active?orange:muted;
  if(catalog){
   u32 shades[]={0x70bbcf,0xaccdd2,0xa0abb2,0xb37c4a,0xa0abb2,0xe3b87c,0xcf9e69,0x73a87a,0xf5c15d,0xbc8a5d};
   if(i==2||i==4)toolGlyph(x+26,t+16,FRAME,c);
   else swatch(x+26,t+16,shades[i]);
   label(x+44,t+16,objects[i],14,active?orange:white);
  }else{toolGlyph(x+28,t+16,i,c);label(x+49,t+16,names[i],14.5f,active?orange:white);}
  label(x+w-22,t+16,keys[i],13,c,2);
  if((hot&&input.click)||(catalog&&key[int(keys[i][0])])){
   if(catalog)m.chooseObject(i);else changeTool(i);
  }
 }
 y=477;box(x,y,w,190,panel,9);
 if(m.dock.mode==m.INSERT_DOCK)formatText(s,"Вставка");
 else if(m.dock.mode==m.BRACE_DOCK)formatText(s,"Сечение подкоса, м");
 else if(m.framing())formatText(s,"%s, м",m.brush.shapeTitle());
 if(fastener.open){
  formatText(s,"№ %d / %d",fastener.a+1,fastener.b+1);
  label(x+15,y+21,s,minv(15.f,15.f*92/maxv(1.f,width(s,15))));
  label(x+w-15,y+21,removableJoint(fastener.kind)?"Разъёмное":"Неразъёмное",12,0x86e5e8,2);
 }else label(x+15,y+21,m.framing()?s:m.placingBar()?"Размеры бруса, м":m.groupBrush()?"Только выделение":"Параметры",16);
 if(m.dock.mode==m.INSERT_DOCK){
  label(x+14,y+45,"Крепление к деталям",13,muted);
  int kinds[]={0,BOLT,GLUE,ANCHOR};
  const char* names[]={"Нет","Болты","Клей","Анкеры"};
  for(int i=0;i<4;i++)if(btn(x+11+100*(i%2),y+59+33*(i/2),96,29,names[i],m.insertJoint==kinds[i],13))
   m.insertJoint=kinds[i];
  if(m.dock.ready){
   auto& d=m.history.temp;
   formatText(s,"Объём    %.5g м³",double(paintVolume(d.paint(d.n-1),d.dims.edge)));
   label(x+14,y+140,s,14,0x86e5e8);
   formatText(s,"Масса    %.5g кг",double(d.kg[d.n-1]));
   label(x+14,y+166,s,14,white);
  }else label(x+14,y+148,"Форма по зазору",14,muted);
 }else if(m.dock.mode==m.BRACE_DOCK){
  float u=scene.dims.unit();
  number(x+10,y+39,198,"Высота",m.braceHeightM,.01f*u,64*pitch*u,.01f,"%.3f");
  number(x+10,y+75,198,"Ширина",m.braceWidthM,.01f*u,80*pitch*u,.01f,"%.3f");
  if(m.dock.ready){
   const auto& d=m.history.temp;
   formatText(s,"Длина    %.4g м",double(d.span[d.n-1].x*u));
   label(x+15,y+117,s,14,0x86e5e8);
   float rise=ab(rotate(d.rotation(d.n-1),directionOf(1)).y);
   formatText(s,"Наклон    %.2f°",90-acos(minv(rise,1.f))*57.29578);
   label(x+15,y+144,s,14,white);
   formatText(s,"Масса    %.5g кг",double(d.kg[d.n-1]));
   label(x+15,y+170,s,14,white);
  }else label(x+15,y+131,"Длина по двум точкам",13,muted);
 }else if(m.placingBar()){
  float u=scene.dims.unit();
  number(x+10,y+39,198,"X   Длина",m.meters.x,.01f*u,80*pitch*u,.01f,"%.3f");
  number(x+10,y+75,198,"Y   Высота",m.meters.y,.01f*u,64*pitch*u,.01f,"%.3f");
  number(x+10,y+111,198,"Z   Глубина",m.meters.z,.01f*u,80*pitch*u,.01f,"%.3f");
  bool profile=m.brush.member.profile();
  m.commitDimensions(scene,meter.densityInput);
  if(btn(x+10,y+148,profile?87:198,30,profile?"X / Z   R":"Повернуть   X / Z     R",0,14)||key['R']){
   m.brush.yaw();m.syncSize(scene);m.cancel();
  }
  if(profile&&(btn(x+101,y+148,107,30,"Сечение   J",0,13)||key['J'])){
   float before=paintVolume(m.brush,scene.dims.edge);
   m.orientMember(0,true);m.resizeBar(scene,meter.densityInput,before);m.syncSize(scene);
  }
 }else if(catalog){
  if(m.object<5){
   integer(x+10,y+39,198,"Ширина",m.wide,1,16);
   integer(x+10,y+75,198,"Высота",m.tall,1,16);
   integer(x+10,y+111,198,"Глубина",m.depth,1,8);
  }else{
   label(x+15,y+64,"Занимает одну ячейку",14,muted);
   label(x+15,y+95,"Привязка к поверхности",13,muted);
  }
  formatText(s,"Повернуть   R     %d°",90*m.orientation);
  if(btn(x+10,y+148,198,30,s,0,14)||key['R']){m.orientation=(m.orientation+1)%4;m.cancel();}
 }else if(m.tool==STAMP){
  formatText(s,"%d блоков   /   %d°",m.copied,m.turns*90);label(x+16,y+57,s,14,muted);
  if(btn(x+10,y+81,198,30,"Повернуть     R",0,14))m.turns=(m.turns+1)%4;
 }else if(m.groupBrush()){
  formatText(s,"Выбрано   %d",m.selectionCount(scene));label(x+14,y+50,s,14,0x86e5e8);
  label(x+14,y+77,m.groupTool==COAT?"Ведите по деталям":m.groupTool==ERASE?"ЛКМ удаляет деталь":"ЛКМ заливает соседей",13);
  if(m.groupTool==FILL){
   label(x+14,y+98,"из одного материала",13,muted);
   if(btn(x+10,y+109,198,30,"Учитывать свойства",m.strict,13))m.strict=!m.strict;
  }else label(x+14,y+103,m.groupTool==ERASE?"Del удаляет группу":"Форма сохранится",13,muted);
  if(btn(x+10,y+146,198,32,"К выделению    9",0,14))changeTool(SELECT);
 }else if(fastener.open){
  auto& f=fastener;
  JointSite site;
  if(f.flexible()){
   anchorControls(x,y,w);
  }else if(jointSite(scene,f.draft(),site)){
   float scale=scene.dims.unit();
   formatText(s,"Контакт    %.4g м²",site.area*scale*scale);
   label(x+15,y+50,s,14,0x86e5e8);
   if(f.point()){
    auto axis=[&](V d){
     V t=rotate(unturn(scene.rotation(f.a)),d);
     return ab(t.x)>.5f?"X":ab(t.y)>.5f?"Y":"Z";
    };
    formatText(s,"U по %s      V по %s",axis(site.u),axis(site.v));
    label(x+15,y+79,s,14,white);
    label(x+15,y+103,"Оси первой детали",13,muted);
   }else label(x+15,y+82,f.kind==WELD?"Жёсткий стык":"По площади контакта",14,muted);
   rect(x+15,y+119,w-30,1,border);
   int layer=-1,points=0;
   for(int k=0;k<scene.jointCount;k++){
    auto c=scene.joints[k];
    if(!m.linksPair(c,f.a,f.b)||tetherJoint(c.kind))continue;
    if(pointJoint(c.kind))points++;
    else layer=k;
   }
   if(layer>=0){
    auto c=scene.joints[layer];
    formatText(s,"%s    %.5g кН",fastenerName(c.kind),double(c.limit));
    label(x+15,y+140,s,minv(14.f,14.f*188/maxv(1.f,width(s,14))),0x65efce);
   }else label(x+15,y+140,f.kind==HINGE?"Совместите оси петель":"Без сплошного слоя",13,muted);
   formatText(s,"Точечных креплений    %d",points);
   label(x+15,y+164,s,13,white);
  }else{
   label(x+15,y+59,"Для стыка нужен",14,muted);
   label(x+15,y+85,"контакт граней.",14,muted);
   label(x+15,y+132,"Проверьте зазор",14,white);
   label(x+15,y+157,"между деталями.",14,white);
  }
 }else if(m.tool==SELECT){
  if(m.construction){
   label(x+15,y+56,m.selectionCount(scene)==1?"Enter    Инспектор":"ЛКМ    Видимые детали",14,muted);
  }else if(btn(x+10,y+39,96,31,"На экране",m.screenMode,13)&&!m.screenMode)changeTool(SELECT);
  if(!m.construction&&btn(x+111,y+39,97,31,"По слоям",!m.screenMode,13)&&m.screenMode){
   m.cancel();m.clearSelection();m.screenMode=false;
  }
  if(m.screenMode&&m.selection.active){
   const char* actions[]={"Перемещение","Вращение","Размер"};
   const char* shortcuts[]={"G","J","N"};
   for(int i=0;i<3;i++){
    float top=y+77+35*i;
    bool use=m.handleMode==i;
    if(btn(x+10,top,198,30,"",use)||(!ctrl&&key[int(shortcuts[i][0])])){
     m.cancel();m.handleMode=i;materialTab=false;notice=nullptr;
    }
    label(x+23,top+15,actions[i],14,use?orange:white);
    label(x+194,top+15,shortcuts[i],13,use?orange:muted,2);
   }
  }else if(m.screenMode){
   label(x+14,y+92,"ЛКМ    Видимая деталь",13,white);
   label(x+14,y+118,"Рамка   Только видимые",13,muted);
   label(x+14,y+145,"Shift    Добавить / убрать",13,muted);
   label(x+14,y+169,"Ctrl + ЛКМ    Двигать",13,muted);
  }else{
   if(btn(x+10,y+82,198,30,"На всю высоту",m.fullHeight,14))m.fullHeight=!m.fullHeight;
   if(!m.fullHeight)integer(x+10,y+125,198,"Высота",m.height,1,64);
   else label(x+12,y+140,"Рамка по сетке X / Z",13,muted);
  }
 }else if(m.tool==PICK){
  label(x+15,y+57,"ЛКМ   Взять образец",14,white);
  label(x+15,y+92,"Из другого режима",14,muted);
  label(x+15,y+116,"копируется только",14,muted);
  label(x+15,y+140,"материал",14,muted);
 }else if(m.partBrush()){
  label(x+14,y+57,m.tool==ERASE?"Удалить деталь":m.tool==COAT?"Красить по одной":"Залить соседние",15);
  label(x+14,y+88,"Брус и детали каркаса",13,muted);
  if(m.tool==FILL){
   label(x+14,y+111,"С общими гранями",13,muted);
   if(btn(x+10,y+140,198,33,"Учитывать свойства",m.strict,13))m.strict=!m.strict;
  }else label(x+14,y+118,"9   Выбрать группу",14,muted);
 }else if(m.tool==FILL){
  const char* captions[]={"Грань","Объём","Контур"};
  for(int i=0;i<3;i++)if(btn(x+9+68*i,y+40,64,31,captions[i],m.fillMode==i,13)){
   m.fillMode=FillMode(i);m.cancel();notice=nullptr;
   if(i==EMPTY_FILL)m.onSurface=false;
   else if(!m.slice)m.onSurface=true;
  }
  bool empty=m.fillMode==EMPTY_FILL;
  label(x+12,y+94,empty?"Замкните границу":m.fillMode==FACE_FILL?"Одна плоскость":"Все соседние слои",14,white);
  label(x+12,y+117,empty?"на выбранном слое":"из одного материала",14,muted);
  if(empty)label(x+12,y+157,"ЛКМ внутри контура",14,orange);
  else if(btn(x+10,y+140,198,33,"Учитывать свойства",m.strict,13))m.strict=!m.strict;
 }else{
  if(m.tool==BRUSH||m.tool==LINE||m.tool==COAT||m.tool==ERASE){
   integer(x+10,y+40,198,"Радиус",m.radius,0,9);
   if(btn(x+10,y+113,96,29,"Круг",m.round,13))m.round=true;
   if(btn(x+110,y+113,98,29,"Квадрат",!m.round,13))m.round=false;
  }else label(x+15,y+53,"Потяните от угла к углу",14,muted);
  integer(x+10,y+77,198,"Высота",m.height,1,64);
 }
 if(!catalog&&!m.construction&&!m.placingBar()&&m.tool!=PICK&&m.tool!=FILL&&m.tool!=SELECT&&m.tool!=STAMP){
  label(x+12,y+165,"Зеркало",14,muted);
  if(btn(x+92,y+151,56,28,"X",m.mirrorX,14))m.mirrorX=!m.mirrorX;
  if(btn(x+152,y+151,56,28,"Z",m.mirrorZ,14))m.mirrorZ=!m.mirrorZ;
 }else if(m.tool==STAMP)label(x+12,y+159,"Ctrl+C    /    Ctrl+V",14,muted);

 x=W-304;y=75;w=288;
 int count=m.selectionCount(scene);
 if(!meter.loads){
 if(m.groupBrush()&&m.groupTool==ERASE){
  box(x,y,w,171,panel,9);
  label(x+15,y+24,"Ластик",17);
  formatText(s,"Выбрано деталей    %d",count);label(x+15,y+55,s,14,0x86e5e8);
  if(btn(x+12,y+76,264,40,"Удалить выделение    Del",1,14))key[46]=true;
  label(x+15,y+143,"Z    Отменить удаление",14,muted);
 }else if(m.tool==SELECT&&!materialTab&&!m.groupBrush()){selectionPanel();if(m.itemEdit.open)return;}
 else if(catalog){
  box(x,y,w,292,panel,9);
  label(x+16,y+26,objects[m.object],18);
  float unit=scene.dims.spacing();
  formatText(s,"%.2f × %.2f м",m.wide*unit,m.tall*unit);
  label(x+16,y+70,"Габариты",14,muted);label(x+270,y+70,s,14,white,2);
  formatText(s,"%d × %d × %d",m.wide,m.tall,m.depth);
  label(x+16,y+99,"Ячейки",14,muted);label(x+270,y+99,s,14,white,2);
  if(m.object<5){
   label(x+16,y+135,"Укажите нижний угол на стене.",14);
   label(x+16,y+160,m.aperture()?"Красные блоки будут удалены.":"Объект заменит блоки стены.",14,orange);
   label(x+16,y+185,"Глубина задаёт толщину выреза.",14,muted);
  }else{
   label(x+16,y+135,"Наведите на пол или опору.",14);
   label(x+16,y+160,"R   Повернуть на 90°",14,orange);
  }
  label(x+16,y+215,"Z   Отменить установку",14,muted);
  if(btn(x+12,y+243,264,35,"К инструментам    O",0,14))changeTool(BRUSH);
 }else{
 box(x,y,w,447,panel,9);
 if(m.construction||m.groupBrush()||m.tool==SELECT){
  label(x+14,y+23,m.tool==SELECT?"Материал выделения":m.partBrush()?"Материал кисти":"Материал детали",15);
  label(x+w-14,y+23,palette[m.brush.surface.kind].title,14,orange,2);
 }else{
  const int forms[]={BLOCK,SPHERE,PRISM,PRISM_X};
  const int left[]={9,50,91,154,217};
  for(int j=0;j<4;j++){
   int type=forms[j];
   if(btn(x+left[j],y+8,left[j+1]-left[j]-3,29,formTitle(type),m.brush.form==type,12.f))setForm(type);
  }
  if(btn(x+217,y+8,63,29,"Объекты",0,12)){m.chooseObject(1);m.orientation=0;}
 }
 for(int k=0;k<materialCount;k++){
  int slot=k==tempered?5:k>4?k+1:k;
  float a=x+11+(slot<6?(slot%2)*136:(slot-6)*91),b=y+45+minv(3,slot/2)*41;
  float size=slot<6?130:85;
  bool active=!m.brush.recipe&&m.brush.surface.kind==k;
  box(a,b,size,36,active?orange:hover(a,b,size,36)?0x516070:well,6);
  if(active)box(a+1.5f,b+1.5f,size-3,33,0x382a22,5);
  swatch(a+(slot<6?17:13),b+18,palette[k].rgb);
  const char* text=k==annealed?"Стекло обыч.":palette[k].title;
  label(a+(slot<6?32:25),b+18,text,slot<4?14:12,active?orange:white);
  if(clicked(a,b,size,36)){
   setMaterial(k);
   if(glazing(k))notify(k==annealed?"Незакалённое стекло   /   Крупные острые осколки":"Закалённое стекло   /   Мелкие фрагменты по всему листу");
  }
 }
 Surface& props=m.brush.surface;
 bool elasticBrush=m.brush.member.kind?options.flex||!scene.hasMembers():m.brush.form==BLOCK&&options.realisticCubes;
 if(elasticBrush){
  auto law=materialLaw(props);
  formatText(s,"Модуль Юнга   %.4g ГПа",law.E*1.e-9);
  label(x+13,y+214,s,12,0x86e5e8);
  label(x+w-13,y+214,"Пределы    I",12,muted,2);
 }
 float size=paintVolume(m.brush,scene.dims.edge);
 if(m.addingMember()){
  label(x+13,y+237,"Масса по объёму детали",13,muted);
  float rho=scene.recipes.has(m.brush.recipe)?scene.recipes.get(m.brush.recipe).rho:densities[props.kind];
  label(x+13,y+272,"Плотность",14,muted);
  formatText(s,"%.5g кг/м³",double(rho));label(x+w-14,y+272,s,14,0x86e5e8,2);
 }else{
 if(btn(x+12,y+224,127,27,meter.densityInput?"Ввод массы":"Ввод плотности",0,12.5f)){
  meter.densityInput=!meter.densityInput;
  meter.rho=m.brush.kg/size;
 }
 if(meter.densityInput){
  formatText(s,"%.6g кг",double(m.brush.kg));
  if(field.real!=&meter.rho)meter.rho=m.brush.kg/size;
  number(x+13,y+258,262,"Плотность, кг/м³",meter.rho,.000001f/size,1.e9f/size,10,"%.5g");
  m.brush.kg=clamp(meter.rho*size,.000001f,1.e9f);
 }else{
  formatText(s,"%.6g кг/м³",double(m.brush.kg/size));
  number(x+13,y+258,262,"Масса, кг",m.brush.kg,.000001f,1.e9f,1,"%.5g");
 }
 label(x+w-14,y+237,s,13,0x86e5e8,2);
 }
 if(!m.brush.form)number(x+13,y+295,262,"Сцепление",props.bond,0,10,.05f,"%.2f");
 else if(m.framing()){
  if(scene.hasMembers()){
   if(btn(x+13,y+295,options.flex?154:262,28,options.flex?"Изгиб и излом   Вкл":"Изгиб и излом     Выкл",options.flex,13))toggleFlex();
   modelButton(x+171,y+295,104,28);
  }else label(x+13,y+309,"Изгиб и излом    /    Авто",14,orange);
 }else if(m.construction)label(x+13,y+309,m.placingBar()?"Брус    /    Жёсткая деталь":"Размеры деталей сохранятся",13,muted);
 else label(x+13,y+309,"Свободное тело   /   Без сцепления",13,muted);
 number(x+13,y+332,262,"Прочность",props.hardness,.05f,10,.05f,"%.2f");
 number(x+13,y+369,262,"Трение",props.friction,0,2,.02f,"%.2f");
 number(x+13,y+406,262,"Отскок",props.restitution,0,1,.02f,"%.2f");
 y=533;box(x,y,w,134,panel,9);
 if(m.addingMember()){
  bool second=m.dock.source.valid();
  label(x+14,y+19,second?"2    Щёлкните по второй опоре":"1    Щёлкните по первой опоре",14,0x77ead5);
  label(x+14,y+42,"Земля — опора без крепежа",13,muted);
  if(m.dock.mode==m.INSERT_DOCK&&!m.insertJoint)label(x+14,y+73,"Свободный контакт и трение",13,muted);
  else number(x+13,y+56,262,"Прочность, кН",m.limitKN,.01f,1.e8f,1,"%.5g");
  if(second&&btn(x+12,y+92,125,31,"Сначала",0,14))m.dock.source={};
  if(btn(x+(second?143:12),y+92,second?133:264,31,"Закончить   Esc",0,13))m.cancel();
 }else if(m.placingBar()){
  if(btn(x+11,y+7,m.spanTool()?116:266,30,m.keepAxes?"Оси мира":"Наклон грани",m.onSurface&&!m.keepAxes&&!m.atHeight&&!m.dock.mode,13)){
   m.keepAxes=!m.keepAxes;m.cancel();m.atHeight=false;m.onSurface=true;m.replace=false;
  }
  if(m.spanTool()&&(btn(x+133,y+7,144,30,"По опорам   C",m.dock.mode==m.SPAN_DOCK,14)||(!ctrl&&key['C']))){
   m.toggleDock(m.SPAN_DOCK);m.onSurface=true;m.replace=m.atHeight=false;notice=nullptr;
  }
  if(m.dock.mode==m.SPAN_DOCK){
   label(x+15,y+57,m.dock.source.valid()?"2    Укажите вторую опору":"1    Укажите первую опору",14,white);
   if(m.dock.ready&&m.amount){
    auto ink=m.inks[0];V axis=rotate(ink.rotation(),directionOf(ink.member.axis()));
    float angle=90-float(acos(clamp(ab(axis.y),0.f,1.f)))*57.29578f;
    formatText(s,"Длина  %.3f м     Угол  %.2f°",double(component(ink.span,ink.member.axis())*scene.dims.unit()),double(angle));
    label(x+15,y+84,s,14,0x77ead5);
   }else label(x+15,y+84,"Можно выбрать землю",13,muted);
   label(x+15,y+110,"Esc    Закончить без установки",13,muted);
  }else{
  if(btn(x+11,y+43,84,32,"Авто",m.onSurface&&!m.alignMode,13)){m.onSurface=true;m.alignMode=0;m.replace=false;}
  if(btn(x+100,y+43,84,32,"Центр",m.onSurface&&m.alignMode==1,13)){m.onSurface=true;m.alignMode=1;m.replace=false;}
  if(btn(x+189,y+43,88,32,"Курсор",m.onSurface&&m.alignMode==2,13)){m.onSurface=true;m.alignMode=2;m.replace=false;}

  if(m.atHeight){
   if(btn(x+11,y+85,118,32,"Отпустить  X",1,12))m.atHeight=false;
   number(x+133,y+87,144,"м",m.heightM,0,64*pitch*scene.dims.unit(),.01f,"%.3f");
  }else{
   if(btn(x+11,y+85,138,32,m.autoHeight?"Верх опор  Вкл":"Верх опор  Выкл",m.autoHeight&&m.onSurface,13)){
    m.autoHeight=!m.autoHeight;m.onSurface=true;m.replace=false;
   }
   if(btn(x+155,y+85,122,32,"Высота   X",0,13)){
    m.atHeight=true;m.onSurface=true;m.replace=false;
   }
  }
  }
 }else if(m.groupBrush()){
  formatText(s,"Выбрано деталей    %d",count);label(x+14,y+24,s,15);
  if(btn(x+12,y+46,264,35,m.groupTool==COAT?"Покрасить всё    Enter":"Залить всё    Enter",2,14)||key[13]){
   m.cancel();
   if(m.brushSelection(scene,m.groupTool)){mapChanged();notify("Материал выделенных деталей изменён");}
   else notify("Свойства уже совпадают");
   m.strokeChanged=false;
  }
  label(x+14,y+106,"9    Вернуться к перемещению",13,muted);
 }else if(m.tool==SELECT){
 if(btn(x+11,y+7,266,30,"К выделению и соединениям",1,13))materialTab=false;
 bool all=btn(x+11,y+44,m.construction?266:130,34,m.construction?"Применить материал":"Все свойства",count?1:0,13)||key[13];
 bool bond=!m.construction&&btn(x+147,y+44,130,34,"Только сцепление",count?1:0,12.5f);
 if(all||bond){
  if(count){
   if(m.editSelected(scene,false,bond)){
    mapChanged();notify(bond?"Сцепление изменено. Остальные свойства сохранены":"Материал и свойства применены");
   }else if(m.blocked)notify("Форма пересекается с соседней деталью");
  }else notify("Инструментом 9 выделите блоки");
 }
 label(x+16,y+102,"Enter    Применить свойства",14,muted);
 }else if(!m.construction){
  label(x+13,y+18,"Физика кубов",15);
  label(x+w-13,y+18,options.nodes?"Узлы":"Вся карта",13,muted,2);
  cubePhysicsButtons(x+11,y+34,266,31);
  label(x+14,y+80,options.nodes?"Выбор включит модель «Блоки»":
    options.realisticCubes?"Связи по граням кубов на сетке":"Игровая прочность связей",13,muted);
  if(btn(x+11,y+94,266,30,"Выделение и соединения    9",0,13))changeTool(SELECT);
 }else{
  label(x+15,y+23,"Работа с группой",16);
  if(btn(x+11,y+44,266,34,"Выделение и соединения    9",0,14))changeTool(SELECT);
  label(x+15,y+103,"Shift + ЛКМ    Видимая деталь",14,muted);
 }
 }
 if(m.tool==SELECT&&!fastener.open){
 if(ctrl&&key['C']){
  if(!m.copy(scene))notify("Выделите блоки для копирования");
  else{changeTool(STAMP);notify("Штамп готов. R поворачивает его на 90 градусов");}
 }
 if(key[46]){
  if(m.editSelected(scene,true)){changeTool(SELECT);mapChanged();}
  else notify("Выберите область для удаления");
 }
 if(m.tool==SELECT&&count&&!m.dragging&&!m.movingXZ&&!m.dock.mode){
  if(key['R']&&!m.groupBrush()){
   if(const char* issue=m.rotateSelection(scene))notify(issue);
   else{notice=nullptr;mapChanged();}
  }
  Cell d={int(key[39])-int(key[37]),int(key[33])-int(key[34]),int(key[40])-int(key[38])};
  if(d.x||d.y||d.z){
   bool ok=input.key[16]?m.fineMove(scene,V{float(d.x),float(d.y),float(d.z)}*(m.fineMM*.001f/scene.dims.unit())):m.translate(scene,d);
   if(!ok&&!input.key[16])ok=m.fineMove(scene,V{float(d.x),float(d.y),float(d.z)}*pitch);
   if(ok){notice=nullptr;mapChanged();}else notify("Место занято или достигнут край карты");
  }
 }
 if(ctrl&&key['X']&&m.copy(scene)){m.editSelected(scene,true);changeTool(STAMP);mapChanged();}
 }
 if(m.tool==STAMP&&key['R'])m.turns=(m.turns+1)%4;
 }
 x=W*.5f-222;y=75;
 if(scene.recipes.has(m.brush.recipe)){
  auto& r=scene.recipes.get(m.brush.recipe);
  btn(x-139,y,133,41,"",1);
  swatch(x-123,y+21,r.color);
  label(x-105,y+21,r.name,minv(13.f,13.f*74/maxv(1.f,width(r.name,13))),orange);
  label(x-22,y+21,"M",13,muted,1);
 }else btn(x-139,y,133,41,"Материалы  M",0,13);
 box(x,y,398,41,panel,7);
 btn(x+403,y,98,41,"Среда   H",options.air.vacuum||!options.air.fog,14);
 if(m.construction){
  const int tools[]={BRUSH,SELECT,PICK,STAMP};
  const char* titles[]={"Детали  1","Выбор  9","Пипетка  8","Штамп  V"};
  for(int i=0;i<4;i++)if(btn(x+5+i*98,y+5,94,31,titles[i],m.tool==tools[i],13))changeTool(tools[i]);
 }else{
  if(m.tool==FILL&&m.fillMode==EMPTY_FILL)label(x+54,y+20,"Контур",13,muted,1);
  else if(btn(x+5,y+5,98,31,(m.placingBar()||m.floatingStamp())&&!m.replace?"Свободно":"По грани",m.onSurface,13))m.onSurface=true;
  if(btn(x+108,y+5,75,31,(m.placingBar()||m.floatingStamp())?"Сетка":"Слой",!m.onSurface,13)){m.onSurface=false;m.atHeight=false;}
  int prev=m.level;
  integer(x+186,y+6,127,"",m.level,0,63);
  if((m.tool!=SELECT||!count)&&(key[33]||key[34]))m.level=clamp(m.level+int(key[33])-int(key[34]),0,63);
  if(prev!=m.level)m.onSurface=false;
  if(btn(x+319,y+5,74,31,"Срез",m.slice,13)){m.slice=!m.slice;if(m.slice)m.onSurface=false;}
 }
 y=Ht-68;rect(0,y,W,68,0x11171e);rect(0,y,W,1,border);
 double kg=0;for(int i=0;i<scene.n;i++)kg+=scene.kg[i];
 box(9,y+8,130,52,hover(9,y+8,130,52)?0x3c4958:well,6);
 formatText(s,"%d / %d",scene.n,scene.limits.blocks);label(19,y+21,"Лимиты   P",12,muted);label(19,y+43,s,14,scene.n==scene.limits.blocks?orange:white);
 formatText(s,"%.2f т",kg*.001);label(148,y+19,"Масса",12,muted);label(148,y+44,s,16,white);
 if(m.movingXZ){
  V d=m.moveDelta*scene.dims.unit();
  label(259,y+19,"Смещение, м",12,muted);
  formatText(s,"X %.3f   Y %.3f   Z %.3f",double(d.x),double(d.y),double(d.z));
 }else if((m.freePlan||m.appendStamp)&&m.amount){
  auto b=envelope(position(m.plan[0],scene.phase),m.inks[0]);float u=scene.dims.unit();
  label(259,y+19,"Положение, м",12,muted);
  formatText(s,"X %.3f   Y %.3f   Z %.3f",double(b.center.x*u),double((b.center.y-b.half.y-m.floorPlane)*u),double(b.center.z*u));
 }else if(m.construction){
  label(259,y+19,"Режим",12,muted);
  formatText(s,"Конструкции");
 }else{
  label(259,y+19,"Клетка",12,muted);
  formatText(s,"X %d     Y %d     Z %d",m.tip.x,m.tip.y,m.tip.z);
 }
 label(259,y+44,s,minv(14.f,14.f*191/maxv(1.f,width(s,14))),white);
 if(m.tool==SELECT){
  if(btn(458,y+16,111,36,m.construction?"Детали    1":"Кисть    1",0,14))changeTool(BRUSH);
 }else if(m.addingMember()){
  if(btn(458,y+16,111,36,"К балке    1",0,14))changeTool(BRUSH);
 }else if((!m.construction||m.tool==BRUSH)&&btn(458,y+16,111,36,"Замена",m.replace,14))m.replace=!m.replace;
 if(btn(577,y+16,110,36,"Сверху   T",0,13)||key['T'])mapFocus(true);
 if(btn(695,y+16,111,36,"Общий   F",0,13)||key['F'])mapFocus();
 if(options.flex&&W>=1330){
  int bodies=MemberMesh::estimate(scene,&options);
  if(bodies<0)formatText(s,"Лимит превышен");else formatText(s,"%d / %d",bodies,MAX_N);
  label(827,y+19,"Тел в расчёте",12,muted);label(827,y+44,s,14,bodies<0?orange:white);
 }
 x=W-373;
 label(x,y+34,"Слот",14,muted);
 integer(x+46,y+19,128,"",m.slot,1,24);
 if(btn(x+184,y+16,81,36,"Запись",0,13))fileCommand(true,true);
 if(btn(x+272,y+16,85,36,"Чтение",0,13))fileCommand(false,true);
 const char* tip=m.framing()?(m.brush.member.profile()?"ЛКМ   Поставить      R   Повернуть      J   Повернуть сечение      K   Кубы":
  "ЛКМ   Поставить      R   Повернуть      K   Кубы"):m.placingBar()?"ЛКМ   Поставить брус      R   Повернуть      K   Кубы":catalog?"ЛКМ   Установить      R   Повернуть      O   Инструменты":m.tool==STAMP?"ЛКМ   Вставить      R   Повернуть      9   Выделение":
  m.aligned&&m.tool==BRUSH&&!m.brush.form?"Встык    /    Свободное тело      Слой    По сетке":
  m.tool==SELECT?"ЛКМ   Рамка     Shift   Выбор     Ctrl + ЛКМ   Двигать     Del   Удалить":
  m.tool==LINE||m.tool==BOX||m.tool==FRAME?"ЛКМ   Потянуть и отпустить      ПКМ   Отменить      Z   Назад":
  "ЛКМ   Рисовать      ПКМ   Обзор      WASD   Полёт      Колесо   Зум";
 float center=W*.5f-34;
 if(m.partBrush()){
  if(m.tool==FILL&&m.partCount){
   formatText(s,"ЛКМ   Залить по контакту граней      Деталей   %d",m.partCount);tip=s;
  }else tip=m.tool==ERASE?"ЛКМ   Удалить деталь      Z   Отменить":m.tool==COAT?"Проведите по деталям для покраски":"Укажите брус или деталь каркаса";
 }else if(m.tool==FILL){
  int edits=m.changes(scene);
  if(m.openContour)tip="Контур открыт. Замкните его на этом слое";
  else if(edits){
   formatText(s,"ЛКМ    %s   %d     /     %s      Z    Отмена",m.fillMode==EMPTY_FILL?"Добавить":"Изменить",edits,palette[m.brush.surface.kind].title);
   tip=s;
  }else if(m.amount)tip="Свойства уже совпадают. Выберите другой материал справа";
  else tip=m.fillMode==EMPTY_FILL?"Выберите слой и наведите на пустую клетку внутри контура":"Выберите материал справа и наведите на блок";
 }
 if(m.groupBrush())tip=m.groupTool==ERASE?"ЛКМ   Удалить деталь     Del   Удалить группу     9   К выделению":
  m.groupTool==COAT?"ЛКМ   Покрасить     Enter   Покрасить всё     9   К выделению":"ЛКМ   Залить соседей     Enter   Залить всё     9   К выделению";
 if(meter.loads)tip="ЛКМ   Закрепить показания      ПКМ   Обзор      U   К строительству";
 else if(meter.ruler)tip="ЛКМ    Измерить      ПКМ    Обзор      L    Закрыть линейку";
 else if(showingExtension){
  if(extension.error)tip=extension.error;
  else{
   formatText(s,"Удлинить № %d до № %d     /     +%.4g мм     /     Дальний край останется на месте",
              extension.first+1,extension.second+1,double(extension.gap*scene.dims.unit()*1000));
   tip=s;
  }
 }
 else if(fastener.open&&fastener.flexible())tip="ЛКМ    Поставить или тянуть точку на детали      ПКМ    Обзор      Esc    Выход";
 else if(fastener.open)tip=fastener.index>=0&&scene.joints[fastener.index].kind!=WELD?
  "«+ Ещё»    Добавить крепление      Z    Отмена      Esc    К выделению":
  "ПКМ    Обзор      Z    Отмена      Y    Повтор      Esc    К выделению";
 else if(m.dock.mode){
  if(m.dock.error)tip=m.dock.error;
  else if(m.dock.mode==m.CUT_DOCK)tip=m.cutBolt?"ЛКМ   Запил с болтом      ПКМ   Обзор      Esc   Отмена":"ЛКМ   Запил до грани      ПКМ   Обзор      Esc   Отмена";
  else if(m.dock.mode==m.INSERT_DOCK)tip=m.dock.source.valid()?"ЛКМ   Вторая грань или земля      Esc   Отмена":"ЛКМ   Грань или земля      ПКМ   Обзор      Esc   Выход";
  else if(m.dock.mode==m.BRACE_DOCK)tip=m.dock.source.valid()?"ЛКМ   Вторая точка и установка      ПКМ   Обзор      Esc   Отмена":"ЛКМ   Первая точка      ПКМ   Обзор      Esc   Выход";
  else if(m.dock.mode==m.SPAN_DOCK)tip=m.dock.source.valid()?"ЛКМ   Вторая опора      Esc   Отмена":"ЛКМ   Первая опора      Esc   Отмена";
  else tip=m.dock.source.valid()?"ЛКМ   Целевая грань      ПКМ   Обзор      Esc   Отмена":"ЛКМ   Грань выделения      ПКМ   Обзор      Esc   Отмена";
 }
 else if(m.blocked&&m.obstruction>=0){
  formatText(s,"Пересечение     /     %s   № %d",scene.objectTitle(m.obstruction),m.obstruction+1);tip=s;
 }
 else if(m.showEdges()){
  formatText(s,"%s      %s      Alt   Свободно",m.edgeSnap.mask==5?"Угол выровнен":"Кромка выровнена",
             m.movingXZ||m.placingFree?"Отпустите ЛКМ":"ЛКМ   Установить");tip=s;
 }
 else if(!m.blocked&&input.key[18]&&(m.movingXZ||(m.placingBar()&&m.freePlan)))
  tip="Свободно      Отпустите Alt для привязки";
 else if(m.movingXZ&&!m.blocked)tip="Отпустите ЛКМ для перемещения      Esc   Отмена";
 else if(m.transform.active){
  auto& t=m.transform;
  if(t.error)tip=t.error;
  else{
   const char* axis=axisIndex(t.axis)==1?"X":axisIndex(t.axis)==2?"Y":"Z";
   if(t.mode==m.TURN_TOOL)formatText(s,"%s    %.2f°      Shift   Шаг 15°      Esc   Отмена",axis,double(t.angle*360/TransformHandles::tau));
   else formatText(s,"%s    %.4g м      %.2f %%      Esc   Отмена",axis,double(component(t.frame.half,t.axis)*2*t.factor*scene.dims.unit()),double(t.factor*100));
   tip=s;
  }
 }
 else if(m.tool==SELECT&&m.screenMode&&count&&!m.groupBrush()&&!m.blocked){
  tip=m.handleMode==m.TURN_TOOL?"Тяните кольцо      Shift при вращении   Шаг 15°      G   Двигать":
   m.handleMode==m.SIZE_TOOL?"Тяните квадрат      Shift при растяжении   Сохранять пропорции":
   "Тяните за X, Y, Z     J   Вращать     N   Размер     C   Стык";
 }
 else if(m.blocked)tip="Нет места. Проверьте положение и размеры";
 else if(m.flushRow&&m.aligned&&m.placingBar())tip="Кромки выровнены      ЛКМ   Продолжить ряд      Курсор   Свободно";
 else if(m.placingBar()&&m.onSurface&&m.atHeight)tip="Высота закреплена      X   Снять      Курсор   Без привязок";
 else if(m.placingBar()&&m.onSurface&&!m.autoHeight&&!m.replace)tip="Без привязки к верху опор      X   Закрепить высоту";
 else if(m.aligned&&m.placingBar())tip="Контакт граней      ЛКМ   Установить      X   Закрепить высоту";
 else if(m.spanTool())tip="ЛКМ   Установить      C   По опорам      R   Повернуть      K   Кубы";
 else if(m.overflow)tip="За границей карты или превышен лимит блоков";
 float tw=width(tip,13)+34;
 box(center-tw*.5f,Ht-114,tw,33,0xdf131a22);
 label(center,Ht-97,tip,13,(m.blocked||m.overflow)?0xff8865:white,1);
}

inline void Application::studioFrame(int w,int h,double dt){
 auto& k=input.key;auto& p=input.press;
 if(fastener.open&&p[27]){fastener.open=false;p[27]=false;notice=nullptr;}
 if(meter.dialog){
  Input saved=input;input.reset();studioUI();input=saved;
  instruments();faultBanner();
  renderer.draw(cam,poses,scene,-1,w,h,&map);
  renderer.overlay();input.reset();return;
 }
 if(map.dock.mode){
  if(p[27]){map.cancel();p[27]=false;notice=nullptr;}
  else if(p[9]||p[46]||p[32]||p[13]||p['Z']||p['Y']||p['R']||p['J']||p['N']||p['G']||
          (k[17]&&(p['X']||p['C']||p['V']||p['S']||p['O'])))map.cancel();
 }
 if(map.transform.active){
  if(p[27]||input.blurred||input.right){map.cancel();p[27]=false;}
  else{
   // Don't let shortcuts replace the shared draft during a gesture.
   memset(input.press,0,sizeof(input.press));input.wheel=0;
  }
 }
 if(p[9]){hidden=!hidden;meter.reset();}
 if(p[27]&&map.groupBrush()){changeTool(SELECT);p[27]=false;}
 if(p[27]&&(map.dragging||map.movingXZ||map.placingFree||hidden)){map.cancel();hidden=false;p[27]=false;}
 if(input.right){
  cam.yaw+=input.dx*.004f;cam.tilt=clamp(cam.tilt-input.dy*.004f,-1.535f,1.535f);cam.basis();
 }
 if(!map.transform.active&&!k[17]&&!field.active()){
  V motion=cam.d*float(k['W']-k['S'])+cam.r*float(k['D']-k['A'])+V{0,float(k['E']-k['Q']),0};
  cam.p+=motion*(float(minv(dt,.09))*cam.speed*(k[16]?3.f:1.f));
 }
 if(input.wheel&&!overInstruments()&&(hidden||(input.x>247&&input.x<W-315&&input.y>120&&input.y<Ht-72))){
  if(k[17]){if(!map.construction)map.radius=clamp(map.radius+int(input.wheel),0,9);}
  else cam.p+=cam.d*(input.wheel*(k[16]?3.f:1.1f));
 }
 cam.p.y=maxv(cam.p.y,.18f);
 cam.xoff=hidden?0:-66.f/W;cam.focal=1.f;
 if(k[17]&&p['A']&&!field.active()&&!meter.loads&&!meter.ruler){
  changeTool(SELECT);map.selectAll(scene);
 }
 // Switch before handling a mouse release. A pending placement in the
 // previous workspace must never be committed by the switching gesture.
 if(!hidden&&!k[17]&&!field.active()){
  bool cubes=clicked(23,82,72,30),parts=clicked(99,82,128,30);
  if(p['K']||cubes||parts){
   bool next=p['K']?!map.construction:parts;
   if(next==map.construction){changeTool(BRUSH);meter.reset();}
   else buildMode(next);
   input.click=false;
  }
 }
 map.commitDimensions(scene,meter.densityInput);
 map.rememberTool(meter.densityInput);
 // Capture the preview the player is looking at before clearing its
 // placement plan. Ctrl+X still belongs to Cut.
 if(p['X']&&!k[17]&&!field.active()&&!meter.ruler&&!meter.loads&&
    map.placingBar()&&map.onSurface&&!map.replace&&!map.dock.mode){
  if(map.atHeight)map.atHeight=false;
  else if(map.freePlan&&map.amount==1&&!map.overflow){
   auto b=envelope(position(map.plan[0],scene.phase),map.inks[0]);
   map.heightM=maxv(0.f,(b.center.y-b.half.y-map.floorPlane)*scene.dims.unit());
   map.atHeight=true;
  }
 }
 if(!fastener.open)studioPointer();else tetherPointer();
 if(!hidden)studioUI();
 else if(p[32])start(false);
 Scene& shown=map.showTransform()||map.dock.show?map.history.temp:scene;
 for(int i=0;i<shown.n;i++){
  V p=shown.center(i);
  if(map.movingXZ&&map.selected(scene,i))p+=map.moveDelta;
  poses[i]={p,shown.rotation(i)};
 }
 if(!hidden&&!meter.info&&!meter.loads&&mapHover>=0&&mapHover<scene.n&&map.tool==PICK){
  char msg[128];Paint ink=scene.paint(mapHover);
  formatText(msg,"%s     %.1f кг     Сцепление %.2f",palette[ink.surface.kind].title,double(ink.kg),double(ink.surface.bond));
  if(ink.member.kind)formatText(msg,"%s     %.2f кг",ink.shapeTitle(),double(ink.kg));
  float x=clamp(input.x+16,250.f,W-610.f),y=clamp(input.y+16,118.f,Ht-162.f);
  box(x,y,278,34,panel);label(x+13,y+17,msg,14);
 }
 if(!hidden&&!meter.loads&&!meter.ruler&&building&&!map.transform.active&&!map.dock.mode)connectionOverlay(false);
 if(showingExtension&&!hidden&&!meter.loads&&!meter.ruler&&!extension.error)drawExtension();
 else if(fastener.open){
  if(!hidden&&!meter.loads&&!meter.ruler)fastenerPreview();
 }else if(map.dock.mode)drawDock();else drawHandles();
 if(map.dragging&&map.tool==SELECT&&map.screenMode)drawSelection();
 else if(!hidden&&map.dragging&&map.tool!=FILL&&map.tool!=STAMP){
  Cell lo,hi;map.bounds(map.anchor,map.tip,lo,hi);
  if(map.tool==SELECT){lo=map.selection.a;hi=map.selection.b;}
  int dx=hi.x-lo.x+1,dy=hi.y-lo.y+1,dz=hi.z-lo.z+1;
  char dim[120];formatText(dim,"X %d     Y %d     Z %d       /       %.1f × %.1f × %.1f м",dx,dy,dz,dx*scene.dims.spacing(),dy*scene.dims.spacing(),dz*scene.dims.spacing());
  float ww=width(dim,14)+32;
  box((W-ww)*.5f-34,172,ww,35,panel);label(W*.5f-34,189,dim,14,white,1);
 }else if(notice&&clock<noticeUntil){
  float w0=width(notice,14)+32;
  box((W-w0)*.5f-34,172,w0,37,panel);label(W*.5f-34,190,notice,14,orange,1);
 }
 if(!hidden&&building&&mode==EDIT)instruments();
 faultBanner();
 renderer.draw(cam,poses,shown,meter.loads?meter.focus:map.tool==PICK?mapHover:-1,w,h,building?&map:nullptr);
 renderer.overlay();input.reset();
}

inline void Application::closePanel(){
 rect(0,0,W,Ht,0x91081018);float x=W*.5f-262,y=Ht*.5f-89;
 box(x,y,524,178,0x151d27,10);
 label(x+22,y+34,"Сохранить карту перед выходом?",20);
 label(x+22,y+73,"Несохранённые изменения будут потеряны.",15,muted);
 if(btn(x+20,y+112,138,41,"Отмена",0,15)||input.press[27])closing=false;
 if(btn(x+165,y+112,172,41,"Не сохранять",0,15))quit=true;
 if(btn(x+344,y+112,158,41,"Сохранить",2,15)||input.press[13]){
  fileCommand(true,false);if(!map.dirty)quit=true;
 }
 faultBanner();
 if(notice&&clock<noticeUntil){
  float w=width(notice,14)+32;
  box((W-w)*.5f,y-52,w,40,panel);label(W*.5f,y-32,notice,14,orange,1);
 }
}
