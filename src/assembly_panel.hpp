#pragma once

inline void Application::selectionPanel(){
 auto& m=map;
 const float x=W-304,w=288;
 float y=75;
 char s[120];
 int count=0,last=-1,links=0,id=-1,slabs=0;
 double mass=0;
 for(int i=0;i<scene.n;i++)if(m.selected(scene,i)){count++;last=i;mass+=scene.kg[i];slabs+=scene.member[i].kind==SLAB;}
 for(int k=0;k<scene.jointCount;k++){
  auto c=scene.joints[k];
  if(m.selected(scene,c.a)&&m.selected(scene,c.b)){links++;id=k;}
 }
 if(links!=1)id=-1;
 if(id!=shownJoint&&id>=0)m.limitKN=scene.joints[id].limit;
 shownJoint=id;
 box(x,y,w,195,panel,9);
 label(x+15,y+23,"Выделение",17);
 formatText(s,"%d из %d",count,scene.n);
 label(x+w-15,y+23,s,14,0x86e5e8,2);
 if(count==1)formatText(s,"%s    /    %s",scene.objectTitle(last),scene.title(last));
 else if(count)formatText(s,"Общая масса    %.6g кг",mass);
 else formatText(s,"Щёлкните или обведите детали");
 label(x+15,y+52,s,minv(14.f,252*14/maxv(1.f,width(s,14))),muted);
 if(btn(x+12,y+76,129,32,"Выбрать всё",0,13))m.selectAll(scene);
 if(btn(x+147,y+76,129,32,"Снять выбор",0,13)){m.cancel();m.clearSelection();}
 if(btn(x+12,y+114,129,32,"Копировать",0,13)){
  if(m.copy(scene))changeTool(STAMP);else notify("Сначала выберите детали");
 }
 if(btn(x+147,y+114,129,32,"Удалить   Del",count?1:0,13))input.press[46]=true;
 if(count==1){
  if(btn(x+12,y+152,151,31,"Инспектор  Enter",1,14)||(!m.dragging&&input.press[13])){
   m.cancel();m.beginObject(scene,last);return;
  }
  if(btn(x+167,y+152,109,31,"Материал",0,13)){m.cancel();materialTab=true;}
 }else if(btn(x+12,y+152,264,31,"Изменить материал",0,13)){m.cancel();materialTab=true;}

 y=280;
 box(x,y,w,174,panel,9);
 if(m.screenMode&&count&&m.dock.mode==m.FACE_DOCK){
  label(x+15,y+21,"Стыковка граней",17);
  bool second=m.dock.source.valid();
  label(x+15,y+46,second?"2    Куда поставить выделение":"1    Какой гранью поставить",14,0x77ead5);
  if(btn(x+12,y+65,129,32,"По центру",!m.dockPoint,14))m.dockPoint=false;
  if(btn(x+147,y+65,129,32,"По точкам",m.dockPoint,14))m.dockPoint=true;
  if(btn(x+12,y+104,264,31,m.dockWeld?"Создать стык    Вкл":"Создать стык    Выкл",m.dockWeld,14))m.dockWeld=!m.dockWeld;
  label(x+15,y+153,m.dockWeld?"Предел прочности задаётся ниже":"Без крепления. Только контакт",13,muted);
 }else if(m.screenMode&&count&&m.selection.active&&m.handleMode){
  const bool turn=m.handleMode==m.TURN_TOOL;
  bool uniform=!turn&&m.transformFrame(scene,m.handleMode).proportional;
  label(x+15,y+22,turn?"Вращение вокруг центра":uniform?"Масштаб группы":"Размер по местным осям",16);
  label(x+15,y+49,turn?"Тяните кольцо или введите угол":uniform?"Все оси меняются одновременно":"Тяните грань или задайте процент",13,muted);
  if(turn)number(x+14,y+69,260,"Поворот, °",m.degrees,-3600,3600,1,"%.2f");
  else number(x+14,y+69,260,"Масштаб, %",m.percent,.01f,10000,1,"%.2f");
  const char* captions[]={"X","Y","Z"};
  const u32 colors[]={0xff8061,0x68ebb3,0x6bbaff};
  for(int i=0;i<3;i++){
   float left=x+12+89*i;
   if(btn(left,y+106,85,32,"")&&m.beginTransform(scene,m.handleMode,i+1)){
    m.previewTransform(scene,turn?m.degrees*TransformHandles::tau/360:m.percent*.01f);
    if(m.finishTransform(scene))mapChanged();
    else if(m.transform.error)notify(m.transform.error);
   }
   label(left+42,y+122,captions[i],15,colors[i],1);
  }
  label(x+15,y+154,turn?"Кнопка оси применит поворот":"Кнопка оси изменит размер",13,muted);
 }else{
 if(count>1){
  int ref=m.reference>0&&m.reference<=scene.n&&m.selected(scene,m.reference-1)?m.reference-1:last;
  formatText(s,"По высоте детали № %d",ref+1);label(x+14,y+20,s,15);
  for(int mode=-1;mode<=1;mode++)if(btn(x+12+89*(mode+1),y+39,85,29,mode<0?"Низ":mode>0?"Верх":"Центр",0,13)){
   if(m.alignY(scene,mode,ref)){mapChanged();notify("Выровнено по высоте");}
   else notify("Уже выровнено, пересечение или выход за границу");
  }
 }else{
  label(x+15,y+23,"Перемещение",17);
  label(x+15,y+52,"Стрелки   X / Z       PgUp / PgDn   Y",13,muted);
 }
 number(x+14,y+77,260,"Шаг с Shift, мм",m.fineMM,1,1000,1,"%.1f");
 bool pair=slabs==2&&count==2;
 if(btn(x+(pair?202:153),y+119,pair?74:123,40,"90°    R",0,14))input.press['R']=true;
 if(pair){
  if(btn(x+12,y+119,96,40,"Плиты в ряд",0,13)){
   int ref=m.reference>0&&m.reference<=scene.n&&m.selected(scene,m.reference-1)?m.reference-1:last;
   if(const char* issue=m.lineUpSlabs(scene,ref))notify(issue);
   else{mapChanged();notify("Плиты выровнены по кромке");}
  }
 }
 if(btn(x+(pair?114:12),y+119,pair?82:134,40,"Вплотную",0,pair?13:14)){
  if(m.closeGap(scene)){mapChanged();notify("Зазор закрыт");}
  else notify(count!=2?"Выберите две детали":"Нужны две грани с зазором до одной ячейки");
 }

 }
 y=464;
 box(x,y,w,203,panel,9);
 label(x+15,y+24,"Соединения",17);
 formatText(s,"%d из %d",links,scene.jointCount);
 label(x+w-15,y+24,s,14,0x86e5e8,2);
 if(id>=0)formatText(s,"Предел стыка    %.6g кН",double(scene.joints[id].limit));
 else if(links>0)formatText(s,"Выбрано стыков    %d",links);
 else formatText(s,"Выберите соседние детали");
 label(x+15,y+54,s,13,muted);
 number(x+14,y+75,260,"Прочность, кН",m.limitKN,.01f,1.e8f,1,"%.5g");
 bool join=btn(x+12,y+118,146,37,count==2&&links?"Обновить":"Соединить",count>=2?2:0,14);
 bool remove=btn(x+164,y+118,112,37,"Разъединить",0,13);
 if(join||remove){
  if(m.dock.mode)m.cancel();
  int result=m.connectSelected(scene,remove);
  if(result>0){
   mapChanged();
   static char answer[128];
   formatText(answer,remove?"Удалено стыков    %d":"Соединено пар    %d     /     %.6g кН",result,double(m.limitKN));
   notify(answer);
  }else if(result<0)notify("Превышен лимит соединений");
  else if(count<2)notify("Выберите от двух деталей с помощью Shift или рамки");
  else notify(remove?"Внутри группы нет соединений":"Нужен контакт граней. Выберите брус или каркас");
 }
 if(m.screenMode&&count&&m.selection.active){
  if(btn(x+12,y+163,264,30,m.dock.mode?"Отменить стыковку    Esc":"Стыковать по граням    C",m.dock.mode,14)||
     (!input.key[17]&&input.press['C'])){
   m.toggleDock(m.FACE_DOCK);notice=nullptr;
  }
 }else label(x+15,y+179,"Разрыв при превышении предела",13,muted);
}

// Playback uses the recorded time of each break, never the final state of
// the solver. Follow the original seam on both pieces after separation.
inline void Application::connectionOverlay(bool replay){
 // Editor snaps stay visible while building. During replay, seam marks,
 // captions and totals are a diagnostic requested with Data (I).
 if(replay&&(!meter.info||meter.loads||meter.ruler))return;
 const u32 good=0x65efce,bad=0xff785c;
 int broken=0,marks=0,fractures=0;
 struct Caption {float x,y,w;};
 Caption shown[8];int labels=0;
 int manual=replay&&segmented?sim.mesh.firstJoint:scene.jointCount;
 if(!replay&&map.aligned&&!map.blocked&&!map.overflow&&map.amount){
  if(map.flushRow){
   Point a=cam.project(map.seamA,W,Ht),b=cam.project(map.seamB,W,Ht);
   if(minv(a.x,b.x)>248&&maxv(a.x,b.x)<W-315&&minv(a.y,b.y)>164&&maxv(a.y,b.y)<Ht-117){
    line(a.x,a.y,b.x,b.y,5,0xb4192026);line(a.x,a.y,b.x,b.y,2.4f,good);
    circle(a.x,a.y,4,good);circle(b.x,b.y,4,good);
   }
  }
  Point p=cam.project(map.snapMark,W,Ht);
  if(p.x>248&&p.x<W-315&&p.y>164&&p.y<Ht-117){
   circle(p.x,p.y,7,0x152531);circle(p.x,p.y,4,good);
  }
 }
 if(!scene.jointCount||(!replay&&map.tool!=SELECT))return;
 for(int k=0;k<scene.jointCount;k++){
  auto c=scene.joints[k];
  double when=replay?sim.connections.brokenAt[k]:-1;
  bool failed=when>=0&&when<=t;
  bool internal=k>=manual;
  if(internal&&!failed)continue;
  if(internal)fractures++;else if(failed)broken++;
  if(marks>=72)continue;
  if(!replay&&((map.slice&&(gridCell(scene.home[c.a],scene.phase).y>map.level||
                            gridCell(scene.home[c.b],scene.phase).y>map.level))||
      (map.selection.active&&!map.selected(scene,c.a)&&!map.selected(scene,c.b))))continue;
  V point;if(!jointContact(scene,c.a,c.b,point))continue;
  for(int j=0;j<=int(failed);j++){
   int i=j?c.b:c.a;
   Point p=cam.project(poses[i].p+rotate(spin(poses[i].q,unturn(scene.rotation(i))),point-scene.center(i)),W,Ht);
   if(p.x<(replay?16:248)||p.x>W-315||p.y<(replay?125:164)||p.y>Ht-(replay?195:123))continue;
   marks++;
   circle(p.x,p.y,8,0x111921);
   if(failed){
    line(p.x-3,p.y-3,p.x+3,p.y+3,2,bad);
    line(p.x+3,p.y-3,p.x-3,p.y+3,2,bad);
   }else{
    circle(p.x,p.y,5,good);circle(p.x,p.y,2,0x172b33);
   }
   bool showLabel=replay?(!j&&scene.form[c.a]&&scene.form[c.b]):
                          map.selected(scene,c.a)&&map.selected(scene,c.b);
   if(showLabel&&marks<=8){
    char labelKN[90];formatText(labelKN,"%.5g кН",double(c.limit));
    if(internal)formatText(labelKN,"Излом  №%d    /    %.3f с",sim.mesh.source[c.a]+1,when);
    else if(failed)formatText(labelKN,"%.4g кН  /  предел %.4g",double(sim.connections.demand[k]),double(c.limit));
    float size=width(labelKN,13)+18;
    bool free=true;
    for(int q=0;q<labels;q++)if(ab(shown[q].x-p.x)<(size+shown[q].w)*.5f+4&&ab(shown[q].y-p.y)<29)free=false;
    if(!free||labels==8)continue;
    shown[labels++]={p.x,p.y,size};
    box(p.x-size*.5f,p.y-37,size,25,0xf315202b);
    label(p.x,p.y-25,labelKN,13,failed?bad:good,1);
   }
  }
 }
 if(replay&&!showMass){
  char msg[100];
  if(segmented&&!manual)formatText(msg,"Изломы внутри деталей    %d",fractures);
  else if(segmented)formatText(msg,"Стыки    %d / %d       Изломы    %d",manual-broken,manual,fractures);
  else formatText(msg,"Целые стыки    %d       Разрывы    %d",manual-broken,broken);
  float size=width(msg,14)+32;
  box(18,122,size,34,panel);
  label(34,139,msg,14,(broken||fractures)?bad:good);
 }
}
