#pragma once
#include "world_bearing.hpp"
// A statics view computed from the current poses. Seeking in a disk or GPU
// replay must not read the final solver state or modify the cached probes.
inline void Application::loadPanel(int hoverId,bool canvas){
 auto& l=sim.loads;auto& m=meter;
 l.solveAttached(scene,poses,options.gravity,mode==PLAYBACK?sim.connections.brokenAt:nullptr,t,
                 segmented?sim.mesh.anchors:nullptr,segmented?sim.mesh.firstJoint:0);
 if(canvas&&input.click)m.locked=hoverId==m.locked?-1:hoverId;
 if(m.locked>=scene.n)m.locked=-1;
 int id=m.focus=m.locked>=0?m.locked:canvas?hoverId:-1;
 bool studio=mode==EDIT&&building;
 float x=W-304,y=76,w=288;
 const u32 cyan=0x65e3df,red=0xff8364;
 char s[160];
 auto force=[](char (&out)[160],double n){
  if(n>=1000)formatText(out,"%.2f кН",n/1000.);
  else formatText(out,"%.4g Н",n);
 };
 auto row=[&](float top,const char* text,double n,u32 color){
  label(x+16,top,text,14,muted);
  force(s,n);label(x+w-16,top,s,minv(15.f,15.f*116/maxv(1.f,width(s,15))),color,2);
 };
 box(x,y,w,147,panel,9);
 label(x+16,y+24,"Нагрузки",19);
 label(x+w-16,y+24,"Статика",14,cyan,2);
 if(l.overflow){
  label(x+16,y+64,"Слишком много контактов",15,red);
  label(x+16,y+94,"Уменьшите число деталей",14,muted);return;
 }
 row(y+59,"Вес деталей",l.weight,white);
 row(y+86,"На основание",l.ground,cyan);
 if(l.unbalanced||l.excluded)
  formatText(s,"Вне равновесия   %d    /    Пропущено   %d",l.unbalanced,l.excluded);
 else if(!options.gravity)formatText(s,"Гравитация выключена");
 else formatText(s,mode==PLAYBACK?"По положению в кадре   /   Без удара":"Все детали в равновесии");
 label(x+16,y+121,s,minv(13.f,13.f*256/maxv(1.f,width(s,13))),l.unbalanced||l.excluded?red:muted);
 y+=155;
 box(x,y,w,180,panel,9);
 if(id<0){
  label(x+16,y+25,"Путь нагрузки",17);
  label(x+16,y+57,"ЛКМ по детали закрепляет вес",14,white);
  label(x+16,y+81,"и нагрузку от других деталей.",14,white);
  if(l.unbalanced){
   if(btn(x+14,y+106,w-28,38,"Показать проблему",1,14)){
    for(int i=0;i<scene.n;i++)if(l.item[i].eligible&&!l.item[i].balanced){m.locked=i;break;}
   }
  }else{
   label(x+16,y+122,"Стрелки показывают, куда",14,cyan);
   label(x+16,y+146,"передаётся вес.",14,cyan);
  }
 }else{
  const auto& r=l.item[id];
  formatText(s,"%s   № %d",scene.paint(id).shapeTitle(),id+1);
  label(x+16,y+25,s,16,white);
  if(m.locked>=0)label(x+w-16,y+25,"Выбрано",12,orange,2);
  if(!r.eligible){
   label(x+16,y+68,"Нет расчёта для этой формы",14,red);
   label(x+16,y+94,"или поворота детали",14,muted);
  }else{
   row(y+56,"Свой вес",r.own,white);
   row(y+83,"От других деталей",r.incoming,white);
   row(y+110,r.ground>0?"На основание":r.jointSupport?"Через стык":"На опоры",r.ground+r.sent,orange);
   rect(x+16,y+131,w-32,1,border);
   if(!r.connected&&!r.balanced){
    BearingGap gap=BearingGap::find(l,scene.n,id);
    double mm=gap.distance*1000.*scene.dims.unit();
    if(gap.touching)formatText(s,"У № %d нет пути к основанию",gap.below+1);
    else if(gap.below>=0)formatText(s,"Зазор до № %d    %.4g мм",gap.below+1,mm);
    else formatText(s,"До основания    %.5g мм",mm);
   }else if(!r.balanced)formatText(s,r.sent?"Дисбаланс опор ниже":"Нагрузка за краем опоры");
   else if(r.ground>0)formatText(s,"Доля нагрузки    %.1f %%",100*r.ground/l.ground);
   else formatText(s,"Нагружено опор    %d",r.supports);
   label(x+16,y+154,s,minv(14.f,14.f*256/maxv(1.f,width(s,14))),r.balanced?cyan:red);
  }
 }
 y+=188;
 if(id>=0&&l.item[id].eligible&&!l.item[id].balanced){
  auto& r=l.item[id];
  BearingGap gap=r.connected?BearingGap{-1,0,false}:BearingGap::find(l,scene.n,id);
  bool pair=studio&&gap.below>=0&&!gap.touching&&gap.distance<=pitch+.00001f;
  bool trace=gap.touching;
  box(x,y,w,104,panel,9);
  if(btn(x+12,y+10,264,36,pair?"Выбрать пару для стыковки":trace?"Перейти к детали под ней":"Следующая проблема",1,13)){
   if(pair){
    m.reset();changeTool(SELECT);
    map.selectMatching(scene,[&](int i){return i==id||i==gap.below;});
    notify("Нажмите «Вплотную», затем U для проверки");return;
   }
   if(trace)m.locked=gap.below;
   else for(int k=1;k<=scene.n;k++){
    int i=(id+k)%scene.n;
    if(l.item[i].eligible&&!l.item[i].balanced){m.locked=i;break;}
   }
  }
  label(x+14,y+67,pair?"Затем нажмите «Вплотную».":trace?"Проверьте опору ниже.":r.connected?"Проверьте положение опор.":"Снизу нет подходящей опоры.",13,muted);
  label(x+14,y+87,"ЛКМ по фону снимает выбор.",13,muted);
  y+=112;
 }
 // Show the strongest outgoing reactions, or the largest foundation loads.
 const bool outgoing=id>=0&&l.item[id].supports>0;
 int ids[5],size=0,total=0;double strongest[5];
 auto rank=[&](int i,double n){
  if(n<=0)return;
  total++;
  int k=size;while(k>0&&n>strongest[k-1]){
   if(k<5){strongest[k]=strongest[k-1];ids[k]=ids[k-1];}
   --k;
  }
  if(k<5){strongest[k]=n;ids[k]=i;size=minv(5,size+1);}
 };
 if(outgoing){
  for(int j=l.item[id].begin;j<l.item[id].end;j++)rank(l.links[j].below,l.links[j].force);
 }else for(int i=0;i<scene.n;i++)rank(i,l.item[i].ground);
 size=minv(size,y>430?2:mode==PLAYBACK?4:5);
 if(size){
  box(x,y,w,49+size*38,panel,9);
  label(x+16,y+21,outgoing?"Передано опорам":"Реакции основания",16,white);
  if(total>size){formatText(s,"%d из %d",size,total);label(x+w-16,y+21,s,12,muted,2);}
  for(int k=0;k<size;k++){
   int i=ids[k];float top=y+52+38*k;u32 color=i==id?orange:cyan;
   formatText(s,"%s  № %d",scene.paint(i).shapeTitle(),i+1);
   label(x+16,top,s,minv(13.f,13.f*140/maxv(1.f,width(s,13))),white);
   force(s,strongest[k]);label(x+w-16,top,s,minv(14.f,14.f*110/maxv(1.f,width(s,14))),color,2);
   rect(x+16,top+14,w-32,3,0x354858);
   rect(x+16,top+14,(w-32)*float(strongest[k]/strongest[0]),3,color);
  }
 }
 // Never fill the screen with labels on large maps. Draw the focused
 // member first, then as many non-overlapping reactions as fit.
 Point tags[20];int shown=0;
 float left=studio?247.f:mode==EDIT?236.f:288.f;
 float top=studio?175.f:129.f,bottom=Ht-(studio?118.f:mode==EDIT?151.f:190.f);
 auto arrow=[&](Point p,float h,u32 c){
  if(p.y-h<top||p.x<left+9||p.x>x-18||p.y>bottom)return;
  for(int k=0;k<2;k++){
   u32 ink=k?c:0xed101e28;float d=k?3.f:6.f;
   line(p.x,p.y-h,p.x,p.y,d,ink);
   line(p.x-6,p.y-8,p.x,p.y,d,ink);line(p.x+6,p.y-8,p.x,p.y,d,ink);
  }
 };
 if(outgoing){
  int drawn=0;
  for(int j=l.item[id].begin;j<l.item[id].end&&drawn<32;j++){
   const auto& e=l.links[j];if(e.force<=0)continue;
   Point p=cam.project({e.x,e.jointY,e.z},W,Ht);
   arrow(p,22+26*float(e.force/l.item[id].sent),orange);drawn++;
  }
 }
 for(int k=-1;k<scene.n&&shown<20;k++){
  int i=k<0?id:k;if(i<0||(k>=0&&i==id))continue;
  const auto& r=l.item[i];
  if(!r.eligible||(!r.ground&&r.balanced))continue;
  if(studio&&map.slice&&scene.home[i].y>(map.level+1)*pitch)continue;
  V a=poses[i].p;if(r.ground)a.y=l.shapes[i].bottom;
  Point p=cam.project(a,W,Ht);p.y-=5;
  if(p.x<left+62||p.x>x-73||p.y<top+32||p.y>bottom-14)continue;
  bool overlaps=false;
  for(int t=0;t<shown;t++)if(ab(tags[t].x-p.x)<125&&ab(tags[t].y-p.y)<35)overlaps=true;
  if(overlaps)continue;
  tags[shown++]=p;u32 c=r.balanced?(i==id?orange:cyan):red;
  if(r.ground)arrow({p.x,p.y-19},34+38*float(r.ground/l.ground),c);
  char value[160];force(value,r.ground);
  if(!r.balanced&&!r.connected){
   auto gap=BearingGap::find(l,scene.n,i);
   if(gap.touching)formatText(s,"№%d  Опора №%d",i+1,gap.below+1);
   else if(gap.below>=0)formatText(s,"№%d  Зазор %.4g мм",i+1,double(gap.distance*1000*scene.dims.unit()));
   else formatText(s,"№%d  Нет опоры",i+1);
  }else formatText(s,"№%d   %s",i+1,r.balanced?value:"Дисбаланс");
  box(p.x-59,p.y-14,118,28,0xf20c1924,6);
  label(p.x,p.y,s,minv(13.f,13.f*108/maxv(1.f,width(s,13))),c,1);
 }
}
