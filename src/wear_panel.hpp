#pragma once
// Application. Settings apply to the scene. The stop belongs to one hinge.
bool showWear;
int inspectedLink;
void wearPanel(float x,float y,float w){
 auto& a=options.wear;
 using W=WearSettings;
 label(x,y+15,"Крепёж",18);
 if(btn(x+w-124,y,124,30,"К физике",0,14))showWear=false;
 label(x,y+58,"Разрушение всех креплений",14,muted);
 bool modern=a.progressive();
 if(btn(x,y+79,140,33,"Мгновенное",!modern,14)&&modern){
  a={W::INSTANT,1};modified=map.dirty=true;
 }
 if(btn(x+146,y+79,w-146,33,"Постепенное",modern,14)&&!modern){
  a=W::standard();modified=map.dirty=true;
 }
 if(!a.progressive()){
  label(x,y+150,"Разрыв при первом превышении",14);
  label(x,y+174,"предела. Износ отключён.",14);
  label(x,y+212,"Упоры петель продолжают работать.",13,muted);
  return;
 }
 const char* names[]={"Остаточная деформация","Усталость от циклов","Ползучесть","Вырыв из основания"};
 for(int j=0;j<4;j++){
  int mask=2<<j;bool on=a.flags&mask;float top=y+134+j*42;
  label(x,top+15,names[j],14);
  if(btn(x+w-68,top,68,31,on?"Вкл":"Выкл",on,14)){a.flags^=mask;modified=map.dirty=true;}
 }
 label(x,y+325,"Скорость усталости и ползучести",14,muted);
 int rate=1;
 for(int j=0;j<4;j++,rate*=10){
  char name[16];formatText(name,"x%d",rate);
  if(btn(x+j*75,y+347,70,30,name,a.rate==rate,14)){a.rate=rate;modified=map.dirty=true;}
 }
 label(x,y+404,"Удары и движение идут в обычном темпе.",13);
 label(x,y+428,"Угол и упор задаются на каждой петле.",13,muted);
}
void stopPanel(float x,float y){
 auto& z=fastener.stop;
 label(x+14,y+122,"Петля    /    Ход и упор",16,orange);
 bool on=z.enabled();
 if(btn(x+12,y+146,128,30,"Свободный ход",!on,13))z={0,0,0,0,z.drag};
 if(btn(x+146,y+146,130,30,"Ограничить",on,13)&&!on)z={0,110,35000,1000,z.drag};
 if(z.enabled()){
  number(x+14,y+190,260,"Мин. угол, град.",z.low,-180,0,5,"%.1f");
  number(x+14,y+224,260,"Макс. угол, град.",z.high,0,180,5,"%.1f");
  number(x+14,y+258,260,"Упор, Н·м/рад",z.stiffness,1,1.e8f,1000,"%.5g");
  number(x+14,y+292,260,"Срыв упора, Н·м",z.capacity,.01f,1.e8f,50,"%.5g");
  if(btn(x+12,y+329,264,27,"Поменять направление",0,13)){
   float low=z.low;z.low=-z.high;z.high=-low;
  }
 }else{
  label(x+14,y+210,"Вращение без ограничения.",14);
  label(x+14,y+236,"Сопротивление действует",14,muted);
  label(x+14,y+257,"и без упора.",14,muted);
 }
 number(x+14,y+367,260,"Вязкость, Н·м·с/рад",z.drag,0,1.e5f,.1f,"%.3g");
 label(x+14,y+418,"Ноль — поза в редакторе.",13,muted);
 label(x+14,y+441,"Вторая деталь вокруг оси первой.",13,muted);
 label(x+14,y+476,z.valid()?"Срыв упора оставляет петлю.":"Задайте ненулевой ход",14,z.valid()?0x86e5e8:orange);
}
void wearInspector(int manual){
 int count=0,current=-1,first=-1,next=-1;
 for(int k=0;k<manual;k++){
  auto& c=scene.joints[k];if(c.a!=selected&&c.b!=selected)continue;
  if(first<0)first=k;
  if(k==inspectedLink)current=k;
  if(k>inspectedLink&&next<0)next=k;
  count++;
 }
 if(!count)return;
 int k=current<0?first:current;
 inspectedLink=k;
 const auto& c=scene.joints[k];auto& r=sim.connections;auto& state=r.wear[k];
 float x=18,y=164;char msg[160];
 box(x,y,286,186,panel,8);
 auto lineAt=[&](int dy,u32 tint){
  label(x+13,y+dy,msg,minv(14.f,258.f*14/maxv(1.f,width(msg,14))),tint);
 };
 formatText(msg,"%s   № %d",fastenerName(c.kind),k+1);label(x+13,y+21,msg,14,orange);
 if(count>1&&btn(x+190,y+7,83,27,"Далее  >",0,13))inspectedLink=next>=0?next:first;
 bool dead=r.brokenAt[k]>=0&&t>=r.brokenAt[k];
 if(dead){
  const char* reason[]={"Разрыв","Перегрузка","Вырыв из основания","Усталость","Ползучесть"};
  formatText(msg,"%s     %.3f с",reason[state.cause],r.brokenAt[k]);
 }else if(c.kind==HINGE){
  double angle=r.twist(scene,poses,c,0)/Connections::rad;
  if(state.stopAt>=0&&state.stopAt<=t)formatText(msg,"Упор сорван   %.3f с     %.1f град.",state.stopAt,angle);
  else formatText(msg,"Угол   %.1f град.     %s",angle,c.stop.enabled()?"С упором":"Свободно");
 }else formatText(msg,"Связь цела     %.4g кН",c.limit);
 lineAt(49,dead?0xff785c:0x86e5e8);
 rect(x+12,y+66,262,1,border);
 label(x+13,y+83,"Итог всего расчёта",13,muted);
 formatText(msg,"Пик   %.4g / %.4g кН",r.peak[k],c.limit);lineAt(105,white);
 formatText(msg,"Износ %.3g %%     Ресурс %.3g %%",100*r.damage[k],100*(1-r.damage[k]));lineAt(127,white);
 if(tetherJoint(c.kind))formatText(msg,"Остаточное удлинение   %.3g %%",100*state.elongation);
 else formatText(msg,"Сдвиг %.3g мм    Изгиб %.3g град.",1000*sim.opt.unitScale*len(state.slip),len(r.plastic[k])/Connections::rad);
 lineAt(149,white);
 if(c.stop.enabled()){formatText(msg,"Пик упора   %.4g / %.4g Н·м",state.peakStop,c.stop.capacity);lineAt(170,muted);}
}
