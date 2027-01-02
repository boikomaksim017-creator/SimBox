// Part of Application. The heat map reads the same frame and flight
// samples as the two inspectors. It never advances the solver.
 HeatMap heat;
#include "fastener_map.hpp"
 bool heatHover()const{
  if(!heat.active)return false;
  if(!heat.menu)return hover(18,117,268,fastenerMap()?458:228);
  return hover(18,117,268,172+heatRows()*29);
 }
 int heatRows()const{
  int n=0;
  for(int j=0;j<HeatMap::COUNT;j++)if(HeatMap::group(j)==heat.page&&heat.available[j])n++;
  return n;
 }
 bool heatGroup(int g)const{
  for(int j=0;j<HeatMap::COUNT;j++)if(HeatMap::group(j)==g&&heat.available[j])return true;
  return false;
 }
 void heatInput(){
  auto& h=heat;
  if(!hidden&&((!input.key[17]&&input.press['H'])||clicked(154,76,132,34))){
   h.active=!h.active;h.menu=false;input.click=false;
   if(h.active)showMass=false;
  }
  if(!hidden&&input.press['B']&&!meter.dialog){
   if(sim.fasteners.count){
    h.active=!fastenerMap();h.menu=false;h.metric=HeatMap::FASTENERS;
    showMass=meter.ruler=meter.loads=meter.info=false;
   }else notify("В записи нет крепежа");
  }
  if(fastenerMap()&&(meter.ruler||meter.loads))h.active=false;
  if(showMass||(!hidden&&clicked(18,76,132,34)))h.active=h.menu=false;
  if(!h.active)return;
  if(!h.prepared)h.prepare(scene,sim,options,segmented);
  if(hidden){h.menu=false;return;}
  if(!input.click)return;
  if(!heatHover()){
   if(fastenerMap()&&!h.menu&&!overReplayPanels()&&!overInstruments()&&!input.right)linkMarkers(nullptr);
   h.menu=false;return;
  }
  if(clicked(26,126,30,34))h.cycle(-1);
  else if(clicked(248,126,30,34))h.cycle(1);
  else if(clicked(60,126,184,34)){h.menu=!h.menu;h.page=HeatMap::group(h.metric);}
  else if(h.menu){
   for(int g=0;g<6;g++)if(heatGroup(g)&&clicked(28+126*(g%2),170+34*(g/2),122,30))h.page=g;
   int row=0;
   for(int j=0;j<HeatMap::COUNT;j++)if(HeatMap::group(j)==h.page&&h.available[j]){
    if(clicked(28,279+row*29,248,28)){h.metric=j;h.menu=false;}
    row++;
   }
  }else if(fastenerMap())linkInput();
  else if(clicked(28,253,248,30))h.perFrame=input.x>=152;
  if(fastenerMap())meter.info=meter.loads=meter.ruler=false;
  input.click=false;
 }
 bool readHeat(){
  auto& h=heat;
  if(fastenerMap()){
   for(int i=0;i<scene.n;i++)h.bodyColors[i]={.44f,.53f,.62f,1};
   for(int k=0;k<scene.count;k++)h.shotColors[k]={.52f,.59f,.64f,1};
   return true;
  }
  if(!h.bodies(scene,sim,options,poses,recorded,readings,t,segmented,meter.loads&&!hidden)){
   issue=READ_ISSUE;playing=scrub=false;reason="Не удалось прочитать кадр для карты скорости";
   failedFrame=sim.cache.readFault;return false;
  }
  for(int k=0;k<scene.count;k++){
   double value=HeatMap::missing;
   auto& e=scene.events[k];
   if(visibleShot(k,t)){
    if(HeatMap::motion(h.metric)){
     FlightPoint p={};auto stats=shotProbe(k,t,&p);
     float u=scene.dims.unit();
     value=HeatMap::moving(h.metric,p.p*u,p.v*u,sim.flights[k].keys[0].p*u,stats);
    }else if(h.metric==HeatMap::WEIGHT)value=e.massKg()*options.gravity;
    else value=HeatMap::ballValue(h.metric,e);
   }
   h.shotValues[k]=value;
   if(!h.perFrame&&!HeatMap::motion(h.metric)&&visibleShot(k,sim.recordedTime())){
    h.scale.add(h.metric==HeatMap::WEIGHT?e.massKg()*options.gravity:HeatMap::ballValue(h.metric,e));
   }else h.scale.add(value);
  }
  h.setBounds(scene,sim.cache.bounds,options.rate);
  for(int i=0;i<scene.n;i++)h.bodyColors[i]=h.color(h.bodyValues[i]);
  for(int k=0;k<scene.count;k++)h.shotColors[k]=h.color(h.shotValues[k]);
  return true;
 }
 void heatPanel(){
  auto& h=heat;
  btn(154,76,132,34,"Карты    H",h.active,14);
  if(!h.active)return;
  auto it=HeatMap::item(h.metric);
  box(18,117,268,h.menu?172+heatRows()*29:fastenerMap()?458:228,panel,9);
  for(int k=0;k<2;k++){
   float x=k?248:26,dir=k?1.f:-1.f;
   btn(x,126,30,34,"");
   line(x+15-dir*3,137,x+15+dir*3,143,1.8f,white);
   line(x+15-dir*3,149,x+15+dir*3,143,1.8f,white);
  }
  btn(60,126,184,34,"",h.menu);
  label(145,143,it.title,minv(14.f,14.f*151/maxv(1.f,width(it.title,14))),white,1);
  tri({225,141},{234,141},{229.5f,146},muted);
  if(h.menu){
   const char* names[]={"Движение","Тело","Материал","Нагрузки","Разрушение","Снаряды"};
   for(int g=0;g<6;g++){
    float x=28+126*(g%2),y=170+34*(g/2);
    if(heatGroup(g))btn(x,y,122,30,names[g],h.page==g,13);
    else label(x+61,y+15,names[g],13,inactive,1);
   }
   int row=0;
   for(int j=0;j<HeatMap::COUNT;j++)if(HeatMap::group(j)==h.page&&h.available[j]){
    float y=279+row++*29;
    auto option=HeatMap::item(j);
    bool active=j==h.metric;
    if(active||hover(28,y,248,28))box(28,y,248,28,active?0x493122:well,4);
    label(37,y+14,option.title,13,active?orange:white);
    label(266,y+14,option.unit,12,muted,2);
   }
   return;
  }
  if(fastenerMap()){linkPanel();return;}
  char text[120];
  label(31,179,h.nonlinear()?"Нелинейная шкала":"Шкала",13,muted);
  label(273,179,it.unit,14,white,2);
  auto rgb=[](Q q){return (u32(q.x*255+.5f)<<16)|(u32(q.y*255+.5f)<<8)|u32(q.z*255+.5f);};
  double val=selectedShot>=0? h.shotValues[selectedShot]:selected>=0?h.bodyValues[selected]:HeatMap::missing;
  if(h.scale.any){
   bool flat=h.scale.hi==h.scale.lo;
   for(int i=0;i<81;i++)rect(31+i*3,198,3.2f,13,rgb(HeatMap::ramp(flat?0.f:i/80.f)));
   if(val!=HeatMap::missing){
    float x=31+h.fraction(val)*243;
    tri({x-5,190},{x+5,190},{x,197},white);rect(x-1,198,2,13,white);
   }
   for(int k=0;k<3;k++){
    if(flat&&k!=1)continue;
    if(h.metric==HeatMap::BALANCE&&k==1)continue;
    formatText(text,"%.4g",h.tick(k*.5));
    label(31+121.5f*k,230,h.metric==HeatMap::BALANCE?(k?"Есть":"Нет"):text,
          minv(13.f,13.f*75/maxv(1.f,width(text,13))),white,k);
   }
  }else label(152,217,"Нет данных в этом кадре",14,muted,1);
  btn(28,253,122,30,"Вся запись",!h.perFrame,13);
  btn(154,253,122,30,"Этот кадр",h.perFrame,13);
  if(selectedShot>=0||selected>=0){
   if(val==HeatMap::missing)formatText(text,"Нет данных");
   else if(h.metric==HeatMap::BALANCE)formatText(text,val>0?"Есть":"Нет");
   else formatText(text,"%.5g %s",val,it.unit);
   label(31,301,selectedShot>=0?"Снаряд":"Выбрано",13,muted);
   label(273,301,text,14,0x86e5e8,2);
  }else label(31,301,"ЛКМ    Выбрать объект",13,white);
  rect(31,320,10,10,rgb(h.color(HeatMap::missing)));
  label(49,325,"Нет данных",12,muted);
  if(HeatMap::statics(h.metric))label(273,325,"Статика",12,orange,2);
  else if(options.fine())label(273,325,"По блокам",12,muted,2);
 }
