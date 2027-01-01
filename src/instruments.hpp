#pragma once

inline bool Application::overInstruments()const{
 if(hidden)return false;
 return meter.dialog||hover(W*.5f-(meter.canLoad?338:290),mode==EDIT&&building?122.f:76.f,meter.canLoad?617:512,41);
}
inline void Application::setForm(int shape){
 map.construction=shape==CUBOID;
 Paint& ink=map.brush;
 float density=ink.kg/paintVolume(ink,scene.dims.edge);
 ink.shift={};ink.orientation={};ink.diameter=0;ink.part=0;ink.form=shape;ink.member={};
 ink.span=shape==CUBOID?map.meters*(1.f/scene.dims.unit()):V{};
 ink.kg=clamp(density*paintVolume(ink,scene.dims.edge),.000001f,1.e9f);
 if(shape==CUBOID)notify("9    Выделите две детали, чтобы их соединить");
 else if(shape)notify("Свободное тело   /   Модель Блоки");
}
inline void Application::setMaterial(int kind){
 meter.densityInput=true;
 map.brush.surface=palette[kind].paint.surface;map.brush.recipe=0;
 map.brush.kg=clamp(densities[kind]*paintVolume(map.brush,scene.dims.edge),.000001f,1.e9f);
}
inline void Application::instruments(){
 const bool studio=mode==EDIT&&building;
 auto& m=meter;
 char msg[168];
 float x=W*.5f-(m.canLoad?338:290),y=studio?122.f:76.f;
 bool canvas=!overInstruments()&&!input.right&&input.y>60&&input.y<Ht-(studio?71:mode==EDIT?94:134);
 if(studio)canvas=canvas&&input.x>247&&input.x<W-315&&!hover(W*.5f-222,73,400,44)&&!hover(W*.5f-306,Ht-122,560,39);
 else if(mode==EDIT)canvas=canvas&&input.x>236&&input.x<W-354;
 else canvas=canvas&&!(showEnergy&&hover(W-310,76,310,484))&&!hover(18,76,268,showMass?275:34)&&!(input.x>W-310&&input.y<(selected<0?282:508)+(options.fine()?100:0));
 float scale=scene.dims.unit(),depth=300;
 bool replay=mode==PLAYBACK;
 V ray=cam.ray(input.x,input.y,W,Ht);
 int id=-1,shot=-1;
 if(canvas){
  id=replay&&options.nodes?pickNodes(recorded,scene.n,cam.p,ray,options.fine()?&sim.lattice.debris:nullptr,&depth):
   pick(poses,scene.n,cam.p,ray,&scene,&depth,studio&&map.slice?map.level:-1,!studio&&!options.detail.grid);
  if(!studio)for(int k=0;k<scene.count;k++){
   Event e=scene.inWorld(scene.events[k]);if(!e.projectile)continue;
   if(replay&&(!sim.flights[k].count||t<e.delay))continue;
   V center=replay?sim.flights[k].sample(t,sim.opt).p:launch(e).p;
   float hit=sphereEntry(cam.p-center,ray,e.ballRadius());
   if(hit<depth){depth=hit;shot=k;id=-1;}
  }
  if(ray.y<-.00001f){
   float h=studio&&map.level>0&&(!map.onSurface||map.slice)?map.level*pitch:0;
   float ground=(h-cam.p.y)/ray.y;
   if(ground>0&&ground<depth){depth=ground;shot=id=-1;}
  }
 }
 bool hit=depth<300&&depth>.1f;
 if(m.loads)loadPanel(id,canvas&&input.x<W-315);
 V point=cam.p+ray*depth;
 if(m.ruler&&hit&&input.click&&!field.active()){
  if(m.points!=1){m.a=point;m.points=1;}else{m.b=point;m.points=2;}
  if(replay)playing=false;
 }
 if(m.ruler&&m.points){
  V end=m.points==2?m.b:hit?point:m.a;
  Point a=cam.project(m.a,W,Ht),b=cam.project(end,W,Ht);
  if(dot(m.a-cam.p,cam.d)>.12f&&dot(end-cam.p,cam.d)>.12f){
   line(a.x,a.y,b.x,b.y,4,0x132937);line(a.x,a.y,b.x,b.y,2,0x72e0e5);
   for(int k=0;k<2;k++){
    Point p=k?b:a;circle(p.x,p.y,6,0x0d1822);circle(p.x,p.y,3.8f,k?orange:0x72e0e5);
   }
  }
  V d=(end-m.a)*scale;
  formatText(msg,"%.4g м       X  %.3f       Y  %.3f       Z  %.3f",double(len(d)),double(d.x),double(d.y),double(d.z));
  box(x,y+47,512,35,panel);label(x+256,y+64,msg,14,0x81eff0,1);
 }
 if(m.ruler){
  box(x,y+(m.points?87:47),512,30,panel);
  label(x+256,y+(m.points?102:62),m.points==0?"ЛКМ    Начало отрезка        Esc    Выход":
   m.points==1?"ЛКМ    Конец отрезка        Esc    Выход":"ЛКМ    Новый отрезок        Esc    Выход",13,muted,1);
 }
 if(m.info&&hit&&(id>=0||shot>=0)&&!map.dragging&&!m.ruler){
  circle(input.x,input.y,4,0x132937);circle(input.x,input.y,2,0x86e5e8);
  bool ball=shot>=0;
  bool fractured=!ball&&replay&&options.nodes&&(recorded[id].broken&NodeShape::rubble);
  Event e=ball?scene.events[shot]:Event{};
  int kind=ball?e.material-1:scene.surface[id].kind;
  float mass=ball?e.massKg():studio?scene.kg[id]:scene.bakeMass(id,options);
  float rho=ball?e.density():mass/paintVolume(scene.paint(id),scene.dims.edge);
  bool elastic=!ball&&((scene.member[id].kind&&options.flex)||
    (options.realisticCubes&&scene.form[id]==BLOCK&&!scene.shifted(id)));
  auto law=elastic?materialLaw(scene.surface[id]):MaterialLaw{};
  float extra=elastic?(law.yield>0?136.f:115.f):0.f;
  float infoX=input.x+24,infoY=clamp(input.y+16,169.f,Ht-353-extra);
  if(infoX+284>W-(studio?315:mode==EDIT?354:315))infoX=input.x-306;
  // Inspect the existing surface without discarding the placement plan.
  // Keep the card in a free corner away from the contact and the cursor.
  if(studio&&map.amount){
   infoX=input.x<W*.5f-34?W-600:250;
   infoY=input.y<Ht*.5f+20?Ht-330-extra:170;
  }
  box(infoX,infoY,282,202+extra,0xfa131c25,8);
  int slot=ball?e.ball.recipe:scene.recipe[id];
  rect(infoX,infoY+13,3,22,scene.recipes.has(slot)?scene.recipes.get(slot).color:kind<0?orange:palette[kind].rgb);
  formatText(msg,"%s %d    /    %s",ball?"Снаряд":fractured?"Исх. блок":scene.objectTitle(id),(ball?shot:id)+1,ball?scene.ballTitle(e):scene.title(id));
  label(infoX+14,infoY+23,msg,minv(15.f,15.f*251/maxv(1.f,width(msg,15))),white);
  formatText(msg,"%s   %.4g м      /      %.5g кг",ball||scene.form[id]==SPHERE?"Диаметр":scene.form[id]?"Габарит":"Ребро",double(ball?2*e.ballRadius():scene.dims.edge),double(mass));
  if(!ball&&scene.form[id]==CUBOID){
   V v=scene.span[id]*scale;
   formatText(msg,"%.4g × %.4g × %.4g м   /   %.5g кг",v.x,v.y,v.z,mass);
  }
  label(infoX+14,infoY+51,msg,minv(14.f,14.f*254/maxv(1.f,width(msg,14))),white);
  formatText(msg,"Плотность      %.6g кг/м³",double(rho));label(infoX+14,infoY+77,msg,14,0x86e5e8);
  Probe stats=ball||!replay?Probe{}:readings[id];
  if(ball){
   float speed=replay?len(sim.flights[shot].sample(t,sim.opt).v)*scale:e.speed;
   stats.joules=.5f*mass*speed*speed;
   if(replay)stats.pascals=sim.flights[shot].pressure(t,sim.opt,2*e.ballRadius(),mass);
   formatText(msg,"Скорость      %.4g м/с",double(speed));
  }else{
   auto mat=scene.surface[id];
   if(scene.member[id].profile())
    formatText(msg,"Стенка  %.4g мм     Ось  %c",1000.*scene.member[id].wall*scale," XYZ"[scene.member[id].axis()]);
   else formatText(msg,"Трение  %.2f     Отскок  %.2f",double(mat.friction),double(mat.restitution));
  }
  label(infoX+14,infoY+103,msg,13,muted);
  V a=point*scale;
  formatText(msg,"X %.2f    Y %.2f    Z %.2f м",double(a.x),double(a.y),double(a.z));
  label(infoX+14,infoY+128,msg,13,muted);
  rect(infoX+14,infoY+144,254,1,border);
  showProbe(infoX+14,infoY+162,254,stats,replay);
  if(elastic){
   rect(infoX+14,infoY+202,254,1,border);
   auto row=[&](int i,const char* name,float value,bool stress=true){
    float yRow=infoY+219+i*21;
    label(infoX+14,yRow,name,13,muted);
    if(stress)formatText(msg,value>=1.e9f?"%.4g ГПа":"%.4g МПа",value*(value>=1.e9f?1.e-9:1.e-6));
    else formatText(msg,"%.2f",double(value));
    label(infoX+268,yRow,msg,13,0x86e5e8,2);
   };
   row(0,"Модуль Юнга",law.E);
   row(1,"Коэффициент Пуассона",law.nu,false);
   row(2,"Предел при растяжении",law.tension);
   row(3,"Предел при сжатии",law.compression);
   row(4,"Предел при сдвиге",law.shear);
   if(law.yield>0)row(5,"Предел текучести",law.yield);
  }
 }
 box(x,y,m.canLoad?617:512,41,panel,7);
 if(m.canLoad&&!m.dialog)btn(x+511,y+5,101,31,"Нагрузки U",m.loads,13);
 formatText(msg,studio?"Масштаб   %.4g м":"Деталь   %.4g м",double(scene.dims.edge));
 if(studio){
  if(btn(x+5,y+5,139,31,msg,m.dialog,13)){
   m.loads=false;
   if(m.dialog){m.dialog=false;input.click=false;return;}
   m.draft=scene.dims;m.dialog=true;m.ruler=false;map.cancel();notice=nullptr;
  }
 }else label(x+74,y+20,msg,13,white,1);
 if(!m.dialog){
  if(btn(x+149,y+5,105,31,"Линейка   L",m.ruler,13)){m.ruler=!m.ruler;m.loads=false;m.points=0;map.cancel();}
  if(btn(x+259,y+5,105,31,"Данные   I",m.info,13)){m.info=!m.info;m.loads=false;}
 }
 // A length perpendicular to the view direction at the depth being probed.
 if(hit){
  float mpp=dot(point-cam.p,cam.d)*scale/(cam.focal*Ht);
  float length=1;
  if(mpp>0){
   while(length>125*mpp)length*=.1f;
   while(length*10<=125*mpp)length*=10;
   length*=length*5<=125*mpp?5:length*2<=125*mpp?2:1;
   float pixels=length/mpp,l=x+438-pixels*.5f;
   formatText(msg,length>=.999f?"%.3g м":"%.3g см",double(length>=.999f?length:length*100));
   label(x+438,y+12,msg,12,white,1);
   rect(l,y+29,pixels,1.5f,white);
   for(int i=0;i<5;i++)rect(l+pixels*i*.25f,y+(i%2?26:23),1.5f,i%2?4:7,white);
  }
 }else{
  formatText(msg,"Сетка   %.3g м",double(scene.dims.grid));label(x+438,y+20,msg,13,muted,1);
 }
 if(m.dialog){
  float a=x+50,b=y+51;
  if(notice&&clock<noticeUntil){
   box(a,b+311,412,34,panel);label(a+206,b+328,notice,13,orange,1);
  }
  label(x+250,y+20,"Размеры в метрах",13,muted,1);
  box(a,b,412,302,0xfe111a24,10);
  label(a+20,b+25,"Масштаб карты",18);
  number(a+20,b+52,372,"Размер детали, м",m.draft.edge,.10f,2,.01f,"%.3f");
  number(a+20,b+90,372,"Шаг мерной сетки, м",m.draft.grid,.05f,10,.05f,"%.2f");
  formatText(msg,"Шаг ячеек   %.4g м     /     Шов   %.3g мм",double(m.draft.spacing()),1000.*(m.draft.spacing()-m.draft.edge));
  label(a+20,b+141,msg,14,0x86e5e8);
  formatText(msg,"Карта   %.4g × %.4g м     /     Высота   %.4g м",80.*m.draft.spacing(),80.*m.draft.spacing(),64.*m.draft.spacing());
  label(a+20,b+165,msg,14,muted);
  label(a+20,b+198,"Сохранить",14,muted);
  if(btn(a+144,b+183,124,30,"Плотность",m.keepDensity,14))m.keepDensity=true;
  if(btn(a+276,b+183,116,30,"Массу",!m.keepDensity,14))m.keepDensity=false;
  label(a+20,b+232,"Меняются все детали. Размер снарядов сохраняется.",13,muted);
  if(btn(a+20,b+255,172,33,"Отмена",0,14))m.dialog=false;
  if(btn(a+200,b+255,192,33,"Применить",2,14)){
   float ratio=m.draft.edge/scene.dims.edge;
   float f=m.keepDensity?ratio*ratio*ratio:1;
   for(int i=0;i<scene.n;i++)if(scene.kg[i]*f<.000001f||scene.kg[i]*f>1.e9f){
    fault="Масса вне диапазона. Сохраните массу";return;
   }
   map.history.mark(scene);
   for(int i=0;i<scene.n;i++)scene.kg[i]*=f;
   if(meter.densityInput||map.brush.recipe)
    map.brush.kg=clamp(map.brush.kg*ratio*ratio*ratio,.000001f,1.e9f);
   scene.dims=m.draft;options.unitScale=scene.dims.unit();
   syncTools();m.dialog=false;map.dirty=true;mapChanged();
  }
 }
}
