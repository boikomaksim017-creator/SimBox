#pragma once

// Keep edits in a draft. Esc and typing should never paint or fire a shot.
inline void Application::readRecipe(int slot){
 auto& w=workshop;
 w.slot=slot;w.typing=false;w.error=nullptr;
 auto ink=map.brush;
 if(slot)w.recipe=scene.recipes.get(slot);
 else{
  w.recipe={};w.recipe.surface=ink.surface;
  w.recipe.rho=clamp(ink.kg/paintVolume(ink,scene.dims.edge),.1f,50000.f);
  w.recipe.color=scene.recipes.has(ink.recipe)?scene.recipes.get(ink.recipe).color:palette[ink.surface.kind].rgb;
  formatText(w.recipe.name,"Материал %d",scene.recipes.count+1);
 }
 for(int i=0;i<3;i++)w.rgb[i]=(w.recipe.color>>(16-8*i))&255;
}
inline void Application::useRecipe(int slot){
 auto& r=scene.recipes.get(slot);int form=map.brush.form;
 V span=map.brush.span;
 map.brush={r.surface,0,form,slot,0,span,map.brush.member};
 map.brush.kg=clamp(r.rho*paintVolume(map.brush,scene.dims.edge),.000001f,1.e9f);
 meter.densityInput=true;
}
inline void Application::syncTools(){
 int slot=map.brush.recipe;
 if(scene.recipes.has(slot))useRecipe(slot);
 else if(slot)setMaterial(map.brush.surface.kind);
 auto& l=scene.limits;
 if(scene.recipes.has(brush.ball.recipe))scene.recipes.bind(brush,brush.ball.recipe);
 else if(brush.ball.recipe)brush.ball={};
 brush.mass=clamp(brush.mass,.001f,l.mass);brush.speed=clamp(brush.speed,.1f,l.speed);
 brush.diameter=clamp(brush.diameter,.05f,l.diameter);
 for(int i=0;i<map.copied;i++){
  Paint& p=map.clipboard[i].ink;
  if(!p.recipe)continue;
  if(!scene.recipes.has(p.recipe)){map.copied=0;break;}
  auto& r=scene.recipes.get(p.recipe);
  p.surface=r.surface;p.kg=clamp(r.rho*paintVolume(p,scene.dims.edge),.000001f,1.e9f);
 }
}
inline void Application::openWorkshop(int page){
 field.finish(true);map.cancel();notice=nullptr;
 auto& w=workshop;w={};w.page=page;w.limits=scene.limits;
 if(page==1)readRecipe(scene.recipes.has(map.brush.recipe)?map.brush.recipe:scene.recipes.count==Recipes::capacity?1:0);
 if(page==3){
  auto& e=w.shot=eventIndex>=0?scene.events[eventIndex]:brush;
  if(e.material){
   auto p=palette[e.material-1].paint.surface;
   e.ball={0,1,densities[e.material-1],p.friction,p.restitution};e.material=0;
  }
  e.ball.recipe=0;
  if(!e.ball.contact){e.ball.friction=.58f;e.ball.restitution=.24f;}
 }
 input.reset();
}
static const char* limitError(const Scene& scene,const Limits& limits){
 if(limits.blocks<scene.n)return "Блоков больше лимита";
 if(!limits.valid())return "Проверьте значения";
 for(int k=0;k<scene.count;k++){
  const auto& e=scene.events[k];
  if(!e.projectile)continue;
  if(e.speed>limits.speed)return "Скорость снаряда выше лимита";
  if(e.ballRadius()>.5f*limits.diameter)return "Диаметр снаряда больше лимита";
  if(e.manual()&&e.mass>limits.mass)return "Масса снаряда больше лимита";
  if(!e.validBall(limits))return "Проверьте параметры снаряда";
 }
 return nullptr;
}
inline void Application::finishWorkshop(){
 auto& w=workshop;field.finish(true);
 if(w.page==1){
  if(!w.recipe.valid()){w.error="Укажите название материала";return;}
  if(!w.slot&&scene.recipes.count>=Recipes::capacity){w.error="Все 12 мест заняты";return;}
  map.history.mark(scene);
  if(!w.slot)w.slot=++scene.recipes.count;
  auto& r=scene.recipes.items[w.slot-1];r=w.recipe;
  for(int i=0;i<scene.n;i++)if(scene.recipe[i]==w.slot){
   scene.surface[i]=r.surface;scene.fromDensity(i);
  }
  for(int i=0;i<scene.count;i++)if(scene.events[i].ball.recipe==w.slot)scene.recipes.bind(scene.events[i],w.slot);
  useRecipe(w.slot);syncTools();
 }else if(w.page==2){
  w.error=limitError(scene,w.limits);
  if(w.error)return;
  map.history.mark(scene);
  scene.limits=w.limits;
  if(w.recalculate)for(int i=0;i<scene.n;i++)scene.fromDensity(i);
  syncTools();
 }else{
  auto& e=w.shot;
  e.mass=e.massKg();
  if(eventIndex>=0){map.history.mark(scene);scene.events[eventIndex]=e;}
  else brush=e;
 }
 map.dirty=true;sim.estimate=0;w={};
}
inline void Application::materialsPanel(float x,float y){
 auto& w=workshop;Recipe& r=w.recipe;auto& lib=scene.recipes;
 char msg[100];
 formatText(msg,"В карте     %d / %d",lib.count,Recipes::capacity);
 label(x+20,y+79,msg,14,muted);
 if(lib.count<Recipes::capacity&&btn(x+17,y+99,189,33,"+   Создать",!w.slot,14))readRecipe(0);
 for(int i=0;i<lib.count;i++){
  auto& mat=lib.items[i];float t=y+139+i*28;
  if(btn(x+17,t,189,26,"",w.slot==i+1))readRecipe(i+1);
  box(x+25,t+6,14,14,mat.color|0xff000000,3);
  label(x+47,t+13,mat.name,minv(13.f,13.f*153/maxv(1.f,width(mat.name,13))),w.slot==i+1?orange:white);
 }
 rect(x+220,y+64,1,409,border);x+=239;
 if(input.click){
  w.typing=hover(x,y+64,411,35);w.replace=w.typing;
 }
 if(w.typing){
  if(input.key[17]&&input.press['A'])w.replace=true;
  int n=0;while(n<35&&r.name[n])n++;
  if(input.press[8]){
   if(w.replace)n=0;
   else if(n){do{--n;}while(n&&(byte(r.name[n])&192)==128);}
   w.replace=false;
  }
  for(int i=0;i<input.typed;i++){
   int c=input.chars[i];
   if(w.replace){n=0;w.replace=false;}
   if(n+(c>127?2:1)>35)break;
   if(c>127){r.name[n++]=char(192|(c>>6));c=128|(c&63);}
   r.name[n++]=char(c);
  }
  r.name[n]=0;
  if(w.error&&r.valid())w.error=nullptr;
  if(input.press[13])w.typing=false;
 }
 box(x,y+64,411,35,w.typing?orange:border,5);
 box(x+1,y+65,409,33,w.typing&&w.replace?0x493122:0x10161e,5);
 label(x+12,y+81,r.name[0]?r.name:"Название",minv(16.f,16.f*387/maxv(1.f,width(r.name,16))),white);
 label(x,y+121,"Основа разрушения",14,muted);
 for(int i=0;i<8;i++){
  if(btn(x+104*(i%4),y+138+34*(i/4),99,30,palette[i].title,r.surface.kind==i,13)){
   r.surface=palette[i].paint.surface;r.rho=densities[i];
   for(int k=0;k<3;k++)w.rgb[k]=(palette[i].rgb>>(16-8*k))&255;
  }
 }
 number(x,y+217,411,"Плотность, кг/м³",r.rho,.1f,50000,10,"%.6g");
 number(x,y+251,411,"Сцепление",r.surface.bond,0,10,.05f,"%.2f");
 number(x,y+285,411,"Прочность",r.surface.hardness,.05f,10,.05f,"%.2f");
 number(x,y+319,411,"Трение",r.surface.friction,0,2,.02f,"%.2f");
 number(x,y+353,411,"Отскок",r.surface.restitution,0,1,.02f,"%.2f");
 for(int k=0;k<3;k++)integer(x+139*k,y+391,132,k==0?"R":k==1?"G":"B",w.rgb[k],0,255);
 r.color=u32((w.rgb[0]<<16)|(w.rgb[1]<<8)|w.rgb[2]);
 box(x,y+431,68,24,r.color|0xff000000,5);
 formatText(msg,"%s     %.6g кг     /     %.4g м",formTitle(map.brush.form),double(paintVolume(map.brush,scene.dims.edge)*r.rho),double(scene.dims.edge));
 if(map.brush.form==CUBOID)formatText(msg,"%s     %.6g кг     /     %.4g м³",map.brush.shapeTitle(),
  double(paintVolume(map.brush,scene.dims.edge)*r.rho),double(paintVolume(map.brush,scene.dims.edge)));
 label(x+81,y+443,msg,14,0x86e5e8);
}
inline void Application::limitsPanel(float x,float y){
 auto& w=workshop;auto& l=w.limits;char msg[140];
 x+=27;
 integer(x,y+79,615,"Блоков на карте     /     до 32 768",l.blocks,1,MAX_N,128);
 formatText(msg,"Занято   %d     /     Запись при лимите   %.1f МиБ без осколков",scene.n,double(options.bytes(l.blocks))/1048576.);
 label(x,y+130,msg,14,l.blocks<scene.n?orange:muted);
 rect(x,y+158,615,1,border);
 label(x,y+186,"Максимальные параметры шара",17);
 number(x,y+212,615,"Ручная масса, кг     /     до 1 000 000",l.mass,1,1000000,50,"%.7g");
 number(x,y+251,615,"Скорость, м/с     /     до 1 000",l.speed,5,1000,10,"%.4g");
 number(x,y+290,615,"Диаметр, м     /     до 6",l.diameter,.05f,6,.05f,"%.3g");
 label(x,y+344,"У сплошных шаров масса определяется объёмом и плотностью.",14,muted);
 rect(x,y+372,615,1,border);
 if(btn(x,y+395,175,36,"Сохранить массы",!w.recalculate,14))w.recalculate=false;
 if(btn(x+181,y+395,226,36,"Пересчитать по плотности",w.recalculate,14))w.recalculate=true;
 if(btn(x+425,y+395,190,36,"Исходные лимиты",0,14))l=Limits::standard();
 w.error=limitError(scene,l);
 label(x,y+454,w.recalculate?"Пересчёт затронет все детали карты, включая ручные массы.":"Текущие массы блоков останутся без изменений.",14,w.recalculate?orange:muted);
}
inline void Application::ballPanel(float x,float y){
 auto& w=workshop;auto& e=w.shot;auto& l=scene.limits;
 char msg[130];x+=27;
 if(btn(x,y+77,300,35,"Ручная масса",e.manual())&&!e.manual()){
  e.mass=clamp(e.massKg(),.001f,l.mass);e.ball.rho=0;
 }
 if(btn(x+312,y+77,303,35,"По плотности",!e.manual())&&e.manual())e.ball.rho=clamp(e.density(),.1f,50000.f);
 if(e.manual())number(x,y+133,615,"Масса, кг",e.mass,.001f,l.mass,1,"%.7g");
 else number(x,y+133,615,"Плотность, кг/м³",e.ball.rho,.1f,50000,10,"%.6g");
 number(x,y+172,615,"Диаметр, м",e.diameter,.05f,l.diameter,.05f,"%.3g");
 number(x,y+211,615,"Скорость, м/с",e.speed,.1f,l.speed,5,"%.5g");
 number(x,y+250,615,"Задержка, с",e.delay,0,5,.05f,"%.3g");
 if(btn(x,y+299,296,32,"Задать трение и отскок",e.ball.contact,14))e.ball.contact=1;
 if(btn(x+308,y+299,307,32,"Использовать свойства цели",!e.ball.contact,14))e.ball.contact=0;
 if(e.ball.contact){
  number(x,y+345,615,"Трение",e.ball.friction,0,2,.02f,"%.2f");
  number(x,y+383,615,"Отскок",e.ball.restitution,0,1,.02f,"%.2f");
 }else label(x,y+366,"Сейчас трение и отскок зависят только от поверхности удара.",14,muted);
 formatText(msg,"%.6g кг      /      %.6g кг/м³      /      %.5g кДж",double(e.massKg()),double(e.density()),.0005*e.massKg()*e.speed*e.speed);
 label(x,y+450,msg,16,0x86e5e8);
}
inline void Application::workshopPanel(int widthPx,int heightPx){
 auto& w=workshop;float x=(W-670)*.5f,y=(Ht-550)*.5f;
 rect(0,0,W,Ht,0x64101a26);box(x,y,670,550,0xfd151c25,11);
 label(x+20,y+29,w.page==1?"Мои материалы":w.page==2?"Лимиты карты":"Свой шар",20);
 label(x+650,y+29,w.page==1?"Свойства кисти    /    M":w.page==2?"Настройки эксперимента    /    P":"События    /    Снаряд",13,muted,2);
 rect(x+20,y+53,630,1,border);
 if(w.page==1)materialsPanel(x,y);
 else if(w.page==2)limitsPanel(x,y);
 else ballPanel(x,y);
 rect(x+20,y+477,630,1,border);
 bool pick=w.page==1&&w.slot;
 const char* tip=w.page==1?(pick?"Обновление изменит все экземпляры":"Основа задаёт тип излома"):w.page==2?"Сохраняются в файле карты":"Изменить пределы можно клавишей P";
 label(x+18,y+513,w.error?w.error:tip,12.5f,w.error?orange:muted);
 if(btn(x+308,y+496,100,35,"Отмена",0,14)||input.press[27])w={};
 else if(pick&&btn(x+416,y+496,101,35,"В кисть",1,14)){useRecipe(w.slot);w={};}
 else if(btn(x+(pick?525:416),y+496,pick?125:234,35,w.page==1?(pick?"Обновить":"Создать и взять"):"Применить",2,14))finishWorkshop();
 renderer.draw(cam,poses,scene,-1,widthPx,heightPx,building?&map:nullptr,nullptr,nullptr,0,!options.detail.grid,nullptr,&options);
 renderer.overlay();input.reset();
}
