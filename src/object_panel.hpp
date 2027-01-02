#pragma once

// A focused editor with live preview. The rest of the studio cannot
// mutate the scene, delete the selection or consume a name as shortcuts.
inline void Application::objectFrame(int w,int h){
 auto& d=map.itemEdit;auto& draft=map.history.temp;
 int id=d.id;
 if(id<0||id>=scene.n){d.open=false;field.finish(false);input.reset();return;}
 float x=W-290,y=75,wide=260,unit=scene.dims.unit();
 auto& p=input.press;
 cam.xoff=-66.f/W;cam.focal=1.f;
 if(input.right){
  cam.yaw+=input.dx*.004f;cam.tilt=clamp(cam.tilt-input.dy*.004f,-1.535f,1.535f);cam.basis();
 }
 if(input.wheel&&input.x<W-315)cam.p+=cam.d*(input.wheel*1.1f);
 cam.p.y=maxv(cam.p.y,.18f);
 if(input.click)d.typing=d.replaceText=hover(x,y+42,wide,31);
 if(input.blurred)d.typing=false;
 bool acceptKey=p[13]&&!d.typing;
 bool goToLoads=!d.typing&&p['U'];
 if(d.typing){
  if(input.key[17]&&p['A'])d.replaceText=true;
  if(p[8])d.rename(8);
  if(p[46])d.rename(127);
  if(!input.key[17])for(int j=0;j<input.typed;j++)d.rename(input.chars[j]);
  if(p[13]||p[9])d.typing=false;
 }

 char msg[168];
 const u32 mint=0x75e5cf,red=0xff8865;
 rect(0,0,W,59,0x11171e);rect(0,58,W,1,border);
 cube(30,29,15,orange);label(56,28,"SimBox",24);
 rect(160,15,1,29,border);label(178,29,"Инспектор",17,orange);
 label(300,29,"Изменения видны до применения",15,muted);
 label(W-22,29,"ПКМ   Обзор         Колесо   Масштаб         Esc   Отмена",14,muted,2);
 box(x-14,y,288,590,panel,9);
 const char* title=d.ink.shapeTitle();
 int part=d.ink.part&15;
 if(part>=PANEL&&part<=SHELVES){
  const char* names[]={"","Панель","Окно","Дверь","Стол","Стул","Растение","Светильник","Стеллаж"};
  title=names[part];
 }
 formatText(msg,"№ %d    %s",id+1,title);
 label(x,y+22,msg,17);
 label(x+wide,y+22,"Имя",13,muted,2);
 box(x,y+42,wide,31,d.typing?orange:border);
 box(x+1,y+43,wide-2,29,d.typing&&d.replaceText?0x493122:0x10161e);
 auto name=d.name.value;
 float titleSize=minv(15.f,15.f*230/maxv(1.f,width(name,15)));
 label(x+10,y+57,*name?name:"Введите название",titleSize,*name?white:muted);
 if(d.typing&&!d.replaceText)rect(x+12+width(name,titleSize),y+49,1,16,orange);
 if(btn(x,y+82,128,32,"Геометрия",!d.material,14))d.material=false;
 if(btn(x+132,y+82,128,32,"Материал",d.material,14))d.material=true;

 if(!d.material){
  label(x,y+134,"Положение, м",15,white);
  label(x+wide,y+134,"По габариту",13,muted,2);
  number(x,y+151,wide,"X    Центр",d.location.x,-41*pitch*unit,41*pitch*unit,.001f,"%.3f");
  number(x,y+185,wide,"Y    Основание",d.location.y,0,64*pitch*unit,.001f,"%.3f");
  number(x,y+219,wide,"Z    Центр",d.location.z,-41*pitch*unit,41*pitch*unit,.001f,"%.3f");
  rect(x,y+258,wide,1,border);
  label(x,y+275,"Размеры, м",15);
  auto& r=d.ink.member;
  if(d.ink.form==CUBOID){
   if(d.ink.turned())label(x+wide,y+275,"Локальные оси",13,muted,2);
   number(x,y+292,wide,"X    Длина",d.size.x,.01f*unit,80*pitch*unit,.001f,"%.3f");
   number(x,y+326,wide,"Y    Высота",d.size.y,.01f*unit,64*pitch*unit,.001f,"%.3f");
   number(x,y+360,wide,"Z    Глубина",d.size.z,.01f*unit,80*pitch*unit,.001f,"%.3f");
   if(r.kind){
    label(x,y+412,r.kind==SLAB?"Нормаль":"Ось",14,muted);
    for(int j=1;j<=3;j++)if(btn(x+26+j*44,y+398,40,28,j==1?"X":j==2?"Y":"Z",r.axis()==j,14)&&r.axis()!=j)
     d.orient(j,false);
    if(btn(x+202,y+398,58,28,"90°",0,14))d.orient(0,true);
   }else if(btn(x,y+398,wide,28,"Поменять X и Z",0,14))d.size={d.size.z,d.size.y,d.size.x};
   if(r.profile()){
    float maxMM=.49f*minv(component(d.size,r.u),component(d.size,r.v))*1000;
    number(x,y+433,wide,"Стенка, мм",d.wallMM,.5f*unit,maxMM,.1f,"%.2f");
   }
  }else{
   if(d.ink.form==BLOCK&&!part){
    formatText(msg,"%.5g × %.5g × %.5g",d.size.x,d.size.y,d.size.z);
    label(x,y+310,msg,16,mint);
   }else number(x,y+292,wide,d.ink.form==SPHERE?"Диаметр":"Размер",d.size.x,.01f*unit,64*pitch*unit,.001f,"%.3f");
   label(x,y+349,"9    Выделите деталь",14,muted);
   label(x,y+372,"N    Потяните за квадрат на оси",14,muted);
   if(prismForm(d.ink.form)&&btn(x,y+398,wide,28,"Повернуть призму",0,14))d.ink.form=d.ink.form==PRISM?PRISM_X:PRISM;
  }
 }else{
  const auto& lib=scene.recipes;
  for(int j=0;j<materialCount;j++){
   int active=!d.ink.recipe&&j==d.ink.surface.kind;
   float left=x+(j<4?66*j:52*(j-4)),top=y+126+35*(j>=4),size=j<4?62:49;
   if(btn(left,top,size,31,j==tempered?"Закал.":palette[j].title,active,j<4?12:11))d.setMaterial(scene,j);
   rect(left+5,top+27,size-10,2,palette[j].rgb);
  }
  if(lib.count){
   if(btn(x,y+196,33,26,"<",0,14))d.setMaterial(scene,materialCount+(d.ink.recipe>1?d.ink.recipe-2:lib.count-1));
   if(btn(x+227,y+196,33,26,">",0,14))d.setMaterial(scene,materialCount+d.ink.recipe%lib.count);
   const char* text=lib.has(d.ink.recipe)?lib.get(d.ink.recipe).name:"Материалы карты";
   label(x+130,y+209,text,minv(14.f,14.f*182/maxv(1.f,width(text,14))),d.ink.recipe?orange:muted,1);
  }else label(x,y+209,"При изменении размера сохранять",13,muted);
  if(btn(x,y+231,128,27,"Плотность",!d.lockMass,13))d.lockMass=false;
  if(btn(x+132,y+231,128,27,"Массу",d.lockMass,13))d.lockMass=true;
  if(d.lockMass)number(x,y+266,wide,"Масса, кг",d.mass,.000001f,1.e9f,1,"%.6g");
  else number(x,y+266,wide,"Плотность, кг/м³",d.rho,.000000000001f,1.e18f,10,"%.6g");
  Surface& surface=d.ink.surface;
  number(x,y+330,wide,"Прочность",surface.hardness,.05f,10,.05f,"%.2f");
  number(x,y+364,wide,"Трение",surface.friction,0,2,.02f,"%.2f");
  number(x,y+398,wide,"Отскок",surface.restitution,0,1,.02f,"%.2f");
  if(!d.ink.form)number(x,y+432,wide,"Сцепление",surface.bond,0,10,.05f,"%.2f");
 }

 const char* error=map.inspectObject(scene);
 if(d.material){
  if(d.lockMass)formatText(msg,"Плотность    %.6g кг/м³",d.rho);
  else formatText(msg,"Масса    %.6g кг",d.mass);
  label(x,y+311,msg,14,mint);
 }
 rect(x,y+471,wide,1,border);
 if(error){
  if(d.collision>=0)formatText(msg,"Пересечение с № %d",d.collision+1);
  else formatText(msg,"%s",error);
 }else if(d.lost)formatText(msg,"Будет удалено стыков    %d",d.lost);
 else formatText(msg,"Стыков    %d      /      %.5g кг",d.links,d.mass);
 label(x,y+490,msg,minv(14.f,14.f*257/maxv(1.f,width(msg,14))),error||d.lost?red:mint);
 bool loadsAvailable=!options.nodes&&LoadPath::available(draft);
 if(loadsAvailable)goToLoads|=btn(x,y+505,wide,28,"Применить и к нагрузкам    U",0,13);
 else label(x,y+519,"Enter    Применить правки",13,muted);
 goToLoads&=loadsAvailable;
 bool cancel=btn(x,y+542,107,35,"Отмена",0,14)||p[27];
 bool apply=btn(x+112,y+542,148,35,"Применить",error?0:2,15)||acceptKey||goToLoads;
 if(cancel){
  field.finish(false);d.open=false;
 }else if(apply&&!error){
  field.finish(true);error=map.applyObject(scene);
  if(!error){
   mapChanged();
   if(goToLoads){meter.reset();meter.info=false;meter.loads=true;meter.locked=meter.focus=id;}
   else notify("Свойства детали сохранены");
  }else notify(error);
 }
 auto& shown=d.open?draft:scene;
 for(int i=0;i<shown.n;i++)poses[i]=shown.pose(i);
 renderer.draw(cam,poses,shown,id,w,h,&map);
 renderer.overlay();input.reset();
}
