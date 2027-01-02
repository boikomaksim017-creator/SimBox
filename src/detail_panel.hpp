// Part of Application. Refinement is a map setting. Replay styling is local.
void sectionPanel(float x,float y,float w){
 label(x,y+11,"Разбиение каркаса",17);
 if(btn(x,y+35,w,31,options.flex?"Изгиб и излом     Вкл":"Включить изгиб и излом",options.flex?1:2,14))toggleFlex();
 if(!options.flex){
  label(x,y+96,"Для мелких секций включите изгиб.",14,muted);
  label(x,y+124,"Эффекты повтора доступны и без него.",13,muted);return;
 }
 auto preset=[&](float left,float top,float size,const char* text,int level){
  if(btn(left,top,size,31,text,level==options.subdivision(),13)&&level!=options.subdivision()){
   map.history.mark(scene,&options);options.subdivide(level);
   map.dirty=modified=true;sim.estimate=0;
  }
 };
 preset(x,y+79,w,"Авто",0);
 label(x,y+134,"Первая цель каждого снаряда",14,white);
 preset(x,y+151,145,"Цель   ×3",1);preset(x+151,y+151,145,"Цель   ×4",2);
 label(x,y+206,"Все стены и перекрытия из плит",14,white);
 preset(x,y+223,145,"Плиты   ×2",3);preset(x+151,y+223,145,"Плиты   ×3",4);
 if(options.subdivision()){
  label(x,y+276,"Дробление деталей при ударе",14,white);
  auto& d=options.detail;
  const char* names[]={"Выкл","Крупно","Средне","Мелко"};
  for(int k=0;k<4;k++)if(btn(x+k*75,y+292,71,29,names[k],k==minv(d.depth,3),13)&&d.depth!=k){
   map.history.mark(scene,&options);d.depth=k;
   map.dirty=modified=true;sim.estimate=0;
  }
 }else{
  label(x,y+279,"Для физических осколков выберите",14,muted);
  label(x,y+300,"«Цель» или «Плиты» выше.",14,muted);
 }
 int n=MemberMesh::estimate(scene,&options);
 char text[120];
 if(n<0)formatText(text,"Превышен лимит тел или стыков");
 else formatText(text,"%d тел     /     %.1f МиБ кэша",n,options.bytes(n)/1048576.);
 label(x,y+341,text,15,n<0?0xff786b:orange);
 if(options.slabChips()){
  auto& d=options.detail;
  label(x,y+378,"Лимит осколков",14,white);
  formatText(text,"%d",d.limit);label(x+216,y+378,text,14,orange,1);
  bool minus=btn(x+145,y+363,28,29,"-",0,15),plus=btn(x+262,y+363,28,29,"+",0,15);
  if(minus||plus){
   map.history.mark(scene,&options);d.limit=clamp(plus?d.limit*2:d.limit/2,8,100000);
   map.dirty=modified=true;sim.estimate=0;
  }
  formatText(text,"Запись осколков до %.1f МиБ",double(d.limit)*options.frames()*sizeof(ShardSample)/1048576.);
  bool pane=false;
  for(int i=0;i<scene.n;i++)pane|=glazing(scene.surface[i].kind)&&scene.member[i].kind==SLAB;
  label(x,y+407,pane?"Стекло делится в момент удара":text,13,muted);
 }else label(x,y+380,"Множитель по каждой оси плиты.",13,muted);
 label(x,y+431,"Мельче сетка — дольше расчёт.",13,muted);
}
bool fxOpen;
void fxPanel(){
 auto& f=renderer.debrisFx.style;
 const float x=18,y=117,w=290;
 box(x,y,w,379,panel,9);
 label(x+15,y+25,"Эффекты разрушения",17);
 if(closeX(x+w-39,y+10))fxOpen=false;
 if(btn(x+14,y+52,79,31,"Выкл",!f.chips&&!f.dust&&!f.secondary,13))f={0,100,100,0,3,false};
 if(btn(x+99,y+52,94,31,"Обычно",0,13))f=DebrisFx::Style::normal();
 if(btn(x+199,y+52,77,31,"Густо",0,13))f={175,120,115,160,5,true};
 auto row=[&](int i,const char* name,int& val,int lo,int hi,int step,const char* unit){
  float top=y+99+36*i;char text[48];
  label(x+15,top+14,name,13.5f,muted);
  if(btn(x+153,top,27,28,"-",0,17))val=maxv(lo,val-step);
  if(btn(x+249,top,27,28,"+",0,17))val=minv(hi,val+step);
  if(hover(x+10,top,270,28)&&input.wheel)val=clamp(val+(input.wheel>0?step:-step),lo,hi);
  formatText(text,"%d%s",val,unit);label(x+215,top+14,text,14,val?white:muted,1);
 };
 if(options.slabChips()){
  label(x+15,y+110,"Физические осколки",15,orange);
  label(x+15,y+134,"Количество задано при запекании.",13,muted);
 }else{
  row(0,"Крошка",f.chips,0,250,25,"%");
  row(1,"Размер крошки",f.size,25,200,5,"%");
 }
 row(2,options.slabChips()?"Разлёт пыли":"Разлёт",f.spread,25,200,5,"%");
 row(3,"Плотность пыли",f.dust,0,200,10,"%");
 row(4,"Время рассеивания",f.seconds,1,8,1," с");
 if(btn(x+14,y+285,262,30,f.secondary?"Разломы и падения    Вкл":"Разломы и падения    Выкл",f.secondary,13))f.secondary=!f.secondary;
 rect(x+14,y+328,262,1,border);
 label(x+15,y+345,options.slabChips()?"Настройки пыли   /   повтор и видео":"Только повтор и видео",13,orange);
 label(x+15,y+364,options.air.factor()?"Колесо над строкой меняет значение":"В вакууме пыль отключена",12.5f,muted);
 if(hover(x,y,w,379))input.click=false;
}
