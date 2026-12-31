#pragma once

inline void Application::impactPanel(float x,float y,float w){
 auto& a=options.impact;
 char s[120];
 label(x,y+13,options.local()?"Время · адаптивный шаг":"Адаптивный шаг",16);
 label(x+w,y+13,"CPU",13,orange,2);
 const char* names[]={"Быстро","Баланс","Точно","Ультра","Свой предел"};
 for(int i=0;i<5;i++){
  float col=i==4?x:x+(i%2)*150;
  float row=y+35+(i/2)*38;
  auto profile=a;profile.profile=i;
  if(i==4)formatText(s,"%s",names[i]);
  else formatText(s,"%s    %d Гц",names[i],profile.target());
  if(btn(col,row,i==4?w:146,32,s,a.profile==i,13)){
   a.profile=i;modified=true;
  }
 }
 if(a.profile==4)integer(x,y+151,w,"Предел, Гц",a.customHz,240,16000,120);
 else label(x,y+164,"При ударе шаг делится пополам",13,muted);
 formatText(s,"Расчёт    %d — %d Гц",options.baseHz(),options.clockHz());
 label(x,y+201,s,16,orange);
 formatText(s,"Запись    %d Гц",options.rate);label(x+w,y+201,s,13,muted,2);
 label(x,y+226,options.refinement()>1?"Выше предел — дольше расчёт":
   "Для уточнения снизьте базовую частоту",13,muted);
 rect(x,y+248,w,1,border);
 if(options.local()){
  integer(x,y+255,w,"Размер ячейки, мм",options.spatialMM,10,500,5);
  constexpr int mm[]={160,80,40,20,10};
  for(int j=0;j<5;j++){
   formatText(s,"%d",mm[j]);
   if(btn(x+60*j,y+290,56,26,s,options.spatialMM==mm[j],13)){
    options.spatialMM=mm[j];modified=true;
   }
  }
  int level=options.localLevel(scene.dims.edge);
  formatText(s,"Цель   %.2f мм    /    Делений   %d",1000*scene.dims.edge/(1<<level),level);
  label(x,y+331,s,13,orange);
 }else label(x,y+270,"Масса блоков",16);
 for(int i=0;i<2;i++)if(btn(x+i*150,y+(options.local()?350:291),146,32,i?"По плотности":"Из карты",a.byDensity==i,14)){
  a.byDensity=i;modified=true;
 }
 if(!options.local()){
  label(x,y+346,a.byDensity?"Плотность материала × объём блока":"Сохраняются заданные массы",14);
  label(x,y+369,a.byDensity?"Только при расчёте. Карта не меняется.":"Ручные значения учитываются.",13,muted);
 }
 double kg=0;
 for(int i=0;i<scene.n;i++)kg+=scene.bakeMass(i,options);
 formatText(s,"Масса конструкции    %.6g кг",kg);
 label(x,y+395,s,14,orange);
}

inline void Application::energyPanel(float x,float y){
 const auto& e=sim.lattice.debris.energy;
 double unit=double(sim.opt.unitScale)*sim.opt.unitScale/1000.;
 char s[112];
 box(x,y,282,484,panel,9);
 label(x+15,y+25,"Энергия",18);
 if(btn(x+171,y+11,97,28,"К записи",0,13))showEnergy=false;
 label(x+15,y+58,"Итог всего опыта, кДж",14,muted);
 float row=y+(options.local()?82:90);
 auto lineItem=[&](const char* title,double value,u32 color=white){
  label(x+15,row,title,13,muted);
  formatText(s,"%.5g",value*unit);
  label(x+266,row,s,14,color,2);row+=options.local()?20:23;
 };
 lineItem("Запуск шаров",e.launch);
 lineItem("Работа зарядов",e.charge);
 lineItem("Работа тяжести",e.gravity);
 rect(x+15,row-10,252,1,border);row+=6;
 lineItem("Шары в конце",e.balls);
 lineItem("Блоки",e.solid);
 lineItem("Обломки",e.chips);
 lineItem("Упругая энергия",e.elastic);
 if(options.local()){
  lineItem("Деформация",e.deform);
  lineItem("Смятие",e.crush);
 }
 lineItem("Разрывы, оценка",e.fracture+e.surfaces);
 lineItem("Контакты и трение",e.contacts);
 lineItem("Воздух и затухание",e.air+e.damping);
 lineItem("Ограничение скорости",e.clipping,e.clamps?orange:white);
 lineItem("Остаток баланса",e.residual(),orange);
 label(x+15,row+3,"Включает неучтённые потери",12.5f,muted);
 rect(x+15,row+23,252,1,border);
 formatText(s,"Пик   %d Гц    /    Шагов   %d",e.peakHz,e.steps);
 label(x+15,row+45,s,14,white);
 formatText(s,options.local()?"Уточнений   %d    /    Отсечек   %d":"Повторов   %d    /    Отсечек   %d",e.retries,e.clamps);
 label(x+15,row+68,s,13,e.clamps?orange:muted);
 if(options.local()){
  formatText(s,"Ошибки   %.2g кг·м/с   %.2g Дж",sim.local.maxDeltaP,sim.local.maxDeltaE);
  label(x+15,row+92,s,12,muted);
 }else if(e.clamps)label(x+15,row+92,"Попробуйте повысить предел",13,orange);
}

inline void Application::tracePanel(float x,float y){
 const auto& tr=sim.local;
 char s[120];
 box(x,y,282,484,panel,9);
 label(x+15,y+25,"Удар",18);
 if(btn(x+171,y+11,97,28,"К записи",0,13))showTrace=false;
 int shot=focusFlight;
 if(shot<0)shot=craterShot();
 if(shot<0)for(int k=0;k<scene.count;k++)if(sim.flights[k].count){shot=k;break;}
 if(shot>=0){
  auto& path=sim.flights[shot];
  formatText(s,"Снаряд %d    /    J",shot+1);label(x+15,y+60,s,13,muted);
  if(t>=path.keys[0].time){
   auto v=path.sample(t,sim.opt).v;
   formatText(s,"%.4g м/с",len(v)*sim.opt.unitScale);
  }else formatText(s,"До запуска");
  label(x+266,y+60,s,17,orange,2);
  label(x+15,y+88,"Глубина контакта",14,muted);
  if(path.first<0||t<path.keys[path.first].time)formatText(s,"—");
  else formatText(s,"%.4g мм",1000.*tr.distance(shot,path,t));
  label(x+266,y+88,s,15,white,2);
 }else label(x+15,y+70,"В опыте нет снарядов",14,muted);
 int last=tr.count-1;if(last<1)return;
 int index=clamp(int(t*sim.opt.rate+1.e-7),0,last);
 auto& f=tr.frames[index];
 double scale=double(sim.opt.unitScale)*sim.opt.unitScale/1000.;
 constexpr u32 mint=0x65e1cf;
 rect(x+15,y+111,252,1,border);
 formatText(s,"кДж    /    %.3f с",double(index)/sim.opt.rate);
 label(x+15,y+134,s,14);
 box(x+15,y+155,252,79,0x10161e,4);
 // The same 0.4 s window follows the playhead for both curves.
 int span=minv(last,maxv(2,int(sim.opt.rate*.4f+.5f)));
 int left=clamp(index-span/2,0,last-span);
 double peak=1.e-8;
 for(int k=left;k<=left+span;k++)peak=maxv(peak,maxv(tr.frames[k].balls,tr.frames[k].debris));
 float prevB=0,prevD=0,prevX=0;
 for(int k=0;k<=span;k++){
  auto& a=tr.frames[left+k];
  float b=y+229-float(69*a.balls/peak),d=y+229-float(69*a.debris/peak);
  float u=x+19+244.f*k/span;
  if(k){line(prevX,prevD,u,d,1.8f,mint);line(prevX,prevB,u,b,1.8f,orange);}
  prevB=b;prevD=d;prevX=u;
 }
 rect(x+19+244.f*(index-left)/span,y+155,1,79,white);
 formatText(s,"%.2f — %.2f с",double(left)/sim.opt.rate,double(left+span)/sim.opt.rate);
 label(x+266,y+134,s,12,muted,2);
 float row=y+254;
 auto item=[&](const char* title,double val,u32 c=white){
  label(x+15,row,title,13,c);formatText(s,"%.5g",val*scale);
  label(x+266,row,s,14,c,2);row+=23;
 };
 item("Шары",f.balls,orange);item("Осколки",f.debris,mint);
 item("Блоки",f.blocks);item("Упругая энергия",f.strain);
 item("Деформация",f.deform);item("Смятие",f.crush);
 item("Разрывы",f.fracture);item("Прочие потери",f.other);
 rect(x+15,y+431,252,1,border);
 if(f.cuts)formatText(s,"Мин. ячейка   %.3g мм    /    %d дел.",f.edgeMM,f.cuts);
 else formatText(s,"Локальных делений нет");
 label(x+15,y+446,s,13,muted);
 if(f.blocked)label(x+15,y+467,"Лимит осколков достигнут",13,orange);
 else label(x+15,y+467,"Энергия по всей сцене",13,muted);
}
