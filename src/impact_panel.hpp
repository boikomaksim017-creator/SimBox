#pragma once

inline void Application::impactPanel(float x,float y,float w){
 auto& a=options.impact;
 char s[120];
 label(x,y+13,"Адаптивный шаг",16);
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
 label(x,y+270,"Масса блоков",16);
 for(int i=0;i<2;i++)if(btn(x+i*150,y+291,146,32,i?"По плотности":"Из карты",a.byDensity==i,14)){
  a.byDensity=i;modified=true;
 }
 label(x,y+346,a.byDensity?"Плотность материала × объём блока":"Сохраняются заданные массы",14);
 label(x,y+369,a.byDensity?"Только при расчёте. Карта не меняется.":"Ручные значения учитываются.",13,muted);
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
 float row=y+90;
 auto lineItem=[&](const char* title,double value,u32 color=white){
  label(x+15,row,title,13,muted);
  formatText(s,"%.5g",value*unit);
  label(x+266,row,s,14,color,2);row+=23;
 };
 lineItem("Запуск шаров",e.launch);
 lineItem("Работа зарядов",e.charge);
 lineItem("Работа тяжести",e.gravity);
 rect(x+15,row-10,252,1,border);row+=6;
 lineItem("Шары в конце",e.balls);
 lineItem("Блоки",e.solid);
 lineItem("Обломки",e.chips);
 lineItem("Упругая энергия",e.elastic);
 lineItem("Разрывы, оценка",e.fracture);
 lineItem("Контакты и трение",e.contacts);
 lineItem("Воздух и затухание",e.air+e.damping);
 lineItem("Ограничение скорости",e.clipping,e.clamps?orange:white);
 lineItem("Остаток баланса",e.residual(),orange);
 label(x+15,row+3,"Включает неучтённые потери",12.5f,muted);
 rect(x+15,row+23,252,1,border);
 formatText(s,"Пик   %d Гц    /    Шагов   %d",e.peakHz,e.steps);
 label(x+15,row+45,s,14,white);
 formatText(s,"Повторов   %d    /    Отсечек   %d",e.retries,e.clamps);
 label(x+15,row+68,s,13,e.clamps?orange:muted);
 if(e.clamps)label(x+15,row+92,"Попробуйте повысить предел",13,orange);
}
