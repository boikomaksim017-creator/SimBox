#pragma once

// Keep the preview separate from the experiment until the player accepts it.
inline void Application::airPanel(int w,int h){
 auto& a=environment.draft;
 float x=W-382,y=76,b=338;
 box(x-20,y,378,504,panel,10);
 label(x,y+30,"Среда",21);
 if(btn(x+b-85,y+14,85,31,"Сброс",0,14)){
  a=Atmosphere::standard();environment.drag=.12f;
 }
 rect(x,y+58,b,1,border);
 label(x,y+82,"Атмосфера",16);
 if(btn(x,y+104,166,35,"Воздух",!a.vacuum)){
  a.vacuum=0;if(!a.density)a.density=1.225f;
 }
 if(btn(x+172,y+104,166,35,"Вакуум",a.vacuum))a.vacuum=1;
 if(!a.vacuum){
  number(x,y+153,b,"Плотность, кг/м³",a.density,0,20,.025f,"%.3f");
  number(x,y+189,b,"Сопр. при 1,225 кг/м³",environment.drag,0,3,.01f,"%.3f");
 }else{
  label(x,y+169,"Плотность воздуха  0 кг/м³",14);
  label(x,y+203,"Гравитация и трение сохраняются",14,muted);
 }
 char text[128];
 if(a.factor()*environment.drag>0)formatText(text,"Сопротивление в сцене     %.4g  1/с",double(a.factor()*environment.drag));
 else formatText(text,"Без сопротивления воздуха");
 label(x,y+242,text,14,orange);
 rect(x,y+267,b,1,border);
 label(x,y+300,"Туман",16);
 if(btn(x+b-110,y+283,110,33,a.fog?"Включён":"Выключен",a.fog,14))a.fog=!a.fog;
 if(a.fog){
  number(x,y+329,b,"Начало, м",a.start,0,499,1,"%.1f");
  number(x,y+365,b,"Полная дымка, м",a.end,a.start+1,500,1,"%.1f");
 }else label(x,y+349,"Дальние объекты видны без дымки",14,muted);
 label(x,y+415,"Туман меняет только видимость",14,muted);
 rect(x,y+436,b,1,border);
 bool cancel=btn(x,y+451,156,36,"Отмена   Esc")||input.press[27];
 bool apply=btn(x+164,y+451,b-164,36,"Применить",2);
 if(apply||cancel){
  field.finish(apply);environment.open=false;
  if(apply&&a.valid()&&(a!=options.air||options.drag!=environment.drag)){
   if(building)map.history.mark(scene,&options);
   options.air=a;options.drag=environment.drag;map.dirty=true;sim.estimate=0;
  }
 }
 renderer.air=cancel?options.air:a;
 renderer.draw(cam,poses,scene,-1,w,h,building?&map:nullptr,nullptr,nullptr,0,!options.detail.grid,nullptr,&options);
 renderer.overlay();input.reset();
}
