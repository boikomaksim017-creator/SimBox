#pragma once
inline void Application::videoPanel(int w,int h){
 constexpr int sizes[][2]={{1280,720},{1920,1080},{2560,1440},{3840,2160}};
 const char* names[]={"1280 × 720","1920 × 1080","2560 × 1440","3840 × 2160"};
 const int rates[]={24,30,60};
 auto& m=video;
 float x=W*.5f-284,y=Ht*.5f-172;
 auto& d=sim.lattice.debris;
 auto render=[&](int width,int height,double time,u32 target){
  renderer.draw(cam,poses,scene,-1,width,height,nullptr,options.nodes?recorded:nullptr,
   (options.nodes||options.slabChips())?&d:nullptr,time,!options.detail.grid,sim.flights,&options,&sim.structure,target,
   -1,nullptr,nullptr,&sim.connections);
 };
 double savedTime=t,shown=t;
 if(blender&&exporting==WRITING&&!input.press[27]){
  // Export on the replay thread (VRAM readback needs the active context).
  // Bound each batch so that cancellation works even on long recordings.
  double until=seconds()+.012;
  do{
   shown=alembic.time();t=shown;
   if(!readFrame()){closeVideo();input.reset();return;}
   if(!alembic.append(sim,poses,recorded)){
    closeVideo();exporting=VIDEO_ERROR;break;
   }
   if(alembic.index==alembic.total){exporting=DONE;break;}
  }while(seconds()<until);
 }else if(exporting==WRITING&&!input.press[27]){
  double current=double(m.frames)/m.fps;
  double saved=t;t=current;bool loaded=readFrame();t=saved;
  if(!loaded){
   closeVideo();t=current;input.reset();return;
  }
  render(m.width,m.height,current,renderer.offscreen);
  glReadPixels(0,0,m.width,m.height,0x1907,0x1401,m.pixels);
  glBindFramebuffer(0x8d40,0);
  if(glGetError()!=0||!m.append(d.log,cam.p,cam.r)){
   closeVideo();exporting=VIDEO_ERROR;
  }else if(m.frames==m.total){
   closeVideo();exporting=DONE;
  }
 }
 t=savedTime;
 if(exporting!=WRITING&&!readFrame()){closeVideo();input.reset();return;}
 render(w,h,exporting==WRITING?(blender?shown:maxv(0,m.frames-1)/double(m.fps)):t,0);
 rect(0,0,W,Ht,0x9909121b);box(x,y,568,344,0x151d27,10);
 if(exporting==SETUP){
  label(x+24,y+34,"Экспорт",21);
  if(btn(x+145,y+16,117,36,"Видео",!blender,15))blender=false;
  if(btn(x+268,y+16,221,36,"Blender   /   Alembic",blender,15))blender=true;
 }else if(blender){
  label(x+24,y+34,exporting==DONE?"Alembic сохранён":exporting==VIDEO_ERROR?"Не удалось записать Alembic":"Экспорт в Blender",21);
 }else label(x+24,y+34,exporting==VIDEO_ERROR?"Не удалось записать видео":exporting==DONE?"Видео сохранено":"Экспорт видео",21);
 bool exit=closeX(x+521,y+18)||(input.press[27]&&exporting!=VIDEO_ERROR);
 char s[188];
 if(blender){
  auto& a=alembic;
  if(exporting==SETUP){
   label(x+24,y+88,"Анимированная геометрия   /   .abc",18);
   formatText(s,"%d блоков     /     %.3f с     /     %d Гц",sim.n,sim.recordedTime(),sim.opt.rate);
   label(x+24,y+127,s,16,orange);
   label(x+24,y+166,"Все блоки, осколки и снаряды. Масштаб в метрах.",15);
   label(x+24,y+195,"В Blender выберите Файл / Импорт / Alembic.",15);
   label(x+24,y+244,"Большая запись может занять несколько гигабайт.",14,muted);
   label(x+24,y+302,"Весь доступный повтор",14,muted);
   if(btn(x+320,y+280,224,43,"Сохранить .abc",2,15)||input.press[13])
    exporting=a.start(sim)?WRITING:VIDEO_ERROR;
  }else if(exporting==WRITING){
   float progress=float(a.index)/a.total;
   label(x+24,y+89,a.out.name,16,muted);
   formatText(s,"%.3f из %.3f с     /     %.1f МиБ",shown,sim.recordedTime(),a.out.offset/1048576.);
   label(x+24,y+145,s,16);
   formatText(s,"%d%%",int(100*progress));label(x+544,y+145,s,18,orange,2);
   box(x+24,y+178,520,8,border);if(progress>0)box(x+24,y+178,520*progress,8,orange);
   if(btn(x+24,y+280,520,42,"Отменить    Esc"))exit=true;
  }else if(exporting==DONE){
   label(x+24,y+94,a.out.name,18,orange);
   label(x+24,y+131,"Файл находится в рабочей папке игры.",15);
   formatText(s,"%.1f МиБ     /     %.3f с     /     %d Гц",a.out.offset/1048576.,sim.recordedTime(),sim.opt.rate);
   label(x+24,y+170,s,15,muted);
   label(x+24,y+216,"Blender    /    Файл / Импорт / Alembic",16);
   if(btn(x+24,y+280,520,42,"Готово",2))exit=true;
  }else{
   label(x+24,y+104,"Проверьте свободное место и права на запись.",16);
   label(x+24,y+150,"Убедитесь, что достаточно оперативной памяти.",15,muted);
   label(x+24,y+206,"Повтор доступен без нового расчёта.",15,orange);
  }
 }else if(exporting==SETUP){
  label(x+24,y+81,"Разрешение",14,muted);
  for(int j=0;j<4;j++)if(btn(x+24+131*j,y+100,125,36,names[j],j==resolution,13))resolution=j;
  label(x+24,y+165,"Частота кадров",14,muted);
  for(int j=0;j<3;j++){
   formatText(s,"%d кадр/с",rates[j]);
   if(btn(x+24+105*j,y+184,99,34,s,j==frameRate,14))frameRate=j;
  }
  formatText(s,"AVI   /   MJPEG   /   %.3f с   /   %s",sim.recordedTime(),replaySound()?"Стерео":"Без звука");
  label(x+24,y+253,s,14,muted);
  label(x+24,y+302,"Текущий ракурс, без панелей",14,muted);
  if(btn(x+320,y+280,224,43,"Экспортировать",2,15)||input.press[13]){
   int hz=rates[frameRate],length=maxv(1,int(-floor(1.e-9-sim.recordedTime()*hz)));
   int a=sizes[resolution][0],b=sizes[resolution][1];
   if(renderer.createTarget(a,b)&&m.start(a,b,hz,length,replaySound()))exporting=WRITING;
   else{closeVideo();exporting=VIDEO_ERROR;}
  }
 }else if(exporting==WRITING){
  formatText(s,"%d × %d     /     %d кадр/с",m.width,m.height,m.fps);
  label(x+24,y+89,s,16,muted);
  float progress=float(m.frames)/m.total;
  formatText(s,"Кадр %d из %d",m.frames,m.total);label(x+24,y+145,s,16);
  formatText(s,"%d%%",int(100*progress));label(x+544,y+145,s,18,orange,2);
  box(x+24,y+178,520,8,border);if(progress>0)box(x+24,y+178,520*progress,8,orange);
  label(x+24,y+228,m.name,15,muted);
  if(btn(x+24,y+280,520,42,"Отменить    Esc"))exit=true;
 }else if(exporting==DONE){
  if(m.number==m.firstNumber)formatText(s,"%s",m.name);
  else formatText(s,"SimBox-Video-%03d.avi   —   %s",m.firstNumber,m.name);
  label(x+24,y+108,s,18,orange);
  label(x+24,y+152,"Файл находится в рабочей папке игры.",15);
  formatText(s,"%d × %d     /     %d кадров     /     %d кадр/с",m.width,m.height,m.frames,m.fps);
  label(x+24,y+197,s,15,muted);
  if(btn(x+24,y+280,520,42,"Готово",2))exit=true;
 }else{
  label(x+24,y+104,"Проверьте свободное место и права на запись.",16);
  label(x+24,y+150,"При нехватке видеопамяти уменьшите разрешение.",15,muted);
  label(x+24,y+206,"Повтор доступен без нового расчёта.",15,orange);
 }
 if(exit)closeVideo();
 renderer.overlay();input.reset();
}
