// Part of Application. A projectile keeps its event index, even when
// earlier events were charges or have not launched yet.
 int selectedShot;
 bool visibleShot(int index,double time)const{
  return index>=0&&index<scene.count&&scene.events[index].projectile&&
   sim.flights[index].count&&time>=scene.events[index].delay;
 }
 Probe shotProbe(int index,double time,FlightPoint* point=nullptr)const{
  if(!visibleShot(index,time))return {};
  const Event& e=scene.events[index];
  const Flight& flight=sim.flights[index];
  FlightPoint sample=flight.sample(time,sim.opt);
  if(point)*point=sample;
  float mass=e.massKg(),speed=len(sample.v)*scene.dims.unit();
  return {.5f*mass*speed*speed,flight.pressure(time,sim.opt,2*e.ballRadius(),mass)};
 }
 bool overReplayPanels()const{
  if(hidden)return false;
  if(meter.info&&selected>=0&&!showMass&&hover(18,164,286,186))return true;
  if(heatHover()||hover(18,76,268,showMass?275:34))return true;
  if(options.adaptive()&&(showEnergy||showTrace)&&hover(W-310,76,310,484))return true;
  float bottom=selectedShot>=0?508:selected<0?(options.nodes?282:245):(options.nodes?508:segmented?440:400);
  return input.x>W-310&&input.y<bottom+(options.fine()?100:0);
 }
 // The ruler, the floating data card and a click must agree on which
 // surface the player sees. Depth and hit tests use solver coordinates.
 int pickSurface(V ray,float& depth,int& shot){
  bool replay=mode==PLAYBACK,studio=mode==EDIT&&building;
  int id=replay&&options.nodes?pickNodes(recorded,scene.n,cam.p,ray,options.fine()?&sim.lattice.debris:nullptr,&depth):
   pick(poses,scene.n,cam.p,ray,&scene,&depth,studio&&map.slice?map.level:-1,!studio&&!options.detail.grid,
        replay&&options.slabChips()?&sim.lattice.debris:nullptr,t);
  shot=-1;
  if(!studio)for(int k=0;k<scene.count;k++){
   if(!scene.events[k].projectile||(replay&&!visibleShot(k,t)))continue;
   Event e=scene.inWorld(scene.events[k]);
   V center=replay?sim.flights[k].sample(t,sim.opt).p:launch(e).p;
   float hit=sphereEntry(cam.p-center,ray,e.ballRadius());
   if(hit<depth){depth=hit;shot=k;id=-1;}
  }
  if(ray.y<-.00001f){
   float h=studio&&map.level>0&&(!map.onSurface||map.slice)?map.level*pitch:0;
   float ground=(h-cam.p.y)/ray.y;
   if(ground>0&&ground<depth){depth=ground;shot=id=-1;}
  }
  return id;
 }
 void shotPanel(float x,float y){
  const Event& e=scene.events[selectedShot];
  FlightPoint p={};
  Probe stats=shotProbe(selectedShot,t,&p);
  float unit=scene.dims.unit();
  V pos=p.p*unit;
  char msg[144];
  auto row=[&](float top,const char* name){
   label(x+17,y+top,name,13,muted);
   label(x+265,y+top,msg,minv(14.f,14.f*150/maxv(1.f,width(msg,14))),white,2);
  };
  auto full=[&](float top,float size,u32 color){
   label(x+17,y+top,msg,minv(size,size*248/maxv(1.f,width(msg,size))),color);
  };
  rect(x+15,y+155,250,1,border);
  formatText(msg,"Снаряд № %d    /    %s",selectedShot+1,scene.ballTitle(e));
  full(178,16,orange);
  formatText(msg,"%.6g кг",double(e.massKg()));row(206,"Масса");
  formatText(msg,"%.5g м",double(2*e.ballRadius()));row(229,"Диаметр");
  formatText(msg,"%.6g кг/м³",double(e.density()));row(252,"Плотность");
  if(e.material||e.ball.contact){
   float friction=e.material?palette[e.material-1].paint.surface.friction:e.ball.friction;
   float bounce=e.material?palette[e.material-1].paint.surface.restitution:e.ball.restitution;
   formatText(msg,"Трение   %.3g       Отскок   %.3g",double(friction),double(bounce));
  }else formatText(msg,"Трение и отскок по свойствам цели");
  full(276,13,muted);
  rect(x+15,y+292,250,1,border);
  formatText(msg,"X  %.2f   Y  %.2f   Z  %.2f м",double(pos.x),double(pos.y),double(pos.z));full(310,14,muted);
  formatText(msg,"%.5g м/с",double(len(p.v)*unit));row(334,"Скорость");
  showProbe(x+17,y+358,248,stats,true);
  formatText(msg,"Запуск    %.3g с     /     %.5g м/с",double(e.delay),double(e.speed));full(409,13,muted);
 }
