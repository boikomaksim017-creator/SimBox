#pragma once
static int projectileSmoke(){
 auto& s=app.scene;auto& cam=app.cam;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](Point p){app.mouseX=p.x;app.mouseY=p.y;input.click=true;frame();};
 auto seek=[&](float t){click({30+t*(W-60),Ht-28});};
 auto view=[&](V at,float yaw,float tilt,float distance){
  cam.yaw=yaw;cam.tilt=tilt;cam.basis();cam.p=at-cam.d*distance;frame();
 };
 auto ball=[&](int k){return app.sim.flights[k].sample(app.t,app.sim.opt);};
 auto matches=[](Q a,Q b){return a.x==b.x&&a.y==b.y&&a.z==b.z;};
 auto select=[&](int k){click(cam.project(ball(k).p,W,Ht));frame();};
 for(int nodes=0;nodes<=1;nodes++){
  app.options.defaults();app.load(0);s.make(3);
  if(nodes)s.dims.edge=blockSide*1.25f;
  app.options.nodes=nodes;app.options.duration=1;app.options.quality=0;
  app.fault=nullptr;app.wires=false;
  // A brick panel with two concrete posts. Initially the only visible
  // sphere is event 1, so the batch index is not the event index.
  for(int x=-5;x<=5;x++)for(int y=0;y<7;y++){
   bool post=x==-5||x==5;
   s.add(x,y,0);s.set(s.n-1,palette[post||!y||y==6?0:1].paint);
   if(post)s.add(x,y,1);
  }
  s.count=2;
  s.events[0]={{1.5f,3,4.2f},{0,0,-1},0,0,.68f,0,9,1,.75f,3};
  s.events[1]={{0,2.25f,6.1f},{0,0,-1},0,0,.1f,0,18,1,1.15f,4};
  app.edit();key(32);while(app.mode==BAKE)app.work();
  if(app.mode!=PLAYBACK||!app.sim.flights[0].count||app.sim.flights[1].first<0)return 701;
  app.playing=false;app.t=.25;
  V center=ball(1).p;
  view(center,0,0,6);select(1);
  if(app.selectedShot!=1||app.selected>=0||!app.renderer.balls[0].select)return 702;
  // Looking from the other side of the panel must select the nearer
  // brick. No projectile click should pass through the wall.
  view(center,3.14159265f,0,10);select(1);
  if(app.selectedShot>=0||app.selected<0||app.renderer.balls[0].select)return 703;
  view({.55f,1.8f,1.05f},-.87f,-.25f,10.15f);select(1);
  if(app.selectedShot!=1||app.selected>=0)return 704;
  if(!nodes)shot("projectile-inspector");
  click({W-100,322});if(app.selectedShot!=1)return 705;
  seek(.3f);
  if(app.selectedShot!=1||ab(float(app.t-.3))>.0001f||
     len(app.renderer.balls[0].pose.p-ball(1).p)>.0001f)return 706;
  float speed=len(ball(1).v)*s.dims.unit();
  double energy=.5*s.events[1].massKg()*speed*speed;
  Probe stats=app.shotProbe(1,app.t);
  if(ab(float(stats.joules/energy-1))>.0001f||stats.pascals!=0)return 719;
  if(!nodes){
   key('H');
   auto& h=app.heat;
   if(!h.active||h.metric!=HeatMap::SPEED)return 707;
   if(!matches(app.renderer.balls[0].tint,h.shotColors[1])||
      h.shotValues[0]!=HeatMap::missing)return 720;
   if(ab(float(h.shotValues[1]-speed))>.001f||!app.renderer.balls[0].select)return 708;
   click({261,144});
   if(h.metric!=HeatMap::ENERGY||ab(float(h.shotValues[1]/energy-1))>.0001f)return 709;
   click({261,144});if(h.metric!=HeatMap::PRESSURE||h.shotValues[1]!=0)return 710;
   auto& flight=app.sim.flights[1];
   app.t=flight.keys[flight.first].time+.0001;frame();
   if(!(h.shotValues[1]>0)||app.selectedShot!=1||
      ab(float(h.shotValues[1]/app.shotProbe(1,app.t).pascals-1))>.0001f)return 711;
   auto pressureRange=h.scale;
   seek(.3f);if(h.shotValues[1]!=0||h.scale.hi!=pressureRange.hi)return 712;
   click({210,268});if(!h.perFrame||h.scale.hi>=pressureRange.hi)return 725;
   click({90,268});if(h.perFrame||h.scale.hi!=pressureRange.hi)return 726;
   click({143,144});click({214,185});click({143,322});
   if(h.menu||h.metric!=HeatMap::DENSITY||app.selectedShot!=1||
      ab(float(h.shotValues[1]-s.events[1].density()))>.01f)return 727;
   key('H');if(h.active||app.selectedShot!=1||app.renderer.balls[0].tint.w>1)return 713;
  }
  seek(.76f);view(ball(0).p,0,0,6);select(0);
  if(app.selectedShot!=0||app.selected>=0||!app.renderer.balls[0].select||app.renderer.balls[1].select)return 714;
  seek(.02f);
  if(app.selectedShot>=0)return 715;
  view({.55f,1.8f,1.05f},-.87f,-.25f,10.15f);
  seek(.55f);
  if(!nodes){
   app.heat.metric=HeatMap::SPEED;key('H');
   if(!app.heat.active)return 716;
   shot("heat-speed");
   int moving=0;
   for(int i=1;i<s.n;i++)if(app.heat.bodyValues[i]>app.heat.bodyValues[moving])moving=i;
   if(app.heat.bodyValues[moving]<=0||
      !matches(app.renderer.all[moving].tint,app.heat.bodyColors[moving]))return 721;
   Q color=app.heat.bodyColors[moving];
   seek(.25f);if(matches(app.heat.bodyColors[moving],color))return 722;
   seek(.55f);if(!matches(app.heat.bodyColors[moving],color))return 723;
   key('H');
  }
  seek(.25f);select(1);
  if(app.selectedShot!=1)return 724;
  click({340,166});if(app.selectedShot>=0||app.selected>=0)return 717;
  select(1);key(27);if(app.mode!=EDIT||app.selectedShot>=0)return 718;
 }
 puts("Projectile inspector: nearest hit, event indexing, delay, rewind, timeline, heat and both solvers PASS");
 return 0;
}
