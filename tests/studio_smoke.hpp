#pragma once
static int studioSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0){report("GL error in studio");exit(2);} };
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 app.options.defaults();app.options.duration=1;app.options.nodes=true;
 app.options.impact.enabled=1;app.options.detail.scan=0;app.options.detail.limit=256;
 app.load(0);s.make(3);app.edit();app.enterStudio();
 m.reset(s);m.normal=1;m.replace=false;m.orientation=0;m.onSurface=true;
 auto tile=[&](Cell at,int kind){
  auto ink=palette[kind].paint;ink.kg=densities[kind]*volume(0,s.dims.edge);m.put(s,at,ink);
 };
 for(int x=-7;x<=7;x++)for(int z=-3;z<=3;z++)tile({x,0,z},x==-7||x==7||z==3?6:2);
 for(int y=1;y<=6;y++){
  for(int x=-7;x<=7;x++)tile({x,y,-3},x==-7||x==7?1:y==6?2:0);
  for(int z=-2;z<=3;z++)tile({-7,y,z},y==6?2:z==3?1:0);
 }
 auto insert=[&](int id,int x,int y,int z,int turns,int w=1,int h=1){
  m.chooseObject(id);m.wide=w;m.tall=h;m.orientation=turns;
  m.preview(s,{},{x,y,z});bool ok=m.apply(s);m.cancel();return ok;
 };
 if(!insert(1,-5,2,-3,0,4,3)||!insert(3,0,1,-3,0,2,4)||!insert(2,3,2,-3,0,3,3)||
    !insert(0,-7,2,2,3,4,3)||!insert(5,-3,1,0,0)||!insert(5,-2,1,0,0)||
    !insert(6,-3,1,1,2)||!insert(6,-2,1,-1,0)||!insert(7,3,1,-2,0)||
    !insert(7,-6,1,2,0)||!insert(8,5,1,1,0)||!insert(9,-6,1,-2,0)||
    !insert(9,-6,2,-2,0)||!insert(9,-6,3,-2,0))return 233;
 app.mapChanged(true);app.changeTool(BRUSH);
 app.cam.yaw=-.48f;app.cam.tilt=-.305f;app.cam.basis();app.cam.p=V{-.32f,1.8f,0}-app.cam.d*12.6f;
 app.mouseX=40;app.mouseY=30;key('O');key('4');key('R');
 if(m.tool!=FIXTURE||m.object!=3||m.orientation!=1)return 234;
 frame();shot("interior");
 key('O');key(27);if(app.mode!=EDIT||app.building)return 235;
 s.count=1;s.events[0]={{-1.68f,1.92f,3.8f},{0,0,-1},0,0,.2f,50,100,1,.28f};
 if(!app.file.encode(s,app.options)||app.file.data.version!=10)return 236;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Interior.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 237;
 }
 app.recovery.inspect(true);app.recovery.discard();
 key(32);app.work();if(!app.sim.busy)return 238;
 while(app.sim.tick<12)if(!app.sim.step())return 239;
 if(app.sim.lattice.fractures)return 250;
 while(app.sim.tick<25)if(!app.sim.step())return 239;
 int hit=0,unhit=0;
 for(int k=0;k<s.n;k++)if(app.sim.lattice.shape[k].broken&NodeShape::rubble){
  hit+=(s.part[k]&15)==WINDOW_PANE;
  unhit+=(s.part[k]&15)==PANEL;
 }
 if(!hit||unhit)return 251;
 printf("Interior stays intact until impact, broken window cells %d, side glass intact PASS\n",hit);
 app.checkpoint();if(!app.recovery.pending)return 240;
 app.sim.fail("Ошибка записи. Проверьте место на диске");app.failedBake();
 app.clock+=200;frame();shot("checkpoint-error");
 if(app.issue!=Application::BAKE_ISSUE)return 241;
 click(983,334);if(app.issue!=Application::NO_ISSUE||!app.recovery.pending)return 242;
 app.offer=app.recovery.inspect(true);frame();shot("resume");
 key(13);if(app.mode!=BAKE||app.sim.tick!=25||!app.sim.busy)return 243;
 // Advance the autosave deadline without waiting half a minute.
 app.recovery.savedAt=seconds()-31;app.work();
 if(app.mode==BAKE&&(!app.recovery.pending||app.recovery.last.tick<=25))return 252;
 while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.recovery.pending)return 244;
 app.cam.yaw=-.48f;app.cam.tilt=-.305f;app.cam.basis();app.cam.p=V{-.32f,1.8f,0}-app.cam.d*11.4f;
 app.playing=false;app.t=.3;frame();
 auto& flight=app.sim.flights[0];
 if(flight.first<=0)return 253;
 auto& hitKey=flight.keys[flight.first];int target=hitKey.target;
 if(target<0||target>=s.n||hitKey.normalImpulse<=0)return 254;
 app.t=double(int(hitKey.time*app.options.rate)+1)/app.options.rate;frame();
 if(!(app.readings[target].pascals>0))return 255;
 app.selected=target;app.meter.info=true;
 Point aim=app.cam.project(app.poses[target].p,1440,840);
 app.mouseX=aim.x;app.mouseY=aim.y;
 frame();shot("inspector");
 app.meter.info=false;app.selected=-1;
 app.playing=false;app.t=.17;frame();key('V');shot("video-settings");
 if(app.exporting!=Application::SETUP)return 245;
 click(501,366);click(506,449);key(13);
 if(app.exporting!=Application::WRITING||app.video.width!=1280||app.video.fps!=24)return 246;
 for(int k=0;k<26&&app.exporting==Application::WRITING;k++)frame();
 if(app.exporting!=Application::DONE||app.video.frames!=24||app.t!=.17)return 247;
 printf("Interior, persisted error, resume and 1280x720 MJPEG + PCM export PASS\n");
 key(27);app.resolution=3;key('V');key(13);
 if(app.exporting!=Application::WRITING||app.video.width!=3840)return 248;
 frame();key(27);if(app.exporting!=Application::CLOSED||app.renderer.offscreen||app.video.out.f)return 249;
 key('V');click(796,283);frame();shot("alembic-settings");
 if(!app.blender||app.exporting!=Application::SETUP)return 261;
 key(13);key(27);
 if(app.exporting!=Application::CLOSED||app.t!=.17||app.alembic.out.out.f)return 262;
 key('V');click(796,283);click(850,549);
 if(app.exporting!=Application::WRITING)return 263;
 for(int k=0;k<2000&&app.exporting==Application::WRITING;k++)frame();
 if(app.exporting!=Application::DONE||app.t!=.17||app.playing||app.alembic.out.offset<4096)return 264;
 shot("alembic-done");
 printf("Interior replay, Alembic %s: %u timestamps / %llu bytes PASS\n",app.alembic.out.name,app.alembic.total,app.alembic.out.offset);
 key(27);key(27);return 0;
}
