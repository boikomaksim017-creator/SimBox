#pragma once
static void shot(const char* name){
 const int w=1440,h=840;static unsigned char pixels[w*h*3];glReadPixels(0,0,w,h,0x1907,0x1401,pixels);
 char path[100];formatText(path,"%s.ppm",name);FILE* file=fopen(path,"wb");
 if(!file){report("Cannot write screenshot");exit(1);}
 fprintf(file,"P6\n%d %d\n255\n",w,h);
 for(int i=h-1;i>=0;i--)fwrite(pixels+i*w*3,1,w*3,file);
 fclose(file);
}
#include "studio_smoke.hpp"
#include "cuboids_smoke.hpp"
#include "members_smoke.hpp"
#include "loads_smoke.hpp"
#include "joints_smoke.hpp"
#include "bending_smoke.hpp"
#include "bearing_smoke.hpp"
#include "inspect_smoke.hpp"
#include "move_smoke.hpp"
#include "precision_smoke.hpp"
#include "visible_smoke.hpp"
#include "gizmo_smoke.hpp"
#include "transform_smoke.hpp"
#include "dock_smoke.hpp"
#include "modes_smoke.hpp"
#include "projectile_smoke.hpp"
#include "fastener_smoke.hpp"
#include "extend_smoke.hpp"
#include "snap_smoke.hpp"
#include "brace_input.hpp"
#include "selected_paint_smoke.hpp"
static int smokeTest(){
 app.audio.muteDevice=true;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0){report("GL error");exit(2);} };
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto key=[&](int k){input.press[k]=true;frame();};
 frame();shot("edit");click(1259,141);frame();shot("device");
 if(app.tab!=1)return 3;
 if(!app.options.nodes){
  click(1340,179);if(!app.sim.sleepDisabled)return 803;
  click(1340,179);if(app.sim.sleepDisabled)return 804;
 }
 key(32);if(app.mode!=BAKE)return 4;app.work();frame();shot("bake");
 if(!app.options.nodes){
  int x=app.recovery.enabled?918:1177;
  click(x,798);if(!app.sim.sleepDisabled)return 801;
  click(x,798);if(app.sim.sleepDisabled)return 802;
 }
 key(27);if(app.mode!=EDIT||app.sim.busy)return 5;
 // Exercise the real asynchronous desktop path as well as deterministic
 // stepping below. Rotate through the immutable preview and pause to disk.
 app.recovery.testing=true;app.recovery.enabled=true;
 bool oldDisk=app.options.disk;app.options.disk=true;
 key(32);double deadline=seconds()+30;
 do{app.pumpBake();}while(!app.started&&app.mode==BAKE&&seconds()<deadline);
 if(!app.job.live||!app.started)return 805;
 float oldYaw=app.cam.yaw;input.right=true;input.dx=40;frame();input.right=false;
 if(app.cam.yaw==oldYaw)return 806;
 app.cam.yaw=oldYaw;app.cam.basis();
 click(1320,798);
 while(app.mode==BAKE&&seconds()<deadline)app.pumpBake();
 if(app.mode!=EDIT||app.sim.busy||!app.recovery.pending)return 807;
 app.recovery.discard();app.recovery={};app.options.disk=oldDisk;
 key(32);int budget=10000;
 while(app.mode==BAKE&&--budget)app.work();
 if(app.mode!=PLAYBACK)return 6;
 key(32);if(app.playing)return 7;
 click(168,804);frame();
 int candidate=-1;
 for(int i=0;i<app.scene.n;i++){
  V p=app.poses[i].p;Point xy=app.cam.project(p,W,Ht);
  if(p.y>8 && p.y<13.0f && len(p-app.scene.home[i])>1.3f && xy.x>505 && xy.x<905 && xy.y>108 && xy.y<430){
   if(candidate==-1||p.z>app.poses[candidate].p.z)candidate=i;
  }
 }
 if(candidate<0)return 21;
 Point point=app.cam.project(app.poses[candidate].p,W,Ht);click(int(point.x),int(point.y));frame();
 if(app.selected<0)return 22;
 shot("replay");
 if(app.t<.98||app.t>1.02)return 8;
 double pause=app.t;input.key['D']=true;float old=app.cam.p.x;frame();input.key['D']=false;
 if(app.t!=pause||old==app.cam.p.x)return 9;
 key(37);if(app.t>=pause)return 10;
 key(39);if(ab(float(app.t-pause))>.01f)return 11;
 click(1411,804);if(app.t!=10)return 12;key(39);if(app.t!=10)return 13;
 key(27);key('F');key('2');click(650,325);frame();shot("events");if(app.scene.count!=2)return 14;
 key('3');click(670,420);if(app.scene.count!=3)return 15;
 click(103,147);frame();shot("wall");if(app.scene.n!=500)return 16;
 click(100,211);frame();shot("tower");if(app.scene.n!=1500)return 17;
 key(9);if(!app.hidden)return 18;key(9);
 click(1259,141);click(1380,417);if(!app.options.disk)return 23;
 click(1392,292);key('2');key(13);if(app.threads>1&&app.options.threads!=2)return 24;
 click(710,803);if(app.mode!=BAKE||!app.measure)return 25;
 while(app.mode==BAKE)app.work();
 if(app.mode!=EDIT||app.sim.estimate<=0)return 26;
 click(1316,790);if(app.mode!=BAKE)return 27;
 while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.sim.cache.ram)return 28;
 key(27);if(app.sim.cache.file.f)return 29;
 app.options.defaults();app.options.duration=4;app.load(2);app.scene.count=0;
 const float piers[]={-4.2f,4.2f,13.5f};
 for(float x:piers)app.scene.events[app.scene.count++]={{x,1.5f,1.5f},{},36.f,4.7f,.25f,0,0,0};
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 30;
 app.playing=false;
 app.t=.20;frame();shot("bridge-before");
 app.t=.97;frame();shot("bridge-fall");
 app.t=3.82;frame();shot("bridge-after");
 key(27);app.load(1);app.options.duration=8;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 31;
 app.playing=false;
 app.t=.5;key('M');if(!app.showMass)return 32;
 shot("tower-start");
 auto original=app.sim.cache.massAt(app.t,app.options.rate);
 if(original.kg!=72000||original.bearing||len(original.center-V{0,9,0})>.001f)return 33;
 // The remaining foundation can fail as soon as the first faces rupture.
 app.t=2.90;
 for(int k=174;k>=40;k--){
  auto f=app.sim.cache.massFrames[k];
  if(f.bearing&&f.kg>40000){app.t=k/60.;break;}
 }
 frame();shot("tower-tilt");
 auto moving=app.sim.cache.massAt(app.t,app.options.rate);
 if(!moving.bearing||moving.kg>=original.kg||moving.kg<40000)return 34;
 app.t=7.17;frame();shot("tower-after");
 app.t=.5;frame();
 if(app.sim.cache.massAt(app.t,app.options.rate).kg!=original.kg)return 35;
 key('M');if(app.showMass)return 36;
 key(27);key('B');if(!app.building)return 40;
 click(400,29);frame();
 if(app.scene.preset!=3||app.scene.n<2000||app.scene.n>MAX_N)return 41;
 int building=app.scene.n;
 shot("map-editor");
 click(295,29);frame();
 if(app.scene.n!=0)return 42;
 key('Z');if(app.scene.n!=building)return 43;
 key('Y');if(app.scene.n!=0)return 44;
 click(1200,221);
 if(app.map.brush.surface.kind!=annealed)return 910;
 click(1357,221);
 if(app.map.brush.surface.kind!=tempered)return 911;
 click(1357,179); // steel
 if(app.map.brush.surface.kind!=3)return 45;
 click(1350,385);key('0');key(190);key('2');key('8');key(13);
 if(ab(app.map.brush.surface.bond-.28f)>.0001f||app.map.tool!=BRUSH)return 58;
 auto dragMap=[&](int x,int y,int x1,int y1){
  input.hold=true;click(x,y);app.mouseX=x1;app.mouseY=y1;frame();input.hold=false;frame();
 };
 dragMap(590,416,780,416);
 if(app.scene.n<3||app.scene.surface[0].kind!=3||ab(app.scene.surface[0].bond-.28f)>.0001f)return 46;
 key('Z');if(app.scene.n)return 47;
 key('Y');if(!app.scene.n)return 48;
 key('9');dragMap(510,345,860,500);
 if(!app.map.selectionCount(app.scene))return 49;
 input.key[17]=true;key('C');input.key[17]=false;
 if(app.map.tool!=STAMP||!app.map.copied)return 50;
 key('R');if(app.map.turns!=1)return 51;
 click(397,28);frame();
 key('9');app.map.select({-14,0,4},{-7,18,8});frame();shot("map-selection");
 key('1');app.map.radius=2;app.mouseX=691;app.mouseY=368;frame();shot("map-brush");
 app.requestClose();frame();if(!app.closing||app.quit)return 61;
 key(27);if(app.closing||app.quit||!app.building)return 62;
 app.map.slot=23;
 app.file.quick(app.map.slot);
 if(app.file.exists())return 59;
 app.fileCommand(true,true);if(app.map.dirty)return 52;
 click(295,29);if(app.scene.n!=0)return 53;
 app.fileCommand(false,true);frame();if(app.scene.n!=building)return 54;
 remove("SimBox-Map-23.sbx");
 app.options.duration=1;key(32);
 while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 55;
 printf("Map pavilion at rest: %d moving of %d\n",app.sim.moving,app.scene.n);
 fflush(stdout);if(app.sim.moving)return 60;
 printf("Map studio: %d blocks, drag, undo, selection, stamp, save, open, bake PASS\n",building);
 key(27);if(!app.building)return 56;
 key(27);if(app.mode!=EDIT||app.building)return 57;
 // Shallow angle to a floor. A ray through the centre of the adjacent
 // cell would intersect Z=8, but the actual contact with the floor is Z=5.
 key('B');app.scene.make(3);
 for(int i=0;i<771;i++)app.scene.add(float(i%28-9),4,float(i/28-10));
 app.map.reset(app.scene);app.map.onSurface=true;app.map.radius=0;app.map.height=1;
 app.map.brush=palette[2].paint;app.changeTool(BRUSH);
 app.cam.p={3.f,3.6f,6.6f};app.cam.yaw=0;app.cam.tilt=-.16514868f;app.cam.basis();
 app.mouseX=687;app.mouseY=420;frame();
 if(app.map.amount!=1||!equal(app.map.plan[0],{5,5,5}))return 63;
 input.hold=true;click(687,420);frame();frame();
 input.hold=false;frame();
 printf("Brush at shallow angle: 771 -> %d, target=5/5/5\n",app.scene.n);fflush(stdout);
 if(app.scene.n!=772||app.map.at({5,5,5})<0||app.map.at({5,5,6})>=0)return 64;
 key('Z');if(app.scene.n!=771)return 65;
 input.hold=true;click(687,420);app.mouseX+=2;app.mouseY+=2;frame();input.hold=false;frame();
 if(app.scene.n!=772)return 66;
 key('Z');input.hold=true;click(687,420);app.mouseX+=160;frame();input.hold=false;frame();
 if(app.scene.n<773)return 67;
 for(int k=771;k<app.scene.n;k++)if(gridCell(app.scene.home[k],0).z!=5)return 68;
 key('Z');if(app.scene.n!=771)return 69;
 app.scene.make(3);app.map.reset(app.scene);app.map.normal=1;
 app.map.tool=FRAME;app.map.preview(app.scene,{-6,0,-5},{6,0,5});
 if(!app.map.apply(app.scene))return 70;
 app.map.cancel();app.mapFocus(true);app.cam.p=V{0,.3f,0}-app.cam.d*12.f;
 click(120,340); // fill tool
 if(app.map.tool!=FILL)return 71;
 click(191,532);click(1178,140);
 key('1');click(540,93);if(!app.map.onSurface)return 76;
 key('7');click(540,93);if(app.map.onSurface)return 77;
 app.mouseX=687;app.mouseY=420;frame();
 if(app.map.fillMode!=EMPTY_FILL||app.map.amount!=99)return 72;
 shot("fill-preview");click(687,420);
 if(app.scene.n!=143)return 73;
 key('Z');if(app.scene.n!=44)return 74;
 key(27);app.load(1);
 // Round-trip the packaged examples before simulating them. Only
 // the packaging job writes files, and it never overwrites existing maps.
 auto example=[](const char* name,float power,bool recoil=false){
  app.scene.events[0]={{1.8f,12.15f,2.7f},{},power,5.35f,.25f,0,0,0};
  if(recoil)app.scene.events[0]={{2.4f,11.1f,2.7f},{},power,4.7f,.65f,0,0,0};
  app.options.defaults();
  if(!app.file.encode(app.scene,app.options))return false;
  if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
   int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
   if(app.file.exists()||!app.file.write()||!app.file.read())return false;
  }
  app.file.unpack(app.scene,app.options);
  return app.scene.n==1500&&app.scene.count==1&&app.scene.events[0].power==power;
 };
 if(!example("Tower-Sway.sbx",1.6f))return 78;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.sim.moving)return 79;
 float maxTilt=0;int frameIndex=0;
 for(int k=0;k<app.sim.cache.frames;k++){
  float tilt=app.sim.cache.massFrames[k].angle;
  if(tilt>maxTilt){maxTilt=tilt;frameIndex=k;}
 }
 printf("Flex sample: peak %.4f deg at frame %d, final %.4f deg\n",maxTilt*57.29578,frameIndex,app.sim.cache.massAt(10,60).angle*57.29578);fflush(stdout);
 if(maxTilt<.0005f||app.sim.cache.massAt(10,60).angle>.5f*maxTilt)return 80;
 app.playing=false;app.showMass=true;app.t=frameIndex/60.;frame();shot("flex-sway");
 key(27);app.load(1);
 if(!example("Tower-Side.sbx",23.f))return 81;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 75;
 app.playing=false;app.showMass=true;
 app.t=.55;frame();shot("flex-impact");
 app.t=3.45;frame();shot("flex-tilt");
 app.t=10;frame();shot("flex-end");
 if(app.poses[app.scene.n-1].p.y>12.f)return 82;
 // Start at the editor pose with the same time base as the reported shot.
 key(27);app.load(1);
 if(!example("Tower-Recoil.sbx",20.f,true))return 83;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 84;
 app.playing=false;app.showMass=true;app.speedIndex=3;
 app.cam.yaw=.44f;app.cam.tilt=-.18f;app.cam.basis();
 app.cam.p=V{0,10.7f,0}-app.cam.d*15.f;
 const double times[]={1.02,1.44,1.80};
 const char* shots[]={"recoil-start","recoil-load","recoil-return"};
 for(int i=0;i<3;i++){
  app.t=times[i];frame();shot(shots[i]);
  if(app.mode!=PLAYBACK||app.scene.n!=1500)return 85;
  int i0=int(app.t*60);
  V a=app.sim.cache.at(i0)[1450].p,b=app.sim.cache.at(i0+1)[1450].p;
  V expected=a+(b-a)*float(app.t*60-i0);
  if(len(app.poses[1450].p-expected)>1.e-5f)return 86;
 }
 key(27);app.load(0);app.options.duration=3;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.scene.n!=500||app.sim.structure.count!=1180)return 87;
 app.playing=false;app.showMass=true;app.speedIndex=3;
 app.cam.yaw=.38f;app.cam.tilt=-.22f;app.cam.basis();
 app.cam.p=V{0,3.55f,0}-app.cam.d*21.f;
 app.t=1.6;frame();shot("wall-contact");
 if(getenv("SIMBOX_CAPTURE_WALL")){
  // One original 60 Hz sample per 30 fps movie frame. Use a fixed
  // camera, no filtering, and highlight 0.5x in the timeline.
  for(int k=0;k<150;k++){
   char name[64];formatText(name,"wall-%03d",k);
   app.t=(30+k)/60.;frame();shot(name);
  }
 }
 // Click-to-edit must preserve repeated/order-sensitive keys and never
 // route numeric input into the event tools. Exercise both decimal keys.
 key(27);app.load(0);app.options.defaults();
 auto enter=[&](const char* str){
  for(;*str;str++){int c=*str==','?188:*str=='.'?190:int(*str);input.set(c,true);input.set(c,false);}
  frame();
 };
 click(1240,188);click(1355,249);frame();
 if(!app.options.nodes||app.options.quality!=2)return 90;
 click(1356,309);enter("32");key(27);if(app.options.duration!=10)return 91;
 click(1356,309);enter("2");key(13);
 click(1356,342);enter("120");key(13);
 click(1356,372);enter("600");key(13);
 if(app.options.duration!=2||app.options.hz!=120||app.options.rate!=120||app.tool!=0)return 92;
 click(1356,470);enter("3,71");shot("numeric-input");key(13);
 if(ab(app.options.gravity-3.71f)>.0001f)return 93;
 click(1259,141);click(1392,292);enter("1");key(13);
 if(app.options.threads!=1)return 94;
 click(1357,141);click(1352,322);enter("4.25");key(13);
 if(ab(app.scene.events[0].radius-4.25f)>.0001f)return 95;
 click(1137,141);click(1150,248);click(1150,185);
 if(app.options.nodes||app.options.quality!=0)return 96;
 printf("Input: model, precision, Enter, Esc, comma, period, events, threads, rate cap PASS\n");
 app.options.defaults();click(1250,188);click(1356,310);enter("3");key(13);
 app.scene.make(3);
 for(int i=0;i<8;i++){app.scene.add(i*2-7,8,0);app.scene.set(i,palette[i].paint);}
 app.cam.yaw=.12f;app.cam.tilt=-.16f;app.cam.basis();
 app.cam.p=V{0,2.7f,0}-app.cam.d*12.f;frame();shot("nodes-settings");
 if(!app.file.encode(app.scene,app.options))return 97;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Node-Drop.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 98;
 }
 app.file.unpack(app.scene,app.options);
 if(!app.options.nodes||app.options.duration!=3)return 99;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 100;
 app.cam.p=V{0,2.65f,0}-app.cam.d*9.5f;
 app.playing=false;app.showMass=false;app.t=.85;app.speedIndex=3;frame();
 Point rubber=app.cam.project(app.poses[5].p,W,Ht);
 click(int(rubber.x),int(rubber.y));key('N');
 if(app.selected!=5||!app.wires)return 101;
 app.t=1.42;frame();shot("nodes-drop");
 if(!(app.recorded[4].broken&NodeShape::rubble)||app.poses[5].p.y<1.6f)return 102;
 app.t=.1;frame();if(app.recorded[4].broken)return 103;
 if(getenv("SIMBOX_CAPTURE_NODES")){
  for(int k=0;k<150;k++){
   char name[64];formatText(name,"nodes-%03d",k);
   app.t=(15+k)/60.;frame();shot(name);
  }
 }
 printf("Nodes: 8 materials, mesh selection, beams, deformation and rewind PASS\n");
 key(27);app.load(2);app.options.defaults();
 click(1214,139);frame();
 if(app.tab!=3)return 104;
 click(1230,227);frame();
 if(!app.options.nodes||app.options.quality!=1)return 105;
 click(1320,217);enter("3");key(13);
 click(1330,247);enter("7,5");key(13);
 click(1330,280);enter("4096");key(13);
 click(1374,490);frame();
 auto& detail=app.options.detail;
 if(detail.depth!=3||detail.minCM!=7.5f||detail.limit!=4096||detail.grid||!app.options.survey())return 106;
 click(1137,141);click(1132,253);click(1355,310);enter("3");key(13);
 if(app.options.quality!=0||detail.levels()!=3||!detail.scan)return 107;
 click(1254,250);click(1215,141);frame();shot("fracture-settings");
 if(!app.file.encode(app.scene,app.options))return 108;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Bridge-Fracture.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 109;
 }
 key(32);app.work();frame();shot("fracture-scan");
 if(!app.sim.scanning||app.sim.cache.frames)return 110;
 key(27);if(app.mode!=EDIT||app.sim.busy)return 111;
 key(32);app.work();
 while(app.mode==BAKE&&app.sim.scanning)app.work();
 if(app.mode!=BAKE||app.sim.lattice.debris.hot==0)return 112;
 frame();shot("fracture-final");
 while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 113;
 auto& d=app.sim.lattice.debris;
 app.playing=false;app.speedIndex=3;app.showMass=false;
 app.cam.yaw=.29f;app.cam.tilt=-.21f;app.cam.basis();
 app.cam.p=V{0,6.1f,0}-app.cam.d*27.f;
 app.t=.55;frame();shot("fracture-before");
 if(d.track.visible||app.sim.cache.massAt(app.t,app.options.rate).struts)return 114;
 app.t=1.02;frame();shot("fracture-impact");
 int saved=d.track.visible;if(!saved||!d.log.count)return 115;
 app.t=2.8;frame();shot("fracture-after");
 app.t=.1;frame();if(d.track.visible)return 116;
 app.t=1.02;frame();if(d.track.visible!=saved)return 117;
 printf("Bridge: %d hot, %d refined, %d at 1.02 s, %d final, %d secondary splits, %d chips, L%d, %d cues, %.1f MiB extra, %.2f sec PASS\n",
  d.hot,d.refined,saved,d.live,d.secondary,d.chips,d.deepest,d.log.count,d.track.bytes/1048576.,app.sim.elapsed);
 fflush(stdout);
 if(getenv("SIMBOX_CAPTURE_FRACTURE")){
#ifndef _WIN32
  if(getenv("SDL_AUDIODRIVER")){
   app.audio.muteDevice=false;
   app.audio.tick(d.log,.7,.5f,app.cam.p,app.cam.r);
   if(!app.audio.active)return 121;
   app.audio.tick(d.log,1.3,.01f,app.cam.p,app.cam.r);
   app.audio.pause();if(app.audio.active)return 122;
   app.audio.muteDevice=true;printf("Audio queue, speed change and pause PASS\n");
  }
#endif
 }
 // Exercise manual input and actual placement before baking a shot.
 key(27);app.load(0);app.options.defaults();app.scene.count=0;
 app.options.duration=2;app.options.nodes=true;
 detail.depth=4;detail.minCM=3.75f;detail.grid=0;
 app.cam.yaw=app.cam.tilt=0;app.cam.basis();app.cam.p={0,3,16.8f};
 key('3');click(1350,364);enter("0,56");key(13);
 click(1350,280);enter("62");key(13);click(1350,322);enter("130");key(13);
 click(1350,406);enter("0.4");key(13);
 click(709,420);frame();shot("projectile-settings");
 auto& shotEvent=app.scene.events[0];
 if(app.scene.count!=1||!shotEvent.projectile||shotEvent.diameter!=.56f||
    shotEvent.speed!=130||shotEvent.mass!=62||ab(shotEvent.p.z-14.f)>.001f)return 123;
 click(1350,364);enter("0.62");key(13);if(shotEvent.diameter!=.62f)return 124;
 click(1350,364);enter("0.56");key(13);
 if(!app.file.encode(app.scene,app.options))return 125;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Projectile-Wall.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 126;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 127;
 auto& flight=app.sim.flights[0];
 if(flight.first<=0||!d.live||d.live>=detail.limit)return 128;
 double impactTime=flight.keys[flight.first].time;
 key('J');frame();shot("projectile-flight");
 if(app.playing||app.speedIndex!=1||app.t>=impactTime||app.t<shotEvent.delay)return 129;
 auto pointOnScreen=app.cam.project(flight.sample(app.t,app.options).p,W,Ht);
 if(pointOnScreen.x<0||pointOnScreen.x>W||pointOnScreen.y<0||pointOnScreen.y>Ht)return 130;
 app.t=impactTime+.085;frame();shot("projectile-impact");
 if(!d.track.visible||!app.renderer.rimCount)return 131;
 click(308,740);if(app.t>=impactTime||d.track.visible||app.renderer.rimCount)return 132;
 printf("Projectile: diameter %.2f m, impact %.6f s, %d fragments of %d, L%d, jump and rewind PASS\n",
  double(shotEvent.diameter),impactTime,d.live,detail.limit,d.deepest);
 auto exitView=[&](){
  app.cam.yaw=2.40f;app.cam.tilt=-.13f;app.cam.basis();
  app.cam.p=V{0,2.60f,-1.7f}-app.cam.d*8.f;
 };
 exitView();app.t=impactTime+.09;frame();shot("projectile-exit");
 // Reproduce the reported 50 kg, 200 m/s shot with fine detail disabled.
 // Compare two diameters at different points on the same stepped wall.
 key(27);app.load(0);app.scene.make(3);app.options.defaults();
 app.options.nodes=true;app.options.duration=5;detail.depth=0;detail.fatigue=0;
 for(int x=-12;x<=12;x++){
  for(int z=-3;z<=2;z++)for(int y=0;y<20;y++)app.scene.add(x,y,z);
  for(int step=0;step<4;step++)for(int y=0;y<5-step;y++)app.scene.add(x,y,-4-step);
 }
 app.scene.events[0]={{-3,7.5f,24},{0,0,-1},0,0,.65f,50,200,1,2.f};
 app.scene.events[1]={{3,7.5f,24},{0,0,-1},0,0,1.65f,50,200,1,.20f};
 app.scene.count=2;app.edit();
 if(app.scene.n!=3350||!app.file.encode(app.scene,app.options))return 135;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Impact-50kg.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 136;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.options.fine()||d.live||app.sim.lattice.fractures<56)return 137;
 double hits[2]={};
 for(int i=0;i<2;i++){
  auto& path=app.sim.flights[i];if(path.first<1)return 138;
  hits[i]=path.keys[path.first].time;
  int target=((i?17:7)*134)+5*20+12;
  double release=app.sim.cache.release[target].time;
  if(release<hits[i]||release>hits[i]+.006)return 139;
  key('J');if(app.focusFlight!=i||app.recorded[target].broken||app.t>=hits[i])return 140;
  shot(i?"small-before":"large-before");
  app.t=hits[i]+.010;frame();shot(i?"small-contact":"large-contact");
  int lost=0;
  for(u32 bits=app.recorded[target].broken&(NodeShape::rubble-1);bits;bits&=bits-1)lost++;
  if(!(app.recorded[target].broken&NodeShape::rubble)||lost!=28)return 141;
  app.t=hits[i]+.34;frame();shot(i?"small-after":"large-after");
  app.t=hits[i]-.0001;frame();if(app.recorded[target].broken)return 142;
  printf("Impact 3350 L0: diameter %.2f m, contact %.6f, release %.6f, links lost in target %d PASS\n",
    double(app.scene.events[i].diameter),hits[i],release,lost);
 }
 if(getenv("SIMBOX_CAPTURE_FRACTURE")){
  FILE* pcm=fopen("fracture.pcm","wb");if(!pcm)return 118;
  app.hidden=true;
  for(int k=0;k<240;k++){
   char name[64];formatText(name,"fracture-%03d",k);
   if(k%120==0)app.jumpToShot();
   float speed=.10f;
   app.t=hits[k/120]-.030+(k%120)*speed/30.;frame();shot(name);
   for(int a=0;a<800;a+=400){
    short samples[800];ImpactAudio::mix(samples,400,d.log,app.t+a*speed/24000.,speed,app.cam.p,app.cam.r);
    if(fwrite(samples,2,800,pcm)!=800)return 119;
   }
  }
  if(fclose(pcm))return 120;
 }
 // A glancing view of the shaded face at the end of the bake. Centre
 // the broad impact on a four-way joint and inspect it with K at L0.
 key(27);app.edit();app.scene.count=1;
 app.scene.events[0]={{.3f,7.26f,-24},{0,0,1},0,0,.65f,50,200,1,2.f};
 if(!app.file.encode(app.scene,app.options))return 154;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Crater-50kg.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 155;
 }
 app.file.unpack(app.scene,app.options);
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.options.fine()||app.sim.flights[0].first<0)return 156;
 app.playing=false;app.t=5.;key('K');
 if(app.t!=5.||app.playing||!app.renderer.rimCount||app.renderer.wedges<8)return 157;
 V target=app.sim.flights[0].contact;
 if(len(target-V{.3f,7.2f,-2.1f})>.08f||dot(unit(target-app.cam.p),app.cam.d)<.999f)return 158;
 shot("crater-playback");app.hidden=true;frame();shot("crater-close");
 int visible=app.renderer.wedges;
 app.t=.5;frame();if(app.renderer.wedges||app.renderer.rimCount)return 159;
 app.t=5.;frame();if(app.renderer.wedges!=visible)return 160;
 printf("Crater L0: %d blocks, %d broken links, %d wedges, %d torn meshes, K focus and rewind PASS\n",
  app.scene.n,app.sim.lattice.fractures,visible,app.renderer.rimCount);
 // A thick 3350-block wall under a broad radial impulse exercises a
 // different failure mode from the isolated shot. Keep the seams visible.
 if(getenv("SIMBOX_CAPTURE_FRACTURE")){
  key(27);app.load(0);app.scene.make(3);
  for(int x=-12;x<=12;x++)for(int y=0;y<26;y++)for(int z=-2;z<=2;z++)app.scene.add(x,y,z);
  for(int x=-12;x<=12;x++)for(int z=-2;z<=1;z++)app.scene.add(x,26,z);
  app.scene.events[0]={{0,7.5f,1.5f},{},23,5.1f,.65f,0,0,0};app.scene.count=1;
  app.edit();app.options.duration=3;detail=Detail::standard();detail.depth=4;detail.minCM=3.75f;detail.grid=1;
  key(32);while(app.mode==BAKE)app.work();
  if(app.mode!=PLAYBACK||app.scene.n!=3350||!d.live||d.live>detail.limit)return 133;
  app.cam.yaw=.29f;app.cam.tilt=-.18f;app.cam.basis();
  app.cam.p=V{0,7.4f,0}-app.cam.d*24.f;
  app.playing=false;app.t=.85;frame();shot("wall-detail-impact");
  app.t=2.38;frame();shot("wall-detail-after");
  int sites=0,maxLeavesUsed=0;
  for(int i=0;i<app.scene.n;i++){
   sites+=d.cells[i].retired;
   maxLeavesUsed=maxv(maxLeavesUsed,d.cells[i].leaves);
  }
  printf("Thick wall: %d blocks, %d fragmented, %d shards, max %d from one block, L%d PASS\n",
   app.scene.n,sites,d.live,maxLeavesUsed,d.deepest);
  if(sites<2||maxLeavesUsed>detail.limit/2)return 134;
 }
 // A weaker row in a solid wall lets a joint unzip from the right.
 // Playback uses the recorded pin times, including after a backward seek.
 key(27);app.load(0);app.scene.make(3);app.options.defaults();
 app.options.nodes=true;app.options.duration=2;detail.scan=0;detail.dust=0;detail.grid=0;
 for(int x=-7;x<=7;x++)for(int y=0;y<12;y++)for(int z=-1;z<=1;z++){
  app.scene.add(x,y,z);
  if(y==5)app.scene.surface[app.scene.n-1].bond=.45f;
 }
 app.scene.events[0]={{2.4f,3.55f,.45f},{},22,3.6f,.45f,0,0,0};app.scene.count=1;
 app.edit();
 if(app.scene.n!=540||!app.file.encode(app.scene,app.options))return 143;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Crack-Wall.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 144;
 }
 app.file.unpack(app.scene,app.options);
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||!d.live)return 145;
 app.cam.yaw=-.35f;app.cam.tilt=-.14f;app.cam.basis();
 app.cam.p=V{-1.35f,3.65f,.9f}-app.cam.d*4.7f;
 app.playing=false;app.hidden=true;
 auto fingerprint=[](){
  static byte pixels[640*256*3];
  glReadPixels(320,270,640,256,0x1907,0x1401,pixels);
  u32 hash=0;for(auto p:pixels)hash=hash*31+p;return hash;
 };
 app.t=.39;frame();shot("crack-before");
 if(app.renderer.rimCount)return 146;
 u32 before=fingerprint();
 app.t=.76;frame();shot("crack-open");
 int edges=app.renderer.rimCount;u32 opened=fingerprint();
 if(!edges||opened==before)return 147;
 key('G');shot("crack-grid");if(!detail.grid||fingerprint()==opened)return 148;
 key('G');app.t=.39;frame();if(app.renderer.rimCount||fingerprint()!=before)return 149;
 app.t=.76;frame();if(app.renderer.rimCount!=edges||fingerprint()!=opened)return 150;
 printf("Crack wall: %d blocks, %d torn meshes, grid toggle and identical rewind PASS\n",app.scene.n,edges);
 if(getenv("SIMBOX_CAPTURE_FRACTURE")){
  FILE* pcm=fopen("cracks.pcm","wb");if(!pcm)return 151;
  for(int k=0;k<180;k++){
   char name[64];formatText(name,"cracks-%03d",k);
   constexpr float speed=.10f;
   app.t=.39+k*speed/30.;frame();shot(name);
   for(int a=0;a<800;a+=400){
    short samples[800];ImpactAudio::mix(samples,400,d.log,app.t+a*speed/24000.,speed,app.cam.p,app.cam.r);
    if(fwrite(samples,2,800,pcm)!=800)return 152;
   }
  }
  if(fclose(pcm))return 153;
 }
 key(27);app.load(0);app.options.defaults();key('B');click(290,28);
 app.map.radius=0;app.map.height=1;app.map.onSurface=false;app.changeTool(BRUSH);
 click(1335,180);click(1215,98);
 if(app.map.brush.form!=SPHERE||app.map.brush.surface.kind!=3)return 154;
 if(!app.meter.densityInput)return 155;click(1350,348);enter("2700");key(13);
 if(!app.meter.densityInput||ab(app.map.brush.kg/volume(SPHERE,app.scene.dims.edge)-2700)>.01f)return 155;
 click(660,403);if(app.scene.n!=1||app.scene.form[0]!=SPHERE)return 156;
 float originalKg=app.scene.kg[0];
 click(494,141);click(820,236);enter("0,5");key(13);
 click(820,275);enter("0.25");key(13);
 frame();shot("dimensions");click(800,442);
 if(app.scene.dims.edge!=.5f||app.scene.dims.grid!=.25f||ab(app.scene.density(0)-2700)>.01f)return 157;
 key('Z');if(app.scene.dims.edge!=1.f||app.scene.dims.grid!=1.f||app.scene.kg[0]!=originalKg)return 158;
 key('Y');if(app.scene.dims.edge!=.5f)return 159;
 auto& lab=app.scene;lab.make(3);lab.phase=1;lab.dims={.5f,1};
 for(int k=0;k<8;k++)for(int j=0;j<3;j++){
  int i=lab.n;lab.add(k-3.5f,j==1?1:0,j==2?1:0);
  lab.set(i,palette[k].paint);lab.form[i]=j;
  lab.kg[i]=densities[k]*volume(j,lab.dims.edge);
 }
 app.options.duration=3;
 app.map.reset(lab);app.mapChanged();app.setMaterial(3);
 app.cam.yaw=.33f;app.cam.tilt=-.33f;app.cam.basis();app.cam.p=V{0,.5f,.3f}-app.cam.d*5.7f;
 float screenX=1440*(.5f+app.cam.xoff*.5f);
 Point at=app.cam.project(lab.center(10),1440,840);
 app.mouseX=at.x;app.mouseY=at.y;key('I');frame();shot("material-lab");
 key('L');click(460,430);click(880,435);frame();shot("measurement");
 if(app.meter.points!=2||len(app.meter.b-app.meter.a)<1||lab.n!=24)return 160;
 key(27);key('I');if(!app.building||app.meter.ruler||app.meter.info)return 161;
 key(27);key('3');
 for(int k=0;k<4;k++)click(1380,238);
 click(1350,364);enter("0.2");key(13);
 click(1350,322);enter("40");key(13);
 if(app.brush.material!=4||ab(app.brush.massKg()-32.882f)>.001f)return 162;
 click(int(screenX),420);
 if(lab.count!=1||lab.events[0].material!=4)return 163;
 lab.events[0]={{.3f,.9f,2.4f},{0,0,-1},0,0,.4f,30,40,1,.4f,4};
 app.cam.p=V{0,.5f,.3f}-app.cam.d*7;
 frame();shot("steel-ball");
 if(!app.file.encode(lab,app.options))return 164;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Material-Lab.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 165;
 }
 app.file.unpack(lab,app.options);
 key('B');key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||app.sim.flights[0].first<0)return 166;
 app.playing=false;app.t=.41;frame();
 click(744,97);if(!app.meter.info||app.meter.dialog)return 167;
 auto flying=app.sim.flights[0].sample(app.t,app.sim.opt);
 Point cursor=app.cam.project(flying.p,1440,840);
 app.mouseX=cursor.x;app.mouseY=cursor.y;frame();shot("materials-replay");
 printf("Materials: density input, metric resize/undo, ruler, steel shot, mixed shape bake PASS\n");
 // The modal preview must neither paint under the cursor nor mutate
 // the saved experiment on Esc. Exercise the two entry points and undo.
 app.load(2);app.options.defaults();app.meter.info=false;frame();
 click(1180,29);if(!app.environment.open)return 168;
 click(1320,241);enter("0,73");key(13);
 click(1320,418);enter("13");key(13);
 click(1320,455);enter("45");key(13);
 frame();shot("atmosphere");
 if(app.environment.draft.density!=.73f||app.renderer.air.start!=13||app.renderer.air.end!=45)return 169;
 u32 misty=fingerprint();
 click(1350,375);frame();if(fingerprint()==misty)return 170;
 key(27);if(app.environment.open||app.options.air!=Atmosphere::standard())return 171;
 key('B');int prior=lab.n;click(950,93);
 if(!app.environment.open||lab.n!=prior)return 172;
 click(1320,195);frame();shot("vacuum");click(1320,546);
 if(app.environment.open||app.options.airDrag()||!app.options.air.vacuum||prior!=lab.n)return 173;
 key('Z');if(app.options.air.vacuum)return 174;
 key('Y');if(!app.options.air.vacuum)return 175;
 key('H');click(1140,195);click(1320,546);
 if(app.options.airDrag()!=.12f||app.options.air.vacuum)return 176;
 for(int material=2;material<=3;material++){
  bool wood=material==2;
  app.load(0);lab.make(3);app.options.defaults();app.options.duration=1;app.options.nodes=true;
  for(int y=0;y<10;y++)for(int x=-5;x<=5;x++){
   if(!wood&&x%3&&y!=9&&y!=0)continue;
   int i=lab.n;lab.add(x,y,0);lab.set(i,palette[material].paint);
   if(!wood){lab.kg[i]=64;lab.surface[i].bond=1.1f;}
  }
  lab.events[0]={{0,2.7f,.63f},{},wood?12.f:64.f,2.65f,.25f};
  lab.count=1;app.eventIndex=0;
  if(!app.file.encode(lab,app.options))return 177;
  if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
   const char* name=wood?"Wood-Splinters.sbx":"Steel-Bend.sbx";
   int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
   if(app.file.exists()||!app.file.write()||!app.file.read())return 178;
  }
  app.file.unpack(lab,app.options);app.edit();
  app.cam.yaw=wood?.67f:.68f;app.cam.tilt=wood?-.18f:-.15f;app.cam.basis();
  app.cam.p=V{0,wood?2.7f:2.35f,-.5f}-app.cam.d*(wood?4.6f:6.45f);
  key(32);while(app.mode==BAKE)app.work();
  if(app.mode!=PLAYBACK||!app.sim.structure.broken)return 179;
  app.playing=false;app.hidden=true;app.t=.20;frame();u32 whole=fingerprint();
  double when=wood?25./60.:20./60.;
  app.t=when;frame();u32 damage=fingerprint();
  if(damage==whole||!app.renderer.rimCount||!app.sim.lattice.debris.track.visible)return 180;
  shot(wood?"wood-splinters":"steel-bend");
  app.t=.20;frame();if(fingerprint()!=whole)return 181;
  app.t=when;frame();if(fingerprint()!=damage)return 182;
  printf("%s: %d rims, %d fragments, seek PASS\n",wood?"Wood":"Steel",app.renderer.rimCount,app.sim.lattice.debris.track.visible);
 }
 // Compare both versions of the node model without changing the map.
 key(27);app.load(0);lab.make(3);app.options.defaults();
 app.options.duration=1;app.options.detail.depth=0;app.options.gravity=app.options.drag=0;
 for(int y=0;y<6;y++)for(int x=-2;x<=2;x++)lab.add(x,y,0);
 lab.events[0]={{0,2.1f,5},{0,0,-1},0,0,.2f,0,200,1,1,4};lab.count=1;
 app.edit();app.cam.yaw=.36f;app.cam.tilt=-.1f;app.cam.basis();
 app.cam.p=V{0,1.8f,0}-app.cam.d*5.f;
 click(1295,188);frame();
 if(!app.options.adaptive()||!app.showImpact||app.options.video||app.options.device)return 183;
 click(1160,328);click(1355,545);frame();
 if(app.options.impact.profile!=2||!app.options.impact.byDensity)return 184;
 shot("adaptive-settings");
 click(1355,218);if(app.showImpact)return 185;
 click(1250,188);if(!app.options.nodes||app.options.adaptive())return 186;
 click(1295,188);if(app.options.clockHz()!=3840)return 187;
 if(!app.file.encode(lab,app.options))return 188;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Impact-Steel.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 189;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||!app.sim.lattice.debris.energy.retries||lab.kg[0]!=48)return 190;
 app.playing=false;app.t=.222;click(1358,102);frame();
 if(!app.showEnergy||app.sim.scene.kg[0]<497)return 191;
 shot("adaptive-energy");
 click(1358,102);if(app.showEnergy)return 192;
 // Use the same buttons and keyboard events as in the desktop editor.
 key(27);app.options.defaults();app.load(0);frame();click(90,294);frame();
 if(lab.preset!=4||lab.n!=5743||lab.recipes.count!=3||!app.file.encode(lab,app.options))return 193;
 shot("panel-house");
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Panel-House.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 194;
 }
 key('B');click(1160,98);click(1180,138);
 if(!app.meter.densityInput||ab(app.map.brush.kg-densities[0]*volume(BLOCK,blockSide))>.001f)return 195;
 auto typeAt=[&](int x,int y,const char* value){click(x,y);enter(value);key(13);};
 click(406,95);frame();click(695,224);
 for(auto c:L"Керамзит")if(c)input.character(int(c));
 frame();key(13);
 typeAt(965,376,"1200");typeAt(965,410,"2,5");typeAt(965,444,"1.7");
 typeAt(696,550,"187");typeAt(830,550,"130");typeAt(975,550,"91");frame();
 shot("custom-material");click(912,657);frame();
 if(app.workshop.page||lab.recipes.count!=4||app.map.brush.recipe!=4||
    lab.recipes.get(4).color!=0xbb825b||app.map.brush.surface.bond!=2.5f||
    ab(app.map.brush.kg-1200*volume(BLOCK,blockSide))>.001f)return 196;
 key('P');typeAt(965,240,"10");click(915,657);
 if(!app.workshop.page||!app.workshop.error||lab.n!=5743||lab.limits.blocks!=defaultBlocks)return 197;
 typeAt(965,240,"16384");typeAt(965,371,"5000");typeAt(965,410,"450");typeAt(965,449,"4");
 frame();if(app.workshop.error)return 211;
 shot("map-limits");click(915,657);frame();
 if(app.workshop.page||lab.limits.blocks!=16384||lab.limits.speed!=450||lab.limits.mass!=5000||lab.limits.diameter!=4)return 198;
 key('Z');if(lab.limits.blocks!=defaultBlocks)return 199;
 key('Y');if(lab.limits.blocks!=16384)return 200;
 key(27);key('3');frame();click(1190,546);frame();
 if(app.workshop.page!=3)return 201;
 click(898,237);typeAt(965,292,"2750");typeAt(965,331,"0.42");typeAt(965,370,"340");
 click(516,460);typeAt(965,504,"0.35");typeAt(965,542,"0.47");
 frame();shot("custom-ball");click(915,657);frame();click(715,410);
 if(lab.count!=2||!lab.events[1].projectile||!app.file.encode(lab,app.options))return 202;
 auto& configured=lab.events[1];
 if(configured.speed!=340||!configured.ball.contact||configured.ball.friction!=.35f||
    configured.ball.restitution!=.47f||ab(configured.massKg()-2750*volume(SPHERE,.42f))>.001f)return 203;
 key('P');typeAt(965,410,"100");click(915,657);
 if(!app.workshop.error||lab.limits.speed!=450)return 204;
 key(27);
 // The last material in the selector is the player's fourth recipe.
 click(1125,238);frame();
 if(configured.ball.recipe!=4||ab(configured.density()-1200)>.01f)return 205;
 key('B');key('M');frame();
 if(app.workshop.slot!=4)return 206;
 typeAt(965,376,"1600");click(956,657);
 if(ab(configured.density()-1600)>.01f||!app.file.encode(lab,app.options))return 207;
 key('Z');if(ab(configured.density()-1200)>.01f)return 208;
 key(27);app.load(0);key('B');key('P');click(672,555);click(915,657);
 if(ab(lab.kg[0]-densities[0]*volume(BLOCK,blockSide))>.001f)return 209;
 key('Z');if(lab.kg[0]!=48)return 210;
 // A five-layer concrete target at the original 592 mm block scale.
 key(27);app.load(0);lab.make(3);app.options.defaults();
 app.options.duration=1;app.options.air.vacuum=1;app.options.detail.depth=0;
 for(int y=0;y<5;y++)for(int x=-2;x<=2;x++)for(int z=0;z<5;z++)lab.add(x,y,-z);
 lab.count=1;lab.events[0]={{.035f,1.52f,6},{0,0,-1},0,0,.9f,100,300,1,.05f};
 app.edit();app.cam.yaw=.59f;app.cam.tilt=-.22f;app.cam.basis();
 app.cam.p=V{0,1.5f,-1.2f}-app.cam.d*6.8f;frame();
 click(1360,188);frame();
 if(!app.options.local()||!app.showImpact)return 212;
 typeAt(1350,509,"27");frame();
 if(app.options.spatialMM!=27||app.options.clockHz()!=1920)return 213;
 click(1160,328);frame();
 if(app.options.spatialMM!=27||app.options.clockHz()!=3840)return 214;
 click(1350,295);click(1255,545);click(1355,604);frame();
 if(app.options.clockHz()!=1920||app.options.spatialMM!=40||!app.options.impact.byDensity)return 215;
 shot("local-settings");
 if(!app.file.encode(lab,app.options))return 216;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Local-Impact.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 217;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||!app.sim.local.cuts||!app.sim.local.loose)return 218;
 app.playing=false;app.t=.95;click(1278,101);frame();
 if(!app.showTrace)return 219;
 app.cam.yaw=2.57f;app.cam.tilt=-.17f;app.cam.basis();
 app.cam.p=V{0,1.5f,-2.4f}-app.cam.d*4.8f;frame();
 shot("local-impact");
 auto& tape=app.sim.flights[0];auto& report=app.sim.local;
 auto end=tape.sample(1.,app.sim.opt);
 auto& balance=app.sim.lattice.debris.energy;
 printf("Local-Impact: z=%.3f m, speed=%.3f m/s, depth=%.3f m, cuts=%d, debris contacts=%d, residual=%.3f kJ, max dp=%.5g, max dE=%.5g\n",end.p.z,len(end.v),report.distance(0,tape,1),report.cuts,report.loose,balance.residual()/1000,report.maxDeltaP,report.maxDeltaE);
 if(end.p.z>=-2.75f||end.v.z>=0||len(end.v)>=300||report.distance(0,tape,1)<2.4f)return 220;
 if(ab(float(balance.residual()))>.12*balance.launch||report.maxDeltaP>.2||report.maxDeltaE>5)return 221;
 app.t=.5;frame();if(app.sim.lattice.debris.track.visible)return 222;
 app.t=1.;click(1358,102);frame();click(1358,102);frame();
 if(app.showTrace||!app.showEnergy)return 223;
 shot("local-energy");
 // Simulate a late recorder failure, wait longer than a normal notice
 // and open the available interval. Force a real short read by swapping
 // in an empty temporary file, then restore the original handle and retry.
 {
  key(27);app.load(0);lab.make(3);lab.add(0,0,0);
  app.options.defaults();app.options.nodes=true;app.options.impact.enabled=1;
  app.options.disk=true;app.options.detail.scan=0;app.edit();
  key(32);app.work();if(!app.sim.busy)return 224;
  while(app.sim.tick<584)if(!app.sim.step())return 225;
  app.sim.fail("Ошибка записи осколков. Проверьте диск");app.failedBake();
  frame();app.clock+=10;frame();shot("partial-replay");
  if(app.issue!=Application::BAKE_ISSUE||!app.sim.partial||app.sim.busy)return 226;
  key(13);frame();app.t=app.sim.recordedTime();key(39);
  auto& cache=app.sim.cache;
  if(app.mode!=PLAYBACK||app.playing||app.issue!=Application::NO_ISSUE||
     cache.frames!=585||app.t!=584./60||app.options.duration!=10)return 227;
  key(27);if(app.sim.partial||cache.frames)return 228;
  key(32);while(app.mode==BAKE)app.work();
  if(app.mode!=PLAYBACK||cache.frames!=601)return 229;
  app.playing=false;app.t=1.;
  auto original=cache.file;RecordingFile empty={};if(!empty.open())return 230;
  cache.file=empty;cache.loaded[0]=cache.loaded[1]=-1;
  frame();app.clock+=10;frame();shot("read-retry");
  if(app.issue!=Application::READ_ISSUE||app.failedFrame!=60||cache.frames!=601)return 231;
  cache.file=original;empty.close();key(13);frame();
  if(app.mode!=PLAYBACK||app.issue!=Application::NO_ISSUE||app.t!=1.||app.playing)return 232;
  key(27);
  printf("Persistent error, 584/600 partial replay and disk retry after 100%% PASS\n");
 }
 int studioResult=studioSmoke();if(studioResult)return studioResult;
 int barResult=cuboidSmoke();if(barResult)return barResult;
 int membersResult=membersSmoke();if(membersResult)return membersResult;
 int loadResult=loadsSmoke();if(loadResult)return loadResult;
 int bearingResult=bearingSmoke();if(bearingResult)return bearingResult;
 int jointResult=jointsSmoke();if(jointResult)return jointResult;
 int flexResult=bendingSmoke();if(flexResult)return flexResult;
 if(int result=inspectSmoke())return result;
 if(int result=moveSmoke())return result;
 if(int result=precisionSmoke())return result;
 if(int result=visibleSmoke())return result;
 if(int result=gizmoSmoke())return result;
 if(int result=selectedPaintSmoke())return result;
 if(int result=transformSmoke())return result;
 if(int result=dockSmoke())return result;
 if(int result=modesSmoke())return result;
 if(int result=fastenerSmoke())return result;
 if(int result=extendSmoke())return result;
 if(int result=projectileSmoke())return result;
 if(int result=snapSmoke())return result;
 if(int result=braceInputSmoke())return result;
 if(int result=tetherSmoke())return result;
 printf("Panel house, density brush, material authoring, map limits, custom ball and undo PASS\n");
 printf("Rendering, input, edit, cancel, playback, event tools, Nodes+ and energy: PASS\n");
 return 0;
}
