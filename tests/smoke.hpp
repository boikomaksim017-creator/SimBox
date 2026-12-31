#pragma once
static void shot(const char* name){
 const int w=1440,h=840;static unsigned char pixels[w*h*3];glReadPixels(0,0,w,h,0x1907,0x1401,pixels);
 char path[100];formatText(path,"%s.ppm",name);FILE* file=fopen(path,"wb");
 if(!file){report("Cannot write screenshot");exit(1);}
 fprintf(file,"P6\n%d %d\n255\n",w,h);
 for(int i=h-1;i>=0;i--)fwrite(pixels+i*w*3,1,w*3,file);
 fclose(file);
}
static int smokeTest(){
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0){report("GL error");exit(2);} };
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto key=[&](int k){input.press[k]=true;frame();};
 frame();shot("edit");click(1259,141);frame();shot("device");
 if(app.tab!=1)return 3;
 key(32);if(app.mode!=BAKE)return 4;app.work();frame();shot("bake");key(27);if(app.mode!=EDIT||app.sim.busy)return 5;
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
 click(1392,292);if(app.threads>1&&app.options.threads!=2)return 24;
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
 app.cam.p=V{0,2.85f,0}-app.cam.d*19.f;
 app.t=1.6;frame();shot("wall-contact");
 if(getenv("SIMBOX_CAPTURE_WALL")){
  // One original 60 Hz sample per 30 fps movie frame. Use a fixed
  // camera, no filtering, and highlight 0.5x in the timeline.
  for(int k=0;k<150;k++){
   char name[64];formatText(name,"wall-%03d",k);
   app.t=(30+k)/60.;frame();shot(name);
  }
 }
 printf("Rendering, input, edit, cancel, playback, scrubbing, event tools: PASS\n");
 return 0;
}
