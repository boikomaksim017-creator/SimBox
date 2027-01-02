#pragma once
static int bendingSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto view=[](){
  app.cam.yaw=-.12f;app.cam.tilt=-.21f;app.cam.basis();
  app.cam.p=V{0,2.2f,0}-app.cam.d*12.7f;
  app.clock+=10;app.mouseX=40;app.mouseY=29;
 };
 app.options.defaults();app.options.duration=2;
 app.options.hz=480;app.options.rate=120;
 app.load(0);s.make(3);app.enterStudio();
 m.replace=false;m.onSurface=true;app.fault=nullptr;
 // Equal steel sections, mass, stiffness and drop. Only the yield and
 // rupture thresholds differ. Each pier stays attached to its base.
 for(int i=0;i<2;i++){
  int x=i?5:-5;
  for(int side=-4;side<=4;side+=8){
   int id=s.n;Paint base=palette[0].paint;base.kg=500;m.put(s,{x+side,0,0},base);
   base.form=CUBOID;base.span={.59f,1.8f,.59f};base.shift.y=-.008f;base.kg=1600;
   m.put(s,{x+side,1,0},base);s.joints[s.jointCount++]={id,id+1,100000};
  }
  Paint p=palette[3].paint;p.form=CUBOID;p.span={5.4f,.16f,.10f};
  p.member.kind=I_BEAM;p.member.align(1);p.member.wall=.008f;p.shift.y=-.008f;
  p.surface.hardness=i?7.5f:1.25f;m.put(s,{x-4,4,0},p);s.fromDensity(s.n-1);
  Paint w=palette[1].paint;w.form=CUBOID;w.kg=250;w.span={.8f,.8f,.8f};
  w.shift={-.3f,0,-.3f};m.put(s,{x,7,0},w);
 }
 app.mapChanged(true);m.chooseMember(s,I_BEAM);view();frame();
 if(s.n!=12||app.options.flex)return 370;
 click(1270,384);if(!app.options.flex)return 371;
 key('Z');if(app.options.flex)return 372;
 key('Y');if(!app.options.flex)return 373;
 click(1356,384);if(!app.options.waves()||!app.file.encode(s,app.options)||app.file.data.version!=23)return 386;
 key('Z');if(app.options.flex!=1)return 387;
 key('Y');if(!app.options.waves())return 388;
 click(1356,384);if(app.options.flex!=1)return 389;
 view();frame();shot("bending-setup");
 if(!app.file.encode(s,app.options)||app.file.data.version!=14)return 374;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Bending.sbx";int i=0;
  do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 375;
 }
 // Even a bake launched with editor data visible starts a clean replay.
 key('I');if(!app.meter.info)return 571;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK||!app.segmented||s.n!=28||app.mapScene().n!=12)return 376;
 auto& c=app.sim.connections;auto& mesh=app.sim.mesh;double first=3;
 for(int k=0;k<s.jointCount;k++)if(c.brokenAt[k]>=0){
  if(k<mesh.firstJoint||mesh.source[s.joints[k].a]!=4)return 377;
  first=minv(first,c.brokenAt[k]);
 }
 if(first<.605||first>.70)return 378;
 app.showMass=app.playing=false;app.t=.60;view();frame();
 int weak=mesh.id(4,4),strong=mesh.id(10,4);
 float sag=app.poses[4].p.y-app.poses[weak].p.y;
 // At this early loaded frame, both spans still have similar curvature.
 float strongSag=app.poses[10].p.y-app.poses[strong].p.y;
 if(sag<.04f||sag>.11f||strongSag<.04f||strongSag>.11f||ab(sag-strongSag)>.015f)return 379;
 shot("bending");
 app.t=1.18;app.selected=weak;frame();shot("bending-break");
 if(app.meter.info)return 572;
 // This strip contains both the total and the disconnected section ends,
 // but no toolbar, playback controls or inspector. Compare actual pixels.
 auto viewHash=[](){
  static byte pixels[1088*512*3];
  glReadPixels(16,202,1088,512,0x1907,0x1401,pixels);
  u32 hash=0;for(auto p:pixels)hash=hash*31+p;return hash;
 };
 u32 plain=viewHash();
 key(9);if(!app.hidden||viewHash()!=plain)return 573;
 key(9);key('I');if(!app.meter.info||viewHash()==plain)return 574;
 shot("bending-data");
 key('I');if(app.meter.info||viewHash()!=plain)return 575;
 key('I');key('U');if(!app.meter.loads||app.meter.info)return 576;
 key('U');if(app.meter.loads||viewHash()!=plain)return 577;
 if(app.poses[weak].p.y>1.6f||app.poses[strong].p.y<2.4f||app.poses[11].p.y<2.5f)return 380;
 app.t=0;frame();
 if(len(app.poses[weak].p-s.center(weak))>.00001f)return 381;
 key(27);
 if(app.mode!=EDIT||app.segmented||s.n!=12||s.jointCount!=4||s.span[4].x!=5.4f||
    !app.file.encode(s,app.options)||app.file.data.version!=14)return 382;
 key(27);if(app.building)return 383;
 click(1215,219);if(app.options.flex||s.n!=12)return 384;
 click(1215,219);if(!app.options.flex)return 385;
 click(1340,279);if(!app.options.waves())return 390;
 click(1340,279);if(app.options.flex!=1)return 391;
 printf("Bending: two I beams, %.3f m sag, internal break at %.4f s, clean replay, opt-in break data, rewind and SBX14 PASS\n",sag,first);
 return 0;
}
