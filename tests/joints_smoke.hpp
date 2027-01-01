#pragma once
static int jointsSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](float x,float y,bool press=false,bool hold=false){
  app.mouseX=x;app.mouseY=y;input.click=press;input.hold=hold;frame();
 };
 auto view=[&](V point,float distance,float yaw,float tilt){
  app.cam.yaw=yaw;app.cam.tilt=tilt;app.cam.basis();app.cam.p=point-app.cam.d*distance;
  app.clock+=10;mouse(40,26);
 };
 auto click=[&](V point){Point p=app.cam.project(point,1440,840);mouse(p.x,p.y,true);};
 app.options.defaults();app.options.duration=2;app.options.iterations=app.options.sub=4;
 app.load(0);s.make(3);app.enterStudio();m.replace=false;m.onSurface=true;m.alignMode=0;
 app.meter.info=false;app.fault=nullptr;
 // Pick a physical point on a 180 mm slab. Check the preview and
 // installed body, also after changing the world scale.
 for(int pass=0;pass<2;pass++){
  s.make(3);if(pass)s.dims.edge=1;
  app.mapChanged(true);m.chooseMember(s,SLAB);
  m.put(s,{-3,0,-2},m.brush);
  V top=s.center(0)+V{0,s.halfSize(0).y,0};
  view(top+V{0,1,0},7,-.45f,-.45f);
  m.chooseMember(s,COLUMN);
  Point pos=app.cam.project(top,1440,840);
  mouse(pos.x,pos.y);
  if(!m.aligned||m.amount!=1||m.blocked||m.overflow)return 340;
  V preview=solidCenter(position(m.plan[0],s.phase),m.inks[0]);
  click(top);V p;
  if(s.n!=2||!jointContact(s,0,1,p)||len(s.center(1)-preview)>.00001f||
     ab(s.center(1).y-s.halfSize(1).y-top.y)>.00001f)return 341;
  m.chooseMember(s,I_BEAM);view(top+V{0,1.3f,0},8,-.52f,-.36f);
  click(s.center(1)+V{0,s.halfSize(1).y,0});
  if(s.n!=3||!jointContact(s,1,2,p)||solidsOverlap(s,1,2))return 342;
  mouse(42,27);if(!pass)shot("precise-fit");
 }

 // A shallow marquee crosses the cube and the plank above the columns.
 // It does not need to touch the floor or the objects' grid origins.
 s.make(3);app.mapChanged(true);
 for(int i=0;i<2;i++){
  m.chooseMember(s,COLUMN);m.put(s,{i?2:-2,0,0},m.brush);
 }
 m.chooseMember(s,SLAB);m.brush.surface=palette[2].paint.surface;
 m.meters={3.6f,.18f,1.2f};m.resizeBar(s,true);m.put(s,{-3,5,0},m.brush);
 app.changeTool(BRUSH);app.setForm(BLOCK);app.setMaterial(3);
 m.radius=0;m.height=1;m.mirrorX=m.mirrorZ=false;
 view({-.3f,2.7f,0},5.6f,0,-.39f);
 click(s.center(2)+V{0,.09f,0});
 V surface;
 if(s.n!=4||!jointContact(s,2,3,surface)||m.brush.form!=BLOCK)return 363;
 key('9');m.fullHeight=false;m.height=1;
 view({-.3f,2.7f,0},5.6f,0,-.045f);
 auto project=[&](V p){return app.cam.project(p,1440,840);};
 Point a=project({-1,4.0f,0}),b=project({.95f,3.10f,0});
 mouse(a.x,a.y,true,true);mouse(b.x,b.y,false,true);
 if(!m.dragging||m.selectionCount(s)!=2||!m.selected(s,2)||!m.selected(s,3))return 343;
 shot("selection-frame");mouse(b.x,b.y);
 input.key[16]=true;click(s.center(3));
 if(m.selectionCount(s)!=1||!m.selected(s,2))return 344;
 click(s.center(3));input.key[16]=false;
 if(m.selectionCount(s)!=2||!m.selected(s,3))return 345;
 key(46);if(s.n!=2||s.member[0].kind!=COLUMN||s.member[1].kind!=COLUMN)return 346;
 key('Z');if(s.n!=4)return 347;
 key('1');input.key[16]=true;click(s.center(3));input.key[16]=false;
 if(m.tool!=SELECT||m.selectionCount(s)!=1||s.n!=4)return 348;
 input.key[17]=true;key('A');input.key[17]=false;
 if(m.selectionCount(s)!=4)return 349;
 mouse(1330,205,true);if(s.n)return 350;
 key('Z');if(s.n!=4)return 351;

 // Two consoles and equal test weights. Use the actual selection panel
 // to join the pieces and adjust a limit before writing the example.
 s.make(3);app.mapChanged(true);
 for(int k=0;k<2;k++){
  int x=k?3:-7;
  auto part=[&](Cell at,int kind,V span,float kg,V shift,int material){
   Paint ink=palette[material].paint;ink.kg=kg;
   if(span.x){ink.form=CUBOID;ink.span=span;ink.shift=shift;}
   if(kind){ink.member.kind=kind;ink.member.align(kind==COLUMN?2:1);}
   m.put(s,at,ink);
  };
  part({x,0,0},PLAIN,{},500,{},0);
  part({x,1,0},COLUMN,{.55f,3,.55f},1000,{0,-.008f,0},0);
  part({x+1,5,0},BEAM,{2.4f,.3f,.3f},140,{-.025f,.292f,0},2);
  part({x+3,8,0},PLAIN,{.5f,.5f,.5f},140,{},3);
 }
 view({.1f,2.6f,0},11.f,-.3f,-.22f);
 for(int k=0;k<2;k++){
  int i=k*4;
  click(s.center(i));input.key[16]=true;click(s.center(i+1));input.key[16]=false;
  m.limitKN=1500;mouse(1210,600,true);
  if(s.jointCount!=2*k+1)return 352;
  click(s.center(i+1));input.key[16]=true;click(s.center(i+2));input.key[16]=false;
  m.limitKN=100;mouse(1210,600,true);
  if(s.jointCount!=2*k+2)return 353;
 }
 mouse(1355,552,true);key('1');key('0');key('0');key('0');key(13);
 mouse(1210,600,true);
 if(s.jointCount!=4||s.joints[3].limit!=1000||s.joints[1].limit!=100)return 354;
 mouse(1359,600,true);if(s.jointCount!=3)return 355;
 key('Z');if(s.jointCount!=4||s.joints[3].limit!=1000)return 356;
 click(s.center(1));input.key[16]=true;click(s.center(2));input.key[16]=false;
 app.clock+=10;mouse(40,29);shot("joints");
 if(app.renderer.hardware.visible!=4)return 831;
 if(!app.file.encode(s,app.options)||app.file.data.version!=13)return 357;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Joints.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 358;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 359;
 auto& c=app.sim.connections;
 if(c.broken!=1||c.brokenAt[1]<.45||c.brokenAt[1]>.6||c.brokenAt[3]>=0)return 360;
 app.playing=false;app.t=.95;app.showMass=false;
 view({-.15f,2.6f,0},11.f,-.3f,-.22f);shot("joints-replay");
 if(app.renderer.hardware.visible!=3||!app.replaySound())return 832;
 mouse(W-404,29,true);if(app.replaySound())return 833;
 mouse(W-404,29,true);if(!app.replaySound())return 834;
 if(app.meter.info)return 578;
 mouse(687,96,true);frame();
 if(!app.meter.info)return 579;
 shot("joints-data");key('I');if(app.meter.info)return 580;
 if(app.poses[2].p.y>2.5f||app.poses[6].p.y<3.3f)return 361;
 app.t=.2;frame();if(app.poses[2].p.y<3.3f)return 362;
 key(9);if(!app.hidden||app.renderer.hardware.visible!=4)return 835;
 app.t=c.brokenAt[1];frame();if(app.renderer.hardware.visible!=3)return 836;
 app.t=.2;key(9);if(app.hidden||app.renderer.hardware.visible!=4)return 837;
 // A slack horizontal and a vertical span both retain their length.
 for(int i=0;i<2;i++){
  V a={0,4,0},b=i?V{0,2,0}:V{2,4,0};
  TetherCurve cable(a,b,2.6f);float arc=0;
  for(int j=0;j<cable.steps;j++)
   arc+=len(cable.at(float(j+1)/cable.steps)-cable.at(float(j)/cable.steps));
  if(ab(arc-2.6f)>.001f||len(cable.at(0)-a)>0||len(cable.at(1)-b)>0)return 838;
 }
 printf("Joints: screen and Shift selection, batch delete, flush fit, SBX13, overload at %.4f s, rewind PASS\n",c.brokenAt[1]);
 return 0;
}
