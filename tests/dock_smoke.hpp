#pragma once
static int dockSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 auto project=[&](V p){return app.cam.project(p,W,Ht);};
 auto reset=[&](){
  app.options.defaults();app.load(0);s.make(3);s.dims={1.f,1.f};app.enterStudio();
  m.history.clear();m.defaults();m.keepAxes=m.replace=m.atHeight=false;m.alignMode=0;
  app.hidden=app.materialTab=app.meter.info=false;app.fault=nullptr;app.meter.reset();app.options.duration=2;
 };
 reset();
 float u=s.dims.unit();
 auto world=[&](V p){return p*(1/u)+V{0,m.floorPlane,0};};
 auto put=[&](int kind,int mat,V mid,V size){
  Paint p=palette[mat].paint;
  p.form=CUBOID;p.span=size*(1/u);p.member.kind=kind;p.member.align(2);
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);Cell cell;
  if(!m.freePosition(s,world(mid),p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);return true;
 };
 auto save=[&](const char* name){
  if(!app.file.encode(s,app.options))return false;
  if(!getenv("SIMBOX_PACKAGE_EXAMPLES"))return true;
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  return !app.file.exists()&&app.file.write()&&app.file.read();
 };
 auto camera=[&](V p,float yaw,float tilt,float distance){
  app.mapChanged(true);app.cam.yaw=yaw;app.cam.tilt=tilt;app.cam.basis();
  app.cam.p=world(p)-app.cam.d*(distance/u);app.clock+=10;mouse({40,29});
 };
 // Two full-size slabs as in a straight floor row. The next one must
 // line up even when the pointer is well off the centre of the seam.
 V slab={3.6f,.18f,2.4f};
 if(!put(SLAB,0,{0,.09f,-2.4f},slab)||!put(SLAB,0,{0,.09f,0},slab))return 530;
 camera({0,0,.8f},.33f,-.79f,9.5f);
 if(!save("Slabs.sbx"))return 531;
 m.chooseMember(s,SLAB);app.meter.densityInput=true;
 Point edge=project(world({.32f,.09f,1.2f}));
 mouse(edge);frame();
 if(!m.aligned||!m.flushRow||m.blocked||m.amount!=1)return 532;
 shot("slab-row");
 // Hovering with Data enabled used to leave only the seam visible.
 // The centre of the ghost must still render and the first click must
 // commit exactly the same slab that was previewed.
 Point ghost=project(world({0,.18f,2.4f}));
 auto sample=[&](){
  byte rgb[12];glReadPixels(int(ghost.x),839-int(ghost.y),4,1,0x1907,0x1401,rgb);
  u32 hash=0;for(auto v:rgb)hash=hash*31+v;return hash;
 };
 u32 plain=sample();
 key('I');frame();
 if(!app.meter.info||app.mapHover!=1||!m.flushRow||m.amount!=1||m.blocked||
    s.n!=2||m.history.cursor||sample()!=plain)return 581;
 shot("slab-data");
 mouse(edge,true);if(s.n!=3||len(s.center(2)-world({0,.09f,2.4f}))>.00001f)return 533;
 key('I');
 key('Z');if(s.n!=2)return 534;
 mouse({W-69,590},true);mouse(edge,true);
 if(s.n!=3||ab(s.center(2).x*u-.32f)>.001f)return 535;
 key('9');mouse(project(s.center(2)),true);input.key[16]=true;
 mouse(project(s.center(1)),true);input.key[16]=false;
 if(m.selectionCount(s)!=2||m.reference!=2)return 536;
 mouse({W-226,419},true);
 if(len(s.center(2)-world({0,.09f,2.4f}))>.00001f)return 537;
 key('Z');if(ab(s.center(2).x*u-.32f)>.001f)return 538;

 reset();
 if(!put(COLUMN,0,{-2,.8f,0},{.6f,1.6f,.6f})||!put(COLUMN,0,{2,1.5f,0},{.6f,3,.6f}))return 539;
 camera({0,1.85f,0},-.42f,-.43f,8.35f);
 // Lock the higher level and pass over a shorter post. The cap
 // switch is independent of the height and of slab edge alignment.
 m.chooseMember(s,SLAB);
 Point high=project(world({2,3,0})),low=project(world({-2,1.6f,0}));
 auto baseY=[&](){
  if(m.amount!=1)return -100.f;
  auto b=envelope(position(m.plan[0],s.phase),m.inks[0]);
  return (b.center.y-b.half.y-m.floorPlane)*u;
 };
 mouse(high);if(ab(baseY()-3)>.00001f||m.blocked)return 559;
 key('X');mouse(low);frame();
 if(!m.atHeight||ab(baseY()-3)>.00001f||m.blocked)return 560;
 shot("fixed-level");
 key('X');if(m.atHeight||ab(baseY()-1.6f)>.00001f)return 561;
 mouse({W-225,634},true);mouse(low);frame();
 if(m.autoHeight||ab(baseY())>.00001f||app.mapHover>=0)return 562;
 Point side=project(world({-2,1.22f,.3f}));
 mouse(side);frame();
 if(app.mapHover!=0||m.blocked||ab(baseY()-1.13f)>.0001f)return 563;
 shot("cap-off");
 mouse(side,true);if(s.n!=3)return 564;
 key('Z');if(s.n!=2)return 565;
 mouse({W-225,634},true);if(!m.autoHeight)return 566;
 m.history.clear();
 m.chooseMember(s,BEAM);app.meter.densityInput=true;
 mouse({W-96,554},true);frame();
 if(m.dock.mode!=m.SPAN_DOCK)return 540;
 Point a=project(s.center(0)),b=project(s.center(1));
 mouse(a,true);mouse(b);
 if(!m.dock.ready||m.amount!=1||m.blocked||s.n!=2)return 541;
 shot("span-preview");
 key(27);if(!app.building||m.dock.mode||s.n!=2||m.history.cursor)return 542;
 key('C');mouse(a,true);mouse(b,true);mouse({40,29});
 if(s.n!=3||m.dock.mode||!s.turned(2)||m.history.cursor!=1)return 543;
 V up=rotate(s.rotation(2),{0,1,0}),axis=rotate(s.rotation(2),{1,0,0});
 if(ab(axis.y/axis.x-.35f)>.0001f)return 544;
 Point top=project(s.center(2)+up*s.halfSize(2).y);
 key('U');mouse(top);frame();
 auto balanced=[&](){
  auto& l=app.sim.loads;
  return !l.overflow&&!l.unbalanced&&!l.excluded&&l.item[2].supports==2&&
    l.item[0].incoming>0&&l.item[1].incoming>0&&ab(float(l.ground-l.weight))<.08f;
 };
 if(!app.meter.loads||app.meter.focus!=2||!balanced())return 545;
 shot("span-loads");key('U');
 if(!save("Incline.sbx")||app.file.data.version!=16)return 546;
 // Place a slab on an inclined bearing without changing the saved brush.
 m.chooseMember(s,SLAB);m.meters={1.2f,.15f,.7f};m.resizeBar(s,true);m.alignMode=1;
 mouse(top);if(!m.aligned||m.amount!=1||!m.inks[0].turned()||m.brush.turned())return 547;
 mouse(top,true);mouse({40,29});
 V joint;
 if(s.n!=4||!jointContact(s,2,3,joint)||solidsOverlap(s,2,3))return 548;
 key('U');frame();if(!balanced()||app.sim.loads.item[2].incoming<=0)return 549;
 key('U');key('Z');if(s.n!=3)return 550;
 // Dock an existing loose part, rotate its selected visible face against
 // the sloping upper face of the beam and create a single optional weld.
 if(!put(COLUMN,3,{-1.85f,3.54f,0},{.55f,.52f,.52f}))return 551;
 key('9');frame();Point part=project(s.center(3));
 mouse(part,true);if(!m.selected(s,3))return 552;
 key('C');frame();if(m.dock.mode!=m.FACE_DOCK)return 553;
 mouse({W-148,400},true);if(!m.dockWeld)return 554;
 V old=s.center(3);mouse(part,true);
 if(!m.dock.source.valid()||m.dock.source.id!=3)return 555;
 int local=m.dock.source.axis;
 mouse(top);frame();
 if(!m.dock.ready||!m.dock.show||len(old-s.center(3))>.00001f)return 556;
 shot("mate-face");mouse(top,true);mouse({40,29});
 if(!s.turned(3)||s.jointCount!=1||!jointContact(s,2,3,joint)||
    len(up+rotate(s.rotation(3),directionOf(local)))>.00001f)return 557;
 key('Z');if(s.jointCount||len(old-s.center(3))>.00001f||!m.selected(s,3))return 558;
 puts("Slab row, cursor offset, realignment, bridge on uneven posts, loads, inclined brush and face weld PASS");
 return 0;
}
