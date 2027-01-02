#pragma once
static int braceInputSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool click=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=click;frame();
 };
 app.options.defaults();app.options.quality=2;app.load(0);s.make(3);s.dims={1.f,.5f};app.enterStudio();
 m.defaults();m.history.clear();m.reset(s);app.buildMode(true);m.chooseMember(s,BEAM);
 app.hidden=app.materialTab=app.meter.info=false;app.fault=nullptr;
 float unit=s.dims.unit();
 auto world=[&](V v){return v*(1/unit)+V{0,m.floorPlane,0};};
 auto put=[&](int kind,int mat,V mid,V size,float angle=0.f){
  Paint p=palette[mat].paint;p.form=CUBOID;p.span=size*(1/unit);
  p.member.kind=kind;p.member.align(kind==COLUMN?2:1);
  if(angle)p.orientation=storedRotation(axisTurn({0,0,1},angle));
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);Cell cell;
  if(!m.freePosition(s,world(mid),p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);return true;
 };
 if(!put(COLUMN,0,{0,1.71f,0},{.60f,3.42f,.50f})||
    !put(BEAM,2,{-1.4f,3.17f,0},{2.2f,.50f,.50f})||
    !put(BEAM,2,{1.4f,3.17f,0},{2.2f,.50f,.50f})||
    !put(BEAM,2,{-1.05f,2.17f,0},{1.90f,.16f,.16f},-.7853981634f))return 751;
 s.joints[s.jointCount++]={0,1,100};s.joints[s.jointCount++]={0,2,100};
 app.mapChanged(true);app.cam.yaw=-.28f;app.cam.tilt=-.08f;app.cam.basis();
 app.cam.p=world({0,2.14f,0})-app.cam.d*(6.55f/unit);
 mouse({40,24});
 auto project=[&](V v){return app.cam.project(world(v),W,Ht);};
 Point start=project({0,1.42f,.25f}),end=project({1.8f,3.17f,.25f}),brace={177,133};
 // Two clicks on the front faces infer the inner bearing faces. Invalid
 // picks keep the first point. An uncommitted preview can be cancelled.
 mouse(brace,true);
 if(m.dock.mode!=m.BRACE_DOCK)return 752;
 mouse(start,true);mouse(start,true);
 if(!m.dock.source.valid()||!m.dock.error||s.n!=4||m.history.cursor)return 753;
 mouse(end);frame();
 if(!m.dock.ready||!m.dock.show||m.history.temp.n!=5||m.history.temp.jointCount!=4||s.n!=4)return 754;
 app.clock+=10;frame();shot("brace-preview");
 key(27);if(m.dock.mode||s.n!=4||m.history.cursor||!app.building)return 755;
 mouse(brace,true);mouse(start,true);mouse(end,true);
 if(s.n!=5||s.jointCount!=4||!s.mitre[4].any()||m.history.cursor!=1||
    !m.linksPair(s.joints[2],0,4)||!m.linksPair(s.joints[3],2,4)||
    m.dock.mode!=m.BRACE_DOCK||m.dock.source.valid())return 756;
 key('Z');if(s.n!=4||s.jointCount!=2)return 757;
 key('Y');if(s.n!=5||s.jointCount!=4)return 758;
 // Apply the other tool to both ends of a short, already inclined beam.
 key('9');mouse(project({-1.05f,2.17f,.08f}),true);frame();
 if(!m.selected(s,3)||m.selectionCount(s)!=1)return 759;
 Point saw={W-90,642},left=project({-1.8f,3.17f,.25f});
 mouse(saw,true);if(m.dock.mode!=m.CUT_DOCK)return 760;
 mouse({W-100,364},true);mouse(left);
 if(!m.cutBolt||!m.dock.ready||!m.dock.show||s.mitre[3].any()||s.jointCount!=4)return 761;
 app.clock+=10;frame();shot("brace-cut");
 mouse(left,true);if(!s.mitre[3].any()||s.jointCount!=5||!m.selected(s,3))return 762;
 mouse(saw,true);mouse(start,true);
 if(m.dock.mode||s.jointCount!=6||m.history.cursor!=3||!m.linksPair(s.joints[5],3,0))return 763;
 key('Z');if(s.jointCount!=5||!m.selected(s,3))return 764;
 key('Y');if(s.jointCount!=6)return 765;
 for(int i=2;i<s.jointCount;i++){
  JointSite site;auto c=s.joints[i];
  if(c.kind!=BOLT||!jointSite(s,c,site)||site.area<=0||solidsOverlap(s,c.a,c.b))return 766;
 }
 if(!app.file.encode(s,app.options)||app.file.data.version!=19)return 767;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Braces.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 768;
 }
 puts("Braces: front-view picks, invalid target, preview, cancel, trim, four bolts, undo/redo PASS");
 // Start with an uncut sloping timber. Pick its actual lower end, then
 // open ground well outside its footprint. Position must follow the end.
 key(27);app.options.defaults();app.load(0);s.make(3);s.dims={1.f,.5f};app.enterStudio();
 m.defaults();m.history.clear();m.reset(s);app.buildMode(true);m.chooseMember(s,BEAM);
 app.hidden=app.materialTab=app.meter.info=false;app.fault=nullptr;
 Q q=axisTurn({0,0,1},.83f);V toe={0,.58f,0};
 if(!put(BEAM,2,toe+rotate(q,{1.7f,0,0}),{3.4f,1,.55f},.83f))return 771;
 app.mapChanged(true);app.cam.yaw=.88f;app.cam.tilt=-.21f;app.cam.basis();
 app.cam.p=world({.2f,1.1f,0})-app.cam.d*(4.8f/unit);
 mouse({40,24});
 Point insert={175,164},foot=project(toe),floorPoint=project({-1.25f,0,.2f});
 mouse(insert,true);
 if(m.dock.mode!=m.INSERT_DOCK)return 772;
 mouse(foot,true);
 if(m.dock.source.axis!=-1||m.dock.source.id!=0)return 773;
 mouse(floorPoint);frame();
 if(!m.dock.ready||!m.dock.hover.ground()||s.n!=1||m.history.temp.n!=2)return 774;
 app.clock+=10;frame();shot("insert-floor");
 key(27);if(m.dock.mode||s.n!=1||m.history.cursor)return 775;
 mouse(insert,true);mouse(floorPoint,true);mouse(foot,true);
 if(s.n!=2||!s.mitre[1].any()||s.jointCount||m.history.cursor!=1)return 776;
 key('Z');if(s.n!=1)return 777;
 key('Y');if(s.n!=2)return 778;
 if(!app.file.encode(s,app.options))return 779;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Insert.sbx";int i=0;
  do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 780;
 }
 key('Z');key('9');mouse(foot,true);frame();
 if(!m.selected(s,0))return 781;
 mouse(saw,true);mouse(floorPoint);
 if(!m.dock.ready||!m.dock.hover.ground()||s.mitre[0].any())return 782;
 mouse(floorPoint,true);
 if(!s.mitre[0].any()||s.jointCount)return 783;
 key('Z');key('1');mouse(brace,true);mouse(floorPoint,true);
 if(!m.dock.source.ground())return 784;
 key(27);key('C');mouse(floorPoint,true);
 if(m.dock.mode!=m.SPAN_DOCK||!m.dock.source.ground())return 785;
 key(27);
 puts("Insert: click lower end and ground, cancel, reverse, undo, redo PASS");
 return 0;
}
