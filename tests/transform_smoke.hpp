#pragma once
static int transformSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 auto project=[&](V p){return app.cam.project(p,W,Ht);};
 app.options.defaults();app.load(0);s.make(3);s.dims={1.f,1.f};app.enterStudio();
 m.history.clear();app.fault=nullptr;app.meter.reset();app.hidden=false;
 float u=s.dims.unit();
 auto world=[&](V p){return p*(1/u)+V{0,m.floorPlane,0};};
 auto put=[&](int kind,int axis,int mat,V mid,V size){
  Paint p=palette[mat].paint;
  p.form=CUBOID;p.span=size*(1/u);p.member.kind=kind;p.member.align(axis);
  if(p.member.profile())p.member.wall=.095f/u;
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);
  Cell cell;
  if(!m.freePosition(s,world(mid),p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);return true;
 };
 if(!put(SLAB,2,0,{0,.17f,0},{6,.34f,3.8f}))return 501;
 for(int i=-1;i<=1;i+=2)
  if(!put(COLUMN,2,2,{i*1.98f,1.02f,0},{.52f,1.36f,.72f}))return 502;
 if(!put(I_BEAM,1,3,{0,3.12f,0},{4.98f,.88f,.64f}))return 503;
 V pivot=s.center(3);
 app.mapChanged(true);app.cam.yaw=-.63f;app.cam.tilt=-.39f;app.cam.basis();
 app.cam.p=pivot-app.cam.d*(7.45f/u)-V{0,.57f/u,0};
 app.clock+=10;app.mouseX=40;app.mouseY=29;key('9');frame();
 mouse(project(pivot),true);
 if(m.selectionCount(s)!=1||!m.selected(s,3))return 504;
 key('J');frame();shot("rotation-handles");
 if(m.handleMode!=m.TURN_TOOL)return 505;
 for(int axis=1;axis<=3;axis++){
  TransformHandles h(app.cam,m,s);
  float phase=h.mark(axis),angle=axis==1?.38f:axis==2?-.23f:.163f;
  Point start=h.grip(axis),end=h.ring(axis,phase+angle);
  mouse(start,true,true);
  if(!m.transform.active||m.transform.axis!=axis)return 506;
  mouse(end,false,true);
  if(m.blocked||ab(m.transform.angle-angle)>.001f||!m.showTransform()||m.history.cursor!=axis-1)return 507;
  if(axis==3){
   input.key[16]=true;mouse(end,false,true);
   if(ab(m.transform.angle-TransformHandles::tau/24)>.0001f)return 508;
   input.key[16]=false;
  }
  mouse(end);
  if(m.history.cursor!=axis||m.transform.active||!m.selected(s,3))return 509;
 }
 if(!app.file.encode(s,app.options)||app.file.data.version!=16)return 510;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Rotation.sbx";int i=0;
  do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 511;
 }
 // Use the on-screen Size button, then grab the positive local X face.
 mouse({116,638},true);frame();shot("resize-handles");
 if(m.handleMode!=m.SIZE_TOOL)return 512;
 TransformHandles h(app.cam,m,s);
 Point grip=h.grip(1);
 V dir=h.frame.direction(1),span=s.span[3];
 V fixed=pivot-dir*(span.x*.5f);
 mouse(grip,true,true);
 if(!m.transform.active||m.transform.axis!=1)return 513;
 Point end=project(pivot+dir*(m.gripPosition+.53f/u));
 mouse(end,false,true);
 if(m.blocked||!m.showTransform()||len(s.span[3]-span)>.00001f)return 514;
 mouse(end);
 if(m.history.cursor!=4||len(s.center(3)-dir*(s.span[3].x*.5f)-fixed)>.0001f||
    ab(s.span[3].x-span.x-.53f/u)>.0001f||s.span[3].y!=span.y)return 515;
 key('Z');frame();
 if(m.handleMode!=m.SIZE_TOOL||len(s.span[3]-span)>.00001f)return 516;
 mouse(grip,true,true);mouse(end,false,true);key(27);mouse(end);
 if(!app.building||m.transform.active||m.history.cursor!=3||len(s.span[3]-span)>.00001f)return 517;
 key('G');frame();
 if(m.handleMode||!m.selected(s,3))return 518;
 // The numeric angle acts on the whole group, using its shared pivot.
 input.key[16]=true;mouse(project(s.center(1)),true);input.key[16]=false;
 if(m.selectionCount(s)!=2)return 519;
 key('J');frame();
 V apart=s.center(3)-s.center(1);
 mouse({W-92,365},true);
 if(app.field.real!=&m.degrees)return 520;
 key(189);key('1');key('7');key(190);key('5');key(13);
 if(ab(m.degrees+17.5f)>.001f)return 521;
 mouse({W-162,402},true);frame();
 V expected=rotate(axisTurn({0,1,0},m.degrees*TransformHandles::tau/360),apart);
 if(len(s.center(3)-s.center(1)-expected)>.0001f||m.history.cursor!=4)return 522;
 key('Z');frame();
 if(m.selectionCount(s)!=2||len(s.center(3)-s.center(1)-apart)>.0001f)return 523;
 // Dragging a column through the slab must be rejected as one operation.
 key('G');mouse(project(s.center(1)),true);key('N');frame();
 TransformHandles post(app.cam,m,s);
 V pos=s.center(1),size=s.span[1];
 mouse(post.grip(-2),true,true);
 if(!m.transform.active||m.transform.axis!=-2)return 524;
 Point down=project(pos-V{0,m.gripPosition+.15f/u,0});
 mouse(down,false,true);
 if(!m.blocked||!m.transform.error||m.obstruction!=0)return 525;
 mouse(down);
 if(m.history.cursor!=3||len(s.span[1]-size)>.00001f||len(s.center(1)-pos)>.00001f)return 526;
 puts("Transform handles: drag three rings, Shift snap, local stretch, undo, Esc and SBX16 PASS");
 return 0;
}
