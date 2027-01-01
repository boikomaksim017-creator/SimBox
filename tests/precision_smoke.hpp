#pragma once
static int precisionSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](float x,float y,bool press=false,bool hold=false){
  app.mouseX=x;app.mouseY=y;input.click=press;input.hold=hold;frame();
 };
 app.options.defaults();app.load(0);s.make(3);s.dims.edge=s.dims.grid=1;
 app.options.duration=2;app.options.flex=0;app.enterStudio();app.fault=nullptr;
 m.history.clear();m.replace=false;m.onSurface=m.autoHeight=true;m.atHeight=false;m.alignMode=0;
 const float scale=1/s.dims.unit();
 auto world=[&](V xyz){return xyz*scale+V{0,m.floorPlane,0};};
 auto put=[&](int kind,int axis,int mat,V size,V center,const char* name){
  Paint p=palette[mat].paint;p.form=CUBOID;p.span=size*scale;
  p.member.kind=kind;p.member.align(axis);
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);
  Cell cell;
  if(!m.freePosition(s,world(center),p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);formatText(s.name[s.n-1].value,"%s",name);return true;
 };
 // Two identical bays. The right roof is deliberately missing in the
 // packaged example so players can place it with the default slab tool.
 if(!put(SLAB,2,6,{7.2f,.18f,2.4f},{0,.09f,0},"Основание"))return 420;
 if(!put(SLAB,3,0,{3.6f,2.4f,.18f},{1.8f,1.38f,-1.11f},"Задняя стена")||
    !put(SLAB,3,0,{3.6f,2.4f,.18f},{1.8f,1.38f, 1.11f},"Передняя стена")||
    !put(SLAB,1,0,{.18f,2.4f,2.04f},{3.51f,1.38f,0},"Торцевая стена"))return 421;
 for(int row=-1;row<=1;row+=2){
  float z=row*1.055f;
  for(int side=-1;side<=1;side+=2)
   if(!put(COLUMN,2,3,{.29f,2.2f,.29f},{-1.8f+side*1.655f,1.28f,z},"Стойка"))return 422;
  if(!put(BEAM,1,2,{3.6f,.2f,.29f},{-1.8f,2.48f,z},"Ригель"))return 423;
 }
 if(!put(SLAB,3,2,{3.02f,2.2f,.10f},{-1.8f,1.28f,-1.055f},"Перегородка"))return 424;
 if(!put(SLAB,2,0,{3.6f,.18f,2.4f},{-1.8f,2.67f,0},"Левое перекрытие"))return 425;
 int n=s.n;
 if(!app.file.encode(s,app.options)||app.file.data.version!=15)return 426;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Roof.sbx";int i=0;
  do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 427;
 }
 app.file.unpack(s,app.options);app.mapChanged(true);m.chooseMember(s,SLAB);
 app.cam.yaw=-.48f;app.cam.tilt=-.67f;app.cam.basis();
 app.cam.p=world({.15f,1.50f,0})-app.cam.d*5.85f;
 app.clock+=10;app.meter.info=false;app.meter.densityInput=true;mouse(40,29);
 Point seam=app.cam.project(world({0,2.67f,0}),W,Ht);
 mouse(seam.x,seam.y);frame();
 if(app.mapHover!=n-1||!m.aligned||m.amount!=1||m.blocked||m.overflow)return 428;
 V preview=solidCenter(position(m.plan[0],s.phase),m.inks[0]);
 if(len(preview-world({1.8f,2.67f,0}))>.00001f)return 429;
 shot("roof-fit");
 mouse(seam.x,seam.y,true,true);
 if(!m.placingFree||s.n!=n)return 430;
 mouse(seam.x,seam.y);
 if(s.n!=n+1||len(preview-s.center(n))>.00001f)return 431;
 V point;
 for(int i=0;i<n;i++){
  if(solidsOverlap(s,i,n))return 432;
  if(((i>=1&&i<=3)||i==n-1)&&!jointContact(s,i,n,point))return 433;
 }
 // Undo, set a base 1 mm below the caps, and attempt the placement
 // with the mouse. Neither history nor the map may change.
 key('Z');mouse(1340,634,true);mouse(1360,634,true);
 key('2');key(190);key('5');key('7');key('9');key(13);
 if(s.n!=n||!m.atHeight||ab(m.heightM-2.579f)>.00001f)return 434;
 Point inside=app.cam.project(world({1.86f,2.579f,.03f}),W,Ht);
 mouse(inside.x,inside.y,true,true);frame();
 if(!m.blocked||m.overflow||m.obstruction<1||m.obstruction>3)return 435;
 shot("roof-overlap");
 mouse(inside.x,inside.y);
 if(s.n!=n||m.history.cursor)return 436;
 m.atHeight=false;key(27);
 puts("Roof: three walls at 2.58 m, flush edge, mouse commit, undo and 1 mm overlap rejection PASS");
 return 0;
}
