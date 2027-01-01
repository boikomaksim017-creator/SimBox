#pragma once
static int gizmoSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 auto project=[&](V p){return app.cam.project(p,W,Ht);};
 app.options.defaults();app.load(0);s.make(3);s.dims.edge=1;app.enterStudio();
 m.history.clear();app.fault=nullptr;app.meter.info=false;
 // Two steel uprights on a timber deck. All three are off the legacy grid.
 auto put=[&](int kind,V base,V size){
  Paint p=palette[kind==SLAB?2:3].paint;
  float unit=s.dims.unit();
  p.form=CUBOID;p.span=size*(1/unit);p.member.kind=kind;p.member.align(2);
  if(p.member.profile())p.member.wall=.088f/unit;
  p.kg=densities[p.surface.kind]*paintVolume(p,s.dims.edge);
  V center=base*(1/unit);center.y+=p.span.y*.5f+m.floorPlane;
  Cell cell;
  if(!m.freePosition(s,center,p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);return true;
 };
 if(!put(SLAB,{.17f,0,-.12f},{6,.42f,4.2f}))return 460;
 for(int side=-1;side<=1;side+=2)
  if(!put(I_BEAM,{.17f+side*2.33f,.42f,-.12f},{.78f,3.2f,.56f}))return 461;
 V deck=s.center(0),a=s.center(1),b=s.center(2),pivot=(a+b)*.5f;
 Paint section=s.paint(1);
 app.mapChanged(true);app.cam.yaw=-.52f;app.cam.tilt=-.35f;app.cam.basis();
 app.cam.p=pivot-app.cam.d*6.f-V{0,.24f,0};
 app.clock+=10;app.mouseX=40;app.mouseY=29;key('9');frame();
 mouse(project(a),true);input.key[16]=true;mouse(project(b),true);input.key[16]=false;
 mouse({40,29});
 auto selected=[&](){return m.selectionCount(s)==2&&m.selected(s,1)&&m.selected(s,2);};
 if(!selected())return 462;
 Point origin=project(pivot),tips[3];
 for(int i=0;i<3;i++){
  Point p=tips[i]=app.handlePoint(i+1);
  if(!(p.x>247&&p.x<W-315&&p.y>165&&p.y<Ht-122))return 463;
  if(ab(p.x-origin.x)+ab(p.y-origin.y)<20)return 464;
  for(int j=0;j<i;j++)if(ab(p.x-tips[j].x)+ab(p.y-tips[j].y)<20)return 465;
 }
 shot("group-handles");
 // Grabbing and releasing either horizontal arrow without a drag must
 // leave the pair selected, without a new history entry.
 for(int i=0;i<3;i+=2){
  mouse(tips[i],true,true);
  if(!m.movingXZ||m.moveAxis!=i+1)return 475;
  mouse(tips[i]);
  if(m.movingXZ||m.history.cursor||!selected())return 476;
 }

 // Recover the Y tip in world space so perspective and arrow length
 // do not introduce a fixed screen-pixel approximation into the drag.
 Point up=tips[1];
 V ray=app.cam.ray(up.x,up.y,W,Ht);
 V tip=app.cam.p+ray*((pivot.z-app.cam.p.z)/ray.z);
 if(tip.y<=pivot.y||ab(tip.x-pivot.x)>.0001f)return 466;
 V lift={0,.6f,0};
 mouse(up,true,true);
 if(!m.movingXZ||m.moveAxis!=2||!selected())return 467;
 mouse(project(tip+lift),false,true);
 if(!m.movingXZ||m.blocked||m.history.cursor||len(m.moveDelta-lift)>.0001f)return 468;
 mouse(project(tip+lift));frame();
 if(m.movingXZ||!selected()||m.history.cursor!=1||len(s.center(0)-deck)>.00001f||
    len(s.center(1)-a-lift)>.0001f||len(s.center(2)-b-lift)>.0001f)return 469;
 key('R');frame();
 if(!selected()||m.history.cursor!=2||len(s.center(0)-deck)>.00001f)return 470;
 V span=s.center(2)-s.center(1);
 if(len((s.center(1)+s.center(2))*.5f-pivot-lift)>.0001f||ab(span.x)>.0001f||
    ab(span.y)>.0001f||ab(ab(span.z)-len(b-a))>.0001f)return 471;
 if(ab(s.span[1].x-section.span.z)>.00001f||ab(s.span[1].z-section.span.x)>.00001f||
    s.member[1].axis()!=2||axisIndex(s.member[1].u)!=3||solidsOverlap(s,1,2))return 472;
 key('Z');
 if(!selected()||len(s.center(1)-a-lift)>.0001f||len(s.center(2)-b-lift)>.0001f||s.member[1]!=section.member)return 473;
 key('Z');
 if(!selected()||len(s.center(1)-a)>.00001f||len(s.center(2)-b)>.00001f||m.history.cursor)return 474;
 puts("Group handles: three screen axes, Y lift, quarter turn around group centre and undo PASS");
 return 0;
}
