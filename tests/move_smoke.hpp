#pragma once
static int moveSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 auto project=[&](V p){return app.cam.project(p,W,Ht);};
 app.options.defaults();app.load(0);app.enterStudio();app.fault=nullptr;
 m.history.clear();m.tools[SLAB]={};m.tools[COLUMN]={};
 mouse({290,28},true);frame();
 if(s.n||s.dims.edge!=1||s.dims.grid!=1||!m.onSurface)return 410;
 key('K');mouse({98,164},true);
 if(!m.framing()||m.brush.member.kind!=COLUMN)return 411;
 mouse({155,530},true);key('0');key(190);key('6');key('3');key(13);
 mouse({155,566},true);key('3');key(190);key('2');key('5');key(13);
 mouse({1200,179},true); // wood
 if(ab(m.meters.x-.63f)>.00001f||ab(m.meters.y-3.25f)>.00001f||m.brush.surface.kind!=2)return 412;
 mouse({98,195},true);frame();
 if(m.brush.member.kind!=SLAB||m.brush.surface.kind!=0)return 413;

 // Hold the button while the slab follows the floor by fractions of a
 // cell on both axes. The only history entry must be on mouse release.
 app.cam.yaw=0;app.cam.tilt=-1.52f;app.cam.basis();app.cam.p=V{0,1,0}-app.cam.d*10;
 float unit=s.dims.unit();
 auto floorAt=[&](float x,float z){return V{x/unit,m.floorPlane,z/unit};};
 int start=m.history.cursor;
 V target={};
 for(int i=0;i<5;i++){
  target=floorAt(-1.367f+.043f*i,.239f-.031f*i);
  mouse(project(target),!i,true);
  if(s.n||m.history.cursor!=start||!m.placingFree||m.amount!=1||m.blocked||m.overflow)return 414;
  auto b=envelope(position(m.plan[0],s.phase),m.inks[0]);
  if(len(b.center-V{0,b.half.y,0}-target)>.00001f)return 415;
 }
 mouse(project(target));frame();
 if(s.n!=1||m.history.cursor!=start+1||len(s.center(0)-V{0,s.halfSize(0).y,0}-target)>.00001f)return 416;
 mouse({98,164},true);frame();
 if(m.brush.member.kind!=COLUMN||m.brush.surface.kind!=2||ab(m.meters.x-.63f)>.00001f||
    ab(m.meters.y-3.25f)>.00001f||ab(m.brush.span.y*unit-3.25f)>.00001f)return 417;
 key('Z');if(s.n||m.history.cursor!=start)return 418;

 // Place two columns and a third obstacle, then Shift-select the first pair.
 V origin[3];
 for(int i=0;i<3;i++){
  V base=floorAt(-2.127f+i*2.15f,.257f);
  mouse(project(base),true,true);frame();
  if(s.n!=i)return 419;
  mouse(project(base));frame();
  if(s.n!=i+1||s.member[i].kind!=COLUMN||s.surface[i].kind!=2)return 440;
  origin[i]=s.center(i);
  if(len(origin[i]-V{0,s.halfSize(i).y,0}-base)>.00001f)return 441;
 }
 key('9');mouse(project(origin[0]),true);
 input.key[16]=true;mouse(project(origin[1]),true);input.key[16]=false;
 if(m.selectionCount(s)!=2||!m.selected(s,0)||!m.selected(s,1))return 442;
 int before=m.history.cursor;
 auto drag=[&](Point to,bool blocked){
  input.key[17]=true;mouse(project(origin[0]),true,true);mouse(to,false,true);
  bool preview=m.movingXZ&&m.blocked==blocked&&m.history.cursor==before;
  mouse(to);input.key[17]=false;frame();
  return preview&&!m.movingXZ;
 };
 // Dragging one bay right would put the second column inside the third.
 if(!drag(project(origin[1]),true)||m.history.cursor!=before||m.selectionCount(s)!=2)return 443;
 for(int i=0;i<3;i++)if(len(s.center(i)-origin[i])>.00001f)return 444;
 Point p=project(origin[0]);
 if(!drag({p.x+15,p.y-12},false)||m.history.cursor!=before+1||m.selectionCount(s)!=2)return 445;
 V shift=s.center(0)-origin[0];
 if(shift.x<.01f||shift.z>-.01f||ab(shift.y)>.00001f||len(shift)>.5f*blockSide||
    len(s.center(1)-origin[1]-shift)>.00001f||len(s.center(2)-origin[2])>.00001f)return 446;
 key('Z');
 for(int i=0;i<3;i++)if(len(s.center(i)-origin[i])>.00001f)return 447;
 puts("Move: metre grid, member memory, smooth slab preview, group Ctrl-drag, obstacle and undo PASS");
 return 0;
}
