#pragma once
static int inspectSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto pickObject=[&](int i){
  Point point=app.cam.project(s.center(i),W,Ht);
  click(int(point.x),int(point.y));
 };
 auto enterNumber=[&](int y,const char* value){
  click(1340,y);
  while(*value){
   char c=*value++;key(c=='-'?189:c=='.'?190:c);
  }
  key(13);
 };
 app.options.defaults();app.load(0);s.make(3);s.dims.edge=1;app.enterStudio();
 m.history.clear();m.slice=false;app.fault=nullptr;
 // A floor and two parallel spans. The front beam is 21 cm too high.
 auto put=[&](int kind,V base,V size){
  m.chooseMember(s,kind);
  Paint p=m.brush;p.span=size*(1/s.dims.unit());
  p.kg=densities[p.surface.kind]*paintVolume(p,s.dims.edge);
  V center=base*(1/s.dims.unit());center.y+=p.span.y*.5f+(pitch-blockSide)*.5f;
  Cell cell;
  if(!m.freePosition(s,center,p,cell)||m.colliding(s,cell,p)>=0)return false;
  m.append(s,cell,p);return true;
 };
 if(!put(SLAB,{0,0,0},{7,.18f,4.2f}))return 390;
 for(int row=-1;row<=1;row+=2){
  for(int side=-1;side<=1;side+=2)
   if(!put(COLUMN,{side*2.7f,.18f,row*1.5f},{.48f,3,.48f}))return 391;
  if(!put(I_BEAM,{0,row<0?3.18f:3.39f,row*1.5f},{6.4f,.60f,.36f}))return 392;
 }
 constexpr int rear=3,front=6;
 app.mapChanged(true);app.cam.yaw=-.24f;app.cam.tilt=-.41f;app.cam.basis();
 app.cam.p=V{0,1.8f,0}-app.cam.d*10.f;
 app.clock+=10;app.mouseX=40;app.mouseY=29;key('9');frame();
 pickObject(front);
 if(m.selectionCount(s)!=1||!m.selected(s,front))return 393;
 click(1202,242);frame();
 auto& edit=m.itemEdit;
 if(!edit.open||edit.id!=front)return 394;
 click(1220,132);
 for(auto c:u"Ригель А")if(c)input.character(c);
 frame();enterNumber(240,"-0.15");
 if(!edit.open||edit.name.length()!=15||ab(edit.location.x+.15f)>.00001f)return 395;
 shot("object-inspector");
 click(1330,174);click(1308,217);frame(); // wood
 if(!edit.material||edit.ink.surface.kind!=2||s.surface[front].kind!=3)return 396;
 shot("object-material");
 // A centimetre inside the columns must block the whole edit, including
 // material and name, until the player corrects the position.
 click(1190,174);enterNumber(274,"3.17");click(1320,633);
 if(!edit.open||edit.collision<0||m.history.cursor||s.surface[front].kind!=3||
    s.name[front].length()||ab(m.objectPosition(s,front).y-3.39f)>.00001f)return 397;
 enterNumber(274,"3.39");click(1320,633);frame();
 if(edit.open||m.history.cursor!=1||s.surface[front].kind!=2||
    s.name[front].length()!=15||ab(m.objectPosition(s,front).x+.15f)>.00001f)return 398;
 key(13);frame();if(!edit.open||edit.id!=front)return 399;
 enterNumber(240,"0");key(27);frame();
 if(edit.open||m.history.cursor!=1||ab(m.objectPosition(s,front).x+.15f)>.00001f)return 400;
 // The last Shift-click sets the reference. Exact contact with both
 // columns is valid and the group move is a separate undo step.
 input.key[16]=true;pickObject(rear);input.key[16]=false;frame();
 if(m.selectionCount(s)!=2||m.reference!=rear+1)return 401;
 click(1365,332);frame();
 if(m.history.cursor!=2||ab(m.objectPosition(s,front).y-3.18f)>.00001f||
    solidsOverlap(s,front,4)||solidsOverlap(s,front,5))return 402;
 key('Z');
 if(ab(m.objectPosition(s,front).y-3.39f)>.00001f||s.surface[front].kind!=2)return 403;
 key('Z');
 if(s.name[front].length()||s.surface[front].kind!=3||ab(m.objectPosition(s,front).x)>.00001f)return 404;
 puts("Inspector: Cyrillic name, signed coordinates, material, collision rejection, Shift alignment and undo PASS");
 return 0;
}
