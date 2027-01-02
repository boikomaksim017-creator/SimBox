#pragma once
#include "graphics.hpp"
#include "impact_audio.hpp"
#include "bake_job.hpp"
#include "video.hpp"
#include "alembic.hpp"
#include "pavilion.hpp"
#include "heatmap.hpp"
constexpr u32 orange=0xff812d,muted=0xb3bfcd,white=0xf5f7fb,panel=0xf7161c24,
 border=0x343e4a,well=0x27313d,inactive=0x7d8b9b;
static const char* sceneName(int i){return i==0?"Стена":i==1?"Башня":i==2?"Арочный мост":i==4?"Панельный дом":"Моя карта";}
static const char* backend(int i){return i==1?"OpenCL":i==2?"CUDA":"CPU";}
struct Input {
 float x,y,dx,dy,wheel;bool click,hold,right,key[256],press[256];
 int ordered[48],amount;bool blurred;
 int chars[48],typed;
 void character(int c){
  if(typed<48&&((c>=32&&c<=126)||(c>=1040&&c<=1103)||c==1025||c==1105))chars[typed++]=c;
 }
 void set(int c,bool down){
  if(c>=96&&c<=105)c=c-96+'0';
  if(c<=0||c>=256)return;
  if(down&&!key[c])press[c]=true;key[c]=down;
  if(down&&amount<48)ordered[amount++]=c;
 }
 void reset(){blurred=false;typed=amount=0;click=false;dx=dy=wheel=0;memset(press,0,sizeof(press));}
 void blur(){memset(this,0,sizeof(Input));blurred=true;}
} input;
static bool hover(float x,float y,float w,float h){return input.x>=x&&input.x<x+w&&input.y>=y&&input.y<y+h;}
static bool clicked(float x,float y,float w,float h){return input.click&&hover(x,y,w,h);}
static bool btn(float x,float y,float w,float h,const char* t,int style=0,float size=15){
 bool hot=hover(x,y,w,h);
 u32 bg=style==2?(hot?0xffa45a:orange):style==1?(hot?0x5c3a23:0x493122):hot?0x3c4958:well;
 box(x,y,w,h,bg);label(x+w/2,y+h/2,t,size,style==2?0x151b21:style==1?orange:white,1);
 return hot&&input.click;
}
static void cube(float x,float y,float a,u32 c){
 Point p[]={{x,y-a},{x+.89f*a,y-.51f*a},{x+.89f*a,y+.51f*a},{x,y+a},{x-.89f*a,y+.51f*a},{x-.89f*a,y-.51f*a}};
 for(int j=0;j<6;j++){Point t=p[(j+1)%6];line(p[j].x,p[j].y,t.x,t.y,2.4f,c);
  if(j%2)line(p[j].x,p[j].y,x,y,2.2f,c);}
}
static void thumb(float x,float y,int k){
 box(x,y,66,50,0x10161e);
 int cols=k==0?8:k==1?5:k==4?10:12,rows=k==0?5:k==1||k==4?8:6;
 float s=k==2?4.f:5.f;
 for(int i=cols-1;i>=0;i--)for(int j=0;j<rows;j++){
  if(k==2&&(i%4==1||i%4==2)&&j<3)continue;
  float l=x+32+(i-cols*.5f)*s-3,t=y+24+(rows*.5f-1-j)*s+(cols*.5f-i)*.56f;
  u32 c=(i+j)%3==0?0xc1ac96:0xd9c8b3;
  rect(l,t,s-.4f,s-.38f,c);
  if(k==4&&j%2&&i%3!=1)rect(l+.6f,t+.2f,s-1.6f,s-1,0x5892aa);
  if(j==rows-1){
   tri({l,t},{l+s,t},{l+7,t-4},0xf4e8d1);tri({l+s,t},{l+7,t-4},{l+s+7,t-4},0xf4e8d1);
  }
  if(i==cols-1||k==2&&(i%4==0&&j<3)){
   tri({l+s,t},{l+s+7,t-4},{l+s,t+s},0x887968);
   tri({l+s+7,t-4},{l+s+7,t+s-4},{l+s,t+s},0x887968);
  }
 }
}
static float sphereEntry(V a,V d,float radius){
 float along=dot(a,d),h=radius*radius-dot(a-d*along,a-d*along);
 if(h<0||along>root(h))return 1.e9f;
 return maxv(0.f,-along-root(h));
}
// Ray in body coordinates, with origin at the centre of mass. Also return
// the dominant cell direction for placing a neighbour on a curved face.
static float solidEntry(V a,V d,int form,int& axis,int& sign,float half,V bar={}){
 V normal={0,1,0};
 float near=0,far=300;
 if(form==SPHERE){
  near=sphereEntry(a,d,half);normal=a+d*near;
 }else{
  auto plane=[&](V n,float h){
   float speed=dot(n,d),gap=h-dot(n,a);
   if(ab(speed)<1.e-7f){if(gap<0)far=-1;return;}
   if(speed>0)far=minv(far,gap/speed);
   else if(gap/speed>near){near=gap/speed;normal=n;}
  };
  if(form==PRISM_X){a={a.z,a.y,a.x};d={d.z,d.y,d.x};}
    V h=form==CUBOID?bar:V{half,half,half};
  plane({0,0,1},h.z);plane({0,0,-1},h.z);
  if(prismForm(form)){
   plane({0,-1,0},2*half/3);plane({2,1,0},4*half/3);plane({-2,1,0},4*half/3);
   if(form==PRISM_X)normal={normal.z,normal.y,normal.x};
  }else{
   plane({1,0,0},h.x);plane({-1,0,0},h.x);
   plane({0,1,0},h.y);plane({0,-1,0},h.y);
  }
 }
 axis=ab(normal.y)>=maxv(ab(normal.x),ab(normal.z))?1:ab(normal.x)>ab(normal.z)?0:2;
 sign=(axis==0?normal.x:axis==1?normal.y:normal.z)<0?-1:1;
 return near<=far?near:1.e9f;
}
static float mitreEntry(V eye,V ray,Paint p,int& axis,int& sign){
 p.orientation={};V normal={};float t=1.e9f;
 auto hull=MitreHull::box(p,{p.centroid()*(-1.f),p.span*.5f});
 if(!hull.ray(eye,ray,t,normal))return 1.e9f;
 int face=0;
 for(int k=1;k<6;k++)if(dot(normal,hull.normal[k])>dot(normal,hull.normal[face]))face=k;
 axis=face/2;sign=face%2?1:-1;return t;
}
static float profileEntry(V eye,V ray,const Profile& g,int& axis,int& sign,int* part=nullptr){
 float best=1.e9f;
 for(int k=0;k<g.count;k++){
  int a,s;
  const auto& b=g.boxes[k];
  float t=solidEntry(eye-b.center,ray,CUBOID,a,s,0,b.half);
  if(t<best){best=t;axis=a;sign=s;if(part)*part=k;}
 }
 return best;
}
static int pick(Pose* ps,int n,V p,V dir,const Scene* scene=nullptr,float* distance=nullptr,int slice=-1,bool seamless=false,const ShardWorld* shards=nullptr,double time=0){
 float best=300;int found=-1;
 for(int i=0;i<n;++i){
  if(shards&&shards->replaced(i,time))continue;
  if(slice>=0&&scene&&scene->center(i).y-envelope(scene->home[i],scene->paint(i)).half.y>=(slice+1)*pitch)continue;
  Q q=ps[i].q;q.w=-q.w;int axis,sign,form=scene?scene->form[i]:0;
  V eye=rotate(q,p-ps[i].p),ray=rotate(q,dir);
  float t=scene&&scene->mitre[i].any()?mitreEntry(eye,ray,scene->paint(i),axis,sign):
    scene&&scene->member[i].profile()?profileEntry(eye,ray,scene->paint(i).profile(),axis,sign):
    solidEntry(eye,ray,form,axis,sign,seamless&&!form&&(!scene||!scene->shifted(i))?.3f:(scene?scene->side(i):blockSide)*.5f,scene?scene->halfSize(i):V{});
  if(t<best){best=t;found=i;}
 }
 if(shards)for(int j=0;j<shards->track.visible;j++){
  const auto& v=shards->track.view[j];auto& part=shards->parts[v.id];
  Q q=unturn(v.pose.q);int axis,sign;
  float t=solidEntry(rotate(q,p-v.pose.p),rotate(q,dir),CUBOID,axis,sign,0,part.half);
  if(t<best){best=t;found=part.owner;}
 }
 if(distance)*distance=best;
 return found;
}
// Intersect the two actual triangles of each drawn face when scrubbing.
static int pickNodes(const NodeShape* cells,int count,V eye,V ray,const ShardWorld* debris=nullptr,float* distance=nullptr){
 float best=150;int found=-1;
 for(int i=0;i<count;i++){
  const auto& cell=cells[i];
  if(cell.broken&NodeShape::rubble){
   if(debris)continue;
   for(V c:cell.p){
    V t=c-eye;float d=dot(t,ray);
    if(d>0&&d<best&&len(t-ray*d)<NodeLattice::chip*1.35f){best=d;found=i;}
   }
   continue;
  }
  auto hit=[&](V a,V b,V c){
   V e=b-a,f=c-a,p=cross(ray,f),r=eye-a;float det=dot(p,e);
   if(ab(det)<1.e-8f)return;
   float x=dot(p,r)/det;if(x<0||x>1)return;
   V q=cross(r,e);float y=dot(q,ray)/det;if(y<0||x+y>1)return;
   float t=dot(q,f)/det;if(t>0&&t<best){best=t;found=i;}
  };
  for(int axis=0;axis<3;axis++)for(int side=0;side<2;side++){
   int u=1<<((axis+2)%3),v=1<<((axis+1)%3);
   int a=side?(1<<axis):u;
   hit(cell.p[a],cell.p[a^u],cell.p[a^u^v]);
   hit(cell.p[a],cell.p[a^u^v],cell.p[a^v]);
  }
 }
 if(debris)for(int j=0;j<debris->track.visible;j++){
  auto& v=debris->track.view[j];auto& part=debris->parts[v.id];
  Q q=v.pose.q;q.w=-q.w;V a=rotate(q,eye-v.pose.p),d=rotate(q,ray);
  float near=0,far=best;
  for(int k=0;k<3;k++){
   float b=k==0?a.x:k==1?a.y:a.z,u=k==0?d.x:k==1?d.y:d.z;
   float h=k==0?part.half.x:k==1?part.half.y:part.half.z;
   if(ab(u)<1.e-7f){if(ab(b)>h)far=-1;continue;}
   float l=(-h-b)/u,r=(h-b)/u;
   near=maxv(near,minv(l,r));far=minv(far,maxv(l,r));
  }
  if(near<=far&&near<best){best=near;found=part.owner;}
 }
 if(distance)*distance=best;
 return found;
}
enum Mode{EDIT,BAKE,PLAYBACK};
static bool closeX(float x,float y){
 bool hot=hover(x,y,30,30);u32 c=hot?white:muted;
 if(hot)box(x,y,30,30,0x394659);
 line(x+9,y+9,x+21,y+21,1.8f,c);line(x+21,y+9,x+9,y+21,1.8f,c);
 return hot&&input.click;
}
struct Application {
 Recovery recovery;BakeJob job;
 Movie video;
 abc::Export alembic;bool blender;
 enum ExportStep {CLOSED,SETUP,WRITING,DONE,VIDEO_ERROR};
 ExportStep exporting;
 int resolution,frameRate;
 bool replaySound()const{return options.detail.sound&&(options.nodes||sim.lattice.debris.log.count>0);}
 void videoPanel(int w,int h);
 void showVideo(){blender=false;playing=scrub=false;audio.pause();exporting=SETUP;notice=nullptr;}
 void closeVideo(){
  alembic.cancel();video.cancel();if(renderer.offscreen)renderer.releaseTarget();
  exporting=CLOSED;
 }
 bool offer,replaceSave;
 const char* fault;
 void recoverPanel();
 void resumeRun();
 void bootRecovery(){
  offer=recovery.inspect();
  if(recovery.warning)fault="Не удалось проверить автосохранение";
 }
 void checkpoint(){
  if(!recovery.save(sim,file,scene,options)){
   recovery.warning=true;recovery.savedAt=seconds();
   fault="Автосохранение не удалось. Проверьте место и права на запись";
  }
 }
 void faultBanner(){
  if(!fault)return;
  float w=width(fault,14)+71,x=(W-w)*.5f,y=building&&mode==EDIT?169.f:69.f;
  box(x,y,w,42,0xff381f22);label(x+16,y+21,fault,14,0xffba91);
  if(closeX(x+w-37,y+6)){fault=nullptr;input.click=false;}
 }
 void endSession(){
  if(job.live){job.command.set(BakeJob::CANCEL);job.join();}
  if(mode==BAKE&&started&&sim.busy&&!measure&&recovery.enabled&&
     (!recovery.pending||recovery.last.scan!=int(sim.scanning)||recovery.last.tick!=sim.tick))checkpoint();
  closeVideo();audio.shutdown();sim.stop();
 }
 enum Problem {NO_ISSUE,BAKE_ISSUE,READ_ISSUE};
 Problem issue;const char* reason;int failedFrame;
 struct {bool open;Atmosphere draft;float drag;} environment;
 void airPanel(int w,int h);
 struct Workshop {
  int page,slot,rgb[3];bool typing,replace,recalculate;
  Recipe recipe;Limits limits;Event shot;const char* error;
 } workshop;
 void openWorkshop(int page);
 void readRecipe(int slot);
 void useRecipe(int slot);
 void workshopPanel(int w,int h);
 void materialsPanel(float x,float y);
 void limitsPanel(float x,float y);
 void ballPanel(float x,float y);
 void syncTools();
 void finishWorkshop();


 MapEditor map;MapFile file;void* owner;
 struct Numeric {
  float* real;int* whole;float low,high,step,initial;
  char buf[16];int count;bool changed,drag;
  bool active()const{return real||whole;}
  void set(float v){
   v=clamp(v,low,high);
   if(whole)*whole=int(v+.5f);else *real=v;
  }
  float get()const{return whole?float(*whole):*real;}
  void finish(bool apply){
   if(!active())return;
   if(apply&&changed&&count){
    double v=0,factor=0;bool negative=buf[0]=='-';
    for(int k=negative;k<count;k++){
     if(buf[k]=='.')factor=.1;
     else if(factor){v+=(buf[k]-'0')*factor;factor*=.1;}
     else v=v*10+(buf[k]-'0');
    }
    if(count>int(negative))set(float(negative?-v:v));
   }
   if(!apply&&drag)set(initial);
   *this={};
  }
  void type(int c){
   if(c==8||c==46){
    if(!changed||c==46)count=0;
    else if(count)count--;
   }else if((c==189||c==109)&&low<0&&!count){
    buf[count++]='-';
   }else if(c==190||c==188||c==110||c==191){
    if(whole||count>=10)return;
    for(int j=0;j<count;j++)if(buf[j]=='.')return;
    if(!count||(count==1&&buf[0]=='-'))buf[count++]='0';
    buf[count++]='.';
   }else if(c>='0'&&c<='9'&&count<11)buf[count++]=char(c);
   else return;
   changed=true;buf[count]=0;
  }
 } field;
 void editDigits(){
  if(!field.active())return;
  auto& p=input.press;
  float before=field.get();
  if(p['A']&&input.key[17]){field.count=0;field.changed=false;p['A']=false;return;}
  if(input.blurred||p[27]){
   bool density=field.real==&meter.rho;
   field.finish(false);p[27]=false;
   if(density)map.brush.kg=meter.rho*paintVolume(map.brush,scene.dims.edge);
   return;
  }
  if(input.amount){
   for(int i=0;i<input.amount;i++)field.type(input.ordered[i]);
  }else for(int c=1;c<256;c++)if(p[c])field.type(c);
  if(input.hold&&!input.click&&!field.changed&&ab(input.x-dragX)>=4)field.drag=true;
  if(field.drag)field.set(field.initial+field.step*int((input.x-dragX)*.3f)*(input.key[16]?10:1));
  bool done=p[13]||p[9]||input.click||input.right||input.wheel||p[32]||(input.key[17]&&(p['S']||p['O']||p['Z']||p['Y']))||(field.drag&&!input.hold);
  if(!input.key[17]){
   bool bake=p[32];memset(p,0,sizeof(input.press));p[32]=bake;
  }
  float* real=field.real;int* whole=field.whole;
  if(done)field.finish(true);
  if(environment.open||workshop.page)return;
  if(real==&meter.rho)map.brush.kg=clamp(meter.rho*paintVolume(map.brush,scene.dims.edge),.000001f,1.e9f);
  if(real==&meter.draft.edge||real==&meter.draft.grid)return;
  if(before!=(real?*real:float(*whole))){
   modified=true;sim.estimate=0;
   if(!building)map.dirty=true;
   options.rate=minv(options.hz,options.rate);
  }
 }
 bool closing;
 void requestClose(){
  if(job.live){job.closeRequested=true;job.command.set(BakeJob::CLOSE);return;}
  field.finish(true);
  if(mode==BAKE&&started&&sim.busy&&!measure&&recovery.enabled){
   checkpoint();
   // If the disk is full, keep the process alive. Esc cancels the bake
   // explicitly and still leaves the last successful checkpoint intact.
   if(recovery.warning)return;
  }
  if(map.dirty){closing=true;notice=nullptr;input.blur();}else quit=true;
 }
 void closePanel();
 bool building;int mapHover;double confirmUntil;int confirmSlot;
 void studioFrame(int w,int h,double dt);
 void studioUI();
 void objectFrame(int w,int h);
 void partPointer(int hit);
 void buildMode(bool parts);
 void continuousPointer(V ray,int hit,int axis,int side,float distance);

 struct Instruments {
  bool ruler,info,dialog,keepDensity,densityInput,loads,canLoad;
  int locked,focus;
  int points;
  V a,b;
  Dimensions draft;
  float rho;
  void reset(){points=0;ruler=dialog=loads=false;locked=focus=-1;}
 } meter;
 void loadPanel(int hoverId,bool canvas);
 void instruments();
 bool overInstruments()const;
 void setForm(int shape);
 void setMaterial(int kind);
 void studioPointer();
 void screenSelect();
 V selectionCenter();
 Point handlePoint(int axis);
 void drawHandles();
 void dockPointer();
 void drawDock();
 int handleHit();
 void drawSelection();
 void selectionPanel();
 MapEditor::Extension extension;
 bool showingExtension;
 void extendButton(float x,float y,float w,float h);
 void drawExtension();
 struct FastenerEdit {
  bool open;
  int a,b,index,kind,axis,u,v;
  float limit;
  // Keep the two tabs independent. In particular a centred bolt (50,50)
  // must never turn into two invalid face numbers on the flexible tab.
  int faceA,faceB,slack,alternate;
  HingeStop stop;bool tune;
  struct Anchor {
   float u,v;
   int part;
   bool picked;
   TetherPoint point()const{
    if(!picked&&u==50&&v==50)return {};
    return TetherPoint::at(rounded(u*100),rounded(v*100),part);
   }
   void read(TetherPoint p){u=p.u()*.01f;v=p.v()*.01f;part=p.part();picked=p.manual();}
  } anchors[2];
  int activeEnd,dragEnd;
  int resolved(const Scene& scene,int end)const{
   int i=end?b:a,j=end?a:b;
   Paint p=scene.paint(i);
   V d=scene.paint(j).stock(scene.home[j])-p.stock(scene.home[i]);
   return tetherFace(p,d,end?faceB:faceA);
  }
  void pinFaces(const Scene& scene){
   if(!faceA&&anchors[0].point().manual())faceA=resolved(scene,0);
   if(!faceB&&anchors[1].point().manual())faceB=resolved(scene,1);
  }
  bool point()const{return pointJoint(kind);}
  bool flexible()const{return tetherJoint(kind);}
  void switchTab(){int prev=kind;kind=alternate;alternate=prev;}
  Connection draft()const{
   Connection c={a,b,limit,byte(kind)};
   if(flexible()){
    c.u=faceA;c.v=faceB;c.axis=slack;
    c.pointA=anchors[0].point();c.pointB=anchors[1].point();
   }else if(kind!=WELD){
    c.u=point()?u:50;c.v=point()?v:50;c.axis=kind==HINGE?axis:2;if(kind==HINGE)c.stop=stop;
   }
   return c;
  }
  void read(const Scene& scene,int k){
   auto c=scene.joints[k];
   stop=c.stop;tune=false;a=c.a;b=c.b;index=k;limit=c.limit;kind=c.kind;
   u=point()?c.u:50;v=point()?c.v:50;axis=kind==HINGE?c.axis:2;
   faceA=flexible()?c.u:0;faceB=flexible()?c.v:0;slack=flexible()?c.axis:0;
   anchors[0].read(c.pointA);anchors[1].read(c.pointB);dragEnd=0;
   alternate=flexible()?BOLT:ROPE;
  }
  bool another(const Scene& scene);
 } fastener;
 void tetherPointer();
 void anchorControls(float x,float y,float w);
 bool tetherControls(float x,float y,const bool* installed);
 bool contactControls(float x,float y,const bool* installed);
 void fastenerPanel(int links);
 void fastenerPreview();
 void connectionOverlay(bool replay);
 int shownJoint;
 bool materialTab;
 void mapFocus(bool top=false);
 void mapChanged(bool focus=false);
 void changeTool(int tool);
 void fileCommand(bool save,bool quick);
 void enterStudio();
 ImpactAudio audio;
 Renderer renderer;Simulation sim;Scene scene,design;bool segmented;Options options;Pose poses[MAX_N];NodeShape recorded[MAX_N];Probe readings[MAX_N];bool wires;
 Camera cam;Mode mode;int tool,selected,eventIndex,tab,speedIndex,focusFlight,dragItem,item,threads;
 bool showMass,playing,scrub,hidden,quit,measure,started,modified,firstReplayFrame;double t,clock,noticeUntil;
 const char* notice;float dragX,startValue;Event brush;
 float mouseX,mouseY;int widthPx,heightPx;
 void notify(const char* msg){notice=msg;noticeUntil=clock+4;}
 // During playback IDs, picks, geometry, export and cache poses must
 // all use the same expanded scene. Never save those IDs into a map.
 const Scene& mapScene()const{return segmented?design:scene;}
 void restoreDesign(){
  if(segmented){scene=design;segmented=false;}
 }
 void modelButton(float x,float y,float w,float h){
  if(!options.flex)return;
  if(btn(x,y,w,h,options.waves()?"Волновая":"Классика",options.waves(),13)){
   map.history.mark(scene,&options);
   options.flex^=2;
   map.dirty=true;sim.estimate=0;
   notify(options.waves()?"Волновое разрушение • более долгий расчёт":"Классическое разрушение 0.27");
  }
 }
 void toggleFlex(){
  map.history.mark(scene,&options);
  options.flex=!options.flex;map.dirty=true;sim.estimate=0;
  notify(options.flex?"Каркас может гнуться и ломаться":"Каркас из жёстких деталей");
 }
 // Keep the cube law on the scene. The active brush and existing masses
 // must survive a change of solver, including Undo from the map editor.
 void cubePhysics(int realistic){
  if(!options.nodes&&options.realisticCubes==realistic)return;
  map.history.mark(scene,&options);
  options.nodes=false;options.impact.enabled=0;showImpact=false;
  options.realisticCubes=realistic;
  map.dirty=true;sim.estimate=0;
  notify(realistic?"Блоки    /    Реалистичная физика кубов":"Блоки    /    Упрощённая физика кубов");
 }
 void enableNodes(int impact){
  if(scene.hasFasteners()){notify("Для крепежа нужна модель «Блоки»");return;}
  if(options.realisticCubes){
   map.history.mark(scene,&options);
   notify("Включены узлы. Для физики кубов выберите «Блоки»");
  }
  options.realisticCubes=0;options.flex=0;
  options.nodes=true;options.impact.enabled=impact;showImpact=impact!=0;
  options.device=0;options.video=false;modified=true;
 }
 void cubePhysicsButtons(float x,float y,float w,float h){
  float half=(w-6)*.5f;
  if(btn(x,y,half,h,"Упрощённая",!options.nodes&&!options.realisticCubes,13))cubePhysics(0);
  if(btn(x+half+6,y,half,h,"Реалистичная",options.realisticCubes,13))cubePhysics(1);
 }
 void edit(){
  if(job.live){job.closeRequested=false;job.command.set(BakeJob::CANCEL);return;}
  heat.reset();
  restoreDesign();
  issue=NO_ISSUE;workshop={};showTrace=showEnergy=false;showImpact=options.adaptive();environment.open=false;meter.reset();audio.pause();sim.stop();mode=EDIT;t=0;playing=scrub=hidden=false;selected=selectedShot=-1;dragItem=0;
  for(int i=0;i<scene.n;i++)poses[i]=scene.pose(i);
 }
 void load(int k){
  restoreDesign();
  if(scene.n||scene.preset==3)map.history.mark(scene,&options);
  if(map.construction)map.switchWorkspace(scene,false,meter.densityInput);
  options.flex=0;
  building=false;map.dirty=false;scene.make(k);scene.demo();eventIndex=0;brush=scene.events[0];brush.mass=18;brush.speed=100;brush.diameter=defaultDiameter;
  setMaterial(map.brush.surface.kind);map.copied=0;
  sim.estimate=0;tool=0;tab=0;cam.frame(k);edit();
 }
 bool init(){
  renderer.debrisFx.style=DebrisFx::Style::normal();resolution=1;frameRate=1;map.defaults();meter.keepDensity=true;options.defaults();options.wear=WearSettings::standard();sim.detect();threads=clamp(cpus(),1,MAX_THREADS);load(2);setMaterial(1);speedIndex=4;
  return renderer.init();
 }
 float speed(){return speedIndex==0?.01f:speedIndex==1?.05f:speedIndex==2?.25f:speedIndex==3?.5f:speedIndex==4?1.f:2.f;}
 void play(){if(t>=sim.recordedTime())t=0;playing=!playing;}
 void stepFrame(int dir){
  int i=int(floor(t*options.rate+.5));t=clamp(i+dir,0,sim.cache.frames-1)/double(options.rate);playing=false;
 }
 void start(bool trial){
  if(mode!=EDIT)return;
  if(!trial&&recovery.pending){offer=replaceSave=true;return;}
  field.finish(true);
  if(!scene.n){notify("Добавьте блоки перед расчётом");return;}
  meter.reset();if(building)map.cancel();
  // The new dock may overlap the editor's Bake button this same frame.
  input.click=false;
  hidden=false;notice=nullptr;measure=trial;mode=BAKE;started=false;dragItem=0;
 }
 void failedBake(){
  issue=BAKE_ISSUE;reason=sim.error;mode=EDIT;playing=scrub=false;notice=nullptr;
 }
 bool readFrame(){
  if(selectedShot>=0&&!visibleShot(selectedShot,t))selectedShot=-1;
  bool bodies=sim.cache.sample(t,options.rate,poses,recorded,readings);
  if(bodies&&(!options.fine()||sim.lattice.debris.sample(t,options.rate)))return true;
  issue=READ_ISSUE;playing=scrub=false;notice=nullptr;
  reason=bodies?"Не удалось прочитать осколки из кэша":"Не удалось прочитать положение блоков из кэша";
  failedFrame=bodies?sim.lattice.debris.track.readFault:sim.cache.readFault;
  if(failedFrame<0)failedFrame=int(t*options.rate);
  return false;
 }
 void startReplay(bool autoplay){
  if(sim.opt.flex&&!segmented){
   design=scene;scene=sim.scene;segmented=true;
   // Simulation::begin converted shot coordinates into solver units.
   for(int k=0;k<scene.count;k++)scene.events[k]=design.events[k];
  }
  // Starting or recovering a recording never inherits editor diagnostics.
  meter.info=false;showMass=false;heat.reset();
  fxOpen=false;renderer.debrisFx.prepare(sim);
  issue=NO_ISSUE;mode=PLAYBACK;focusFlight=-1;playing=firstReplayFrame=autoplay;speedIndex=4;
  t=0;selected=selectedShot=-1;showEnergy=showTrace=scrub=false;readFrame();
 }
 void issuePanel(){
  bool read=issue==READ_ISSUE,available=read||sim.partial;
  float x=W*.5f-298,y=Ht*.5f-118;
  rect(0,0,W,Ht,0x9909121b);box(x,y,596,236,0x151d27,10);
  label(x+24,y+33,read?"Ошибка чтения повтора":sim.partial?"Расчёт прерван":"Не удалось завершить расчёт",21);
  label(x+24,y+72,reason,16,orange);
  char info[192];
  if(read)formatText(info,"Кадр %d из %d     /     %.3f с     /     %d Гц",failedFrame+1,sim.cache.frames,double(failedFrame)/options.rate,options.rate);
  else if(started)formatText(info,"%s     /     Шаг %d из %d     /     %.1f с",sim.scanning?"Поиск зон разрушения":"Расчёт",sim.tick,sim.endTick,sim.elapsed);
  else formatText(info,"Подготовка расчёта");
  label(x+24,y+104,info,15,muted);
  if(sim.partial&&!read&&recovery.pending)formatText(info,"Готово %.3f из %d с. Точка восстановления останется на диске.",sim.recordedTime(),options.duration);
  else if(sim.partial&&!read)formatText(info,"Готово %.3f из %d с. При выходе в редактор запись удалится.",sim.recordedTime(),options.duration);
  else formatText(info,read?"Запись доступна до выхода в редактор.":"Настройки сцены сохранены в редакторе.");
  label(x+24,y+138,info,15);
  bool leave=closeX(x+550,y+17);
  label(x+24,y+193,"Крестик — к сцене",13,muted);
  if(!read&&recovery.pending){
   formatText(info,"С шага %d",recovery.last.tick);
   if(btn(x+185,y+174,166,39,info,1,14)){resumeRun();return;}
  }
  bool skip=read&&btn(x+210,y+174,146,39,failedFrame+1<sim.cache.frames?"Пропустить кадр":"В начало",0,14);
  bool accept=(available&&btn(x+366,y+174,206,39,read?"Повторить    Enter":"Смотреть    Enter",2,15))||input.press[13];
  if(leave)edit();
  else if(read&&(accept||skip)){
   if(skip)t=failedFrame+1<sim.cache.frames?(failedFrame+1)/double(options.rate):0;
   issue=NO_ISSUE;
  }else if(accept&&available)startReplay(false);
 }
 // Desktop pump. Device initialization and the first tick also run off the UI.
 void pumpBake(){
  if(closing||quit)return;
  if(!job.live){
   if(!job.launch(sim,recovery,file,scene,options,measure,started)){
    sim.stop();sim.error="Не удалось создать потоки расчёта";failedBake();return;
   }
   started=false;
  }
  job.poll();started=job.visible;
  if(started&&job.views[job.front].saved.warning){
   fault="Автосохранение не удалось. Проверьте место и права на запись";
   if(!job.command.get())job.closeRequested=false;
  }
  if(!job.done.get())return;
  job.join();
  if(job.result==BakeJob::FAILED)failedBake();
  else if(job.result==BakeJob::STOPPED||job.command.get()==BakeJob::CANCEL)edit();
  else finishBake();
  if(job.closeRequested&&job.result!=BakeJob::FAILED)requestClose();
 }
 void finishBake(){
  if(measure){mode=EDIT;notify("Проба завершена. Оценка указана внизу");}
  else{startReplay(true);if(issue==NO_ISSUE&&recovery.pending)recovery.discard();}
 }
 // Synchronous stepping for the deterministic desktop test harness.
 void work(){
  if(closing||quit)return;
  if(!started){
   if(!sim.begin(scene,options,measure)){failedBake();return;}
   started=true;recovery.savedAt=seconds();return;
  }
  double end=seconds()+.012;int first=sim.tick;
  while(sim.busy&&seconds()<end){
   bool scan=sim.scanning,asleep=sim.sleeping();
   if(!sim.step()){failedBake();return;}
   if(sim.busy&&!measure&&recovery.enabled&&
      (seconds()-recovery.savedAt>=30||scan!=sim.scanning||
       (!recovery.pending&&!recovery.warning&&sim.tick>=maxv(1,sim.endTick/10))))checkpoint();
   // Present transitions and bound the preview stride on cheap stretches.
   if(scan!=sim.scanning||asleep!=sim.sleeping()||
      sim.tick-first>=maxv(1,sim.opt.hz*sim.opt.sub/3))break;
  }
  if(!sim.busy)finishBake();
 }
 void numeric(float x,float y,float w,const char* name,float* real,int* whole,float lo,float hi,float step,const char* fmt){
  float r=x+w-115,old=real?*real:float(*whole);
  bool hot=hover(r,y,115,28);
  if(input.click&&hot){
   field={real,whole,lo,hi,step,old};dragX=input.x;
  }
  bool focus=field.active()&&field.real==real&&field.whole==whole;
  float v=clamp(old+(hot?input.wheel*step*(input.key[16]?10:1):0),lo,hi);
  if(real)*real=v;else *whole=int(v+.5f);
  if(old!=v)modified=true;
  label(x,y+14,name,14,muted);
  box(r,y,115,28,focus?orange:hot?0x607588:0x34414e,5);
  box(r+1,y+1,113,26,focus?0x30271f:0x0e151d,4);
  char value[64];formatText(value,fmt,double(v));
  // Preserve typed fractions even on controls whose wheel step is integral.
  if(real&&ab(v)<10000){
   char exact[32];formatText(exact,"%.7g",double(v));
   int a=0,b=0;while(value[a])a++;while(exact[b])b++;
   if(b>a)formatText(value,"%s",exact);
  }
  if(focus&&field.changed)formatText(value,"%s",field.buf);
  if(focus&&!field.changed&&!field.drag)box(r+6,y+4,103,20,0x563c28,3);
  label(r+57,y+14,value,14,focus?orange:white,1);
  if(focus&&!field.drag)rect(r+60+width(value,14)*.5f,y+6,1,16,orange);
 }
 void number(float x,float y,float w,const char* name,float& v,float lo,float hi,float d,const char* fmt){
  numeric(x,y,w,name,&v,nullptr,lo,hi,d,fmt);
 }
 void integer(float x,float y,float w,const char* name,int& v,int lo,int hi,int d=1){
  numeric(x,y,w,name,nullptr,&v,float(lo),float(hi),float(d),"%.0f");
 }
 void header(){
  rect(0,0,W,58,0x11171e);rect(0,57,W,1,border);
  cube(32,29,16,orange);label(61,28,"SimBox",26);rect(175,15,1,29,border);
  label(196,29,sceneName(scene.preset),16);
  if(mode==EDIT)btn(W-433,11,115,35,"Лимиты   P",0,14);
  if(mode==EDIT)btn(W-309,11,126,35,"Среда    H",options.air.vacuum||!options.air.fog,15);
  if(mode==EDIT)btn(343,11,132,35,"Карты     B",1,15);
  float x=W*.5f-135;
  for(int i=0;i<3;i++){
   label(x,29,i==0?"EDIT":i==1?"BAKE":"PLAYBACK",16,(int)mode==i?orange:muted);
   float s=i==2?92:46;
   if((int)mode==i)rect(x,54,s,3,orange);
   if(i<2){line(x+62,24,x+67,29,2,inactive);line(x+67,29,x+62,34,2,inactive);}x+=91;
  }
  if(mode==PLAYBACK){
   if(!options.nodes)btn(343,11,122,35,"Эффекты   X",fxOpen,14);
   if(!options.nodes&&sim.connections.firstCut){
    auto& sound=options.detail.sound;
    if(btn(W-460,11,115,35,sound?"Звук вкл.":"Звук выкл.",sound,14))sound=!sound;
   }
   if(btn(W-335,11,139,35,"Экспорт    V",2,14))showVideo();
   if(btn(W-186,11,166,35,"В редактор    Esc"))edit();
  }
  else{label(W-108,29,"v0.33.0",13,muted,2);if(btn(W-94,12,74,34,"Tab",0,14))hidden=true;}
 }
 void sidebar(){
  float x=17,y=76,w=213;
  box(x,y,w,254,panel,9);label(x+15,y+22,"Сцены",18);
  for(int row=0;row<4;row++){
   int i=row==3?4:row;
   float top=y+38+row*53;bool active=i==scene.preset;
   box(x+9,top,w-18,50,active?orange:hover(x+9,top,w-18,50)?0x516275:well,6);
   if(active)box(x+10.5f,top+1.5f,w-21,47,0x332a24,5);
   thumb(x+13,top,i);label(x+84,top+15,i==2?"Мост":sceneName(i),i==4?12.5f:15,active?orange:white);
   label(x+84,top+35,i==0?"500 блоков":i==1?"1 500 блоков":i==2?"2 500 блоков":"5 этажей",12.5f,muted);
   if(!active&&clicked(x+9,top,w-18,50))load(i);
  }
  y=342;
  box(x,y,w,170,panel,9);label(x+15,y+22,"Инструменты",17);
  for(int i=0;i<3;i++){
   const char* text=i==0?"1     Выбор":i==1?"2     Заряд C4":"3     Снаряд";
   if(btn(x+10,y+44+i*40,w-20,34,text,i==tool,14)){tool=i;if(tool){tab=2;eventIndex=-1;}}
  }
  y=524;
  box(x,y,w,112,panel,9);char msg[64];formatText(msg,"События     %d / %d",scene.count,MAX_SHOTS);
  label(x+14,y+20,msg,14,muted);
  if(btn(x+10,y+39,92,28,"Убрать",0,13)&&scene.count){eventIndex=--scene.count-1;modified=true;}
  if(btn(x+110,y+39,93,28,"Очистить",0,13)){scene.count=0;eventIndex=-1;modified=true;}
  if(scene.preset!=3&&btn(x+10,y+74,w-20,28,"Вернуть пример",0,13)){scene.demo();eventIndex=0;modified=true;}
  if(scene.preset==3&&btn(x+10,y+74,w-20,28,"Редактор карт    B",1,13))enterStudio();
 }
#include "detail_panel.hpp"
 void detailPanel(float x,float y,float w){
  auto& d=options.detail;
  if(!options.nodes){
   if(scene.hasMembers()||options.flex){sectionPanel(x,y,w);return;}
   label(x,y+12,"Дробление кубов в модели «Узлы»",14,muted);
   if(btn(x,y+38,w,34,"Включить узлы на CPU",2)){
    if(scene.freeForms()){notify("Для узлов оставьте на карте только кубы");return;}
    enableNodes(0);
   }
   label(x,y+103,"Точность физики сохранится.",14,white);
   label(x,y+129,"Для записи доступны RAM и диск.",14,muted);
   return;
  }
  label(x,y+10,"Дробление",16,white);
  char v[120];formatText(v,"L%d    /    %.2f см",options.levels(),60.*scene.dims.unit()/(1<<options.levels()));
  label(x+w,y+10,v,14,orange,2);y+=29;
  integer(x,y,w,"Глубина    0 — 4",d.depth,0,4);y+=32;
  number(x,y,w,"Мин. размер, см",d.minCM,3.75f,60,3.75f,"%.2f");y+=32;
  integer(x,y,w,"Лимит осколков",d.limit,8,maxLeaves,128);y+=34;
  auto toggle=[&](const char* title,int& setting,bool locked=false){
   label(x,y+13,title,14,locked?inactive:muted);
   if(btn(x+w-76,y,76,25,locked?"—":setting?"Вкл":"Выкл",setting&&!locked,13)&&!locked){setting=!setting;modified=true;}
   y+=29;
  };
  toggle("Адаптивное дробление",d.adaptive,!options.levels());
  toggle("Два прохода",d.scan,!d.adaptive||!options.levels());
  toggle("Повторное дробление",d.secondary,options.levels()<2);
  toggle("Накопление повреждений",d.fatigue);
  toggle("Физическая крошка",d.crumbs,!options.levels());
  toggle("Пыль",d.dust);toggle("Швы блоков",d.grid);toggle("Звук",d.sound);
  y+=4;rect(x,y,w,1,border);
  label(x,y+17,options.local()?"Удар шара · размер в разделе «Физика»":!options.levels()?"L0   /   Простые обломки версии 0.3":options.survey()?"1   Поиск зон    /    2   Запись разрушения":d.adaptive?"Один проход, уточнение при ударе":"Один проход, полное дробление",13,orange);
  formatText(v,"Кэш осколков до %.1f МиБ",options.fine()?double(d.limit)*options.frames()*sizeof(ShardSample)/1048576.:0.);
  label(x,y+39,v,13,muted);
  label(x,y+59,"Сверх лимита RAM запись идёт на диск",12.5f,muted);
  if(btn(x,y+79,w,28,"Сбросить детализацию",0,13)){d=Detail::standard();modified=true;}
 }
 bool showImpact,showEnergy,showTrace;
 void tracePanel(float x,float y);
 void impactPanel(float x,float y,float w);
 void energyPanel(float x,float y);
#include "wear_panel.hpp"
 void rightPanel(){
  float x=W-345,y=76,w=328;box(x,y,w,tab==0||tab==3?574:532,panel,9);
  label(x+16,y+24,"Настройки",19);
  label(x+w-16,y+24,field.active()?"Enter  OK    Esc  Отмена":"Клик по числу для ввода",12,field.active()?orange:muted,2);
  if(btn(x+12,y+48,68,33,"Физика",tab==0,13))tab=0;
  if(btn(x+83,y+48,70,33,"Детали",tab==3,13))tab=3;
  if(btn(x+156,y+48,85,33,"Устройство",tab==1,12.5f))tab=1;
  if(btn(x+244,y+48,73,33,"События",tab==2,13))tab=2;
  x+=16;w-=32;y+=98;
  if(tab==3){detailPanel(x,y,w);return;}
  if(tab==0){
   if(showWear&&!options.nodes){wearPanel(x,y,w);return;}
   int model=options.nodes?1+options.impact.enabled:0;
   const char* names[]={"Блоки","Узлы","Узлы+","Узлы++"};
   for(int i=0;i<4;i++)if(btn(x+i*75,y,71,30,names[i],model==i,13)&&i!=model){
    if(i&&scene.freeForms()){notify("Брусья, шары и призмы работают в модели Блоки");continue;}
    if(i)enableNodes(i-1);else cubePhysics(0);
   }
   y+=32;
   if(options.adaptive()){
    if(btn(x,y,146,26,options.local()?"Точность и масса":"Шаг и масса",showImpact,13))showImpact=true;
    if(btn(x+150,y,146,26,"Общие",!showImpact,13))showImpact=false;
    if(showImpact){impactPanel(x,y+36,w);return;}
   }else if(options.nodes)label(x,y+11,"8 узлов и 28 связей на блок    /    CPU",13,orange);
   else if(options.flex||scene.hasMembers()){
    if(btn(x,y,146,26,options.flex?"Изгиб и излом   Вкл":"Изгиб и излом   Выкл",options.flex,12.5f))toggleFlex();
    if(btn(x+150,y,146,26,options.realisticCubes?"Кубы   Реалистичные":"Кубы   Упрощённые",options.realisticCubes,12.5f))
     cubePhysics(!options.realisticCubes);
   }else{
    label(x,y+13,"Кубы",13,muted);
    cubePhysicsButtons(x+48,y,w-48,26);
   }
   y+=30;
   for(int j=0;j<3;j++)if(btn(x+j*100,y,96,29,j==0?"Быстро":j==1?"Баланс":"Точно",options.quality==j,13.5f)){
    options.quality=j;modified=true;
   }
   y+=32;
   char precision[100];formatText(precision,"Точность    %d Гц     /     Проходов    %d",options.hz*options.sub*options.slices(),options.cubePasses()+(options.nodes?options.iterations:0));
   if(options.flex){
    formatText(precision,"База   %d Гц",options.baseHz());
    label(x,y+11,precision,13,muted);
    modelButton(x+150,y-2,146,25);
   }else label(x,y+11,precision,13,muted);
   y+=29;
   integer(x,y,w,"Длительность, с",options.duration,1,60);y+=31;
   integer(x,y,w,"Физика, Гц",options.hz,10,1000);y+=31;
   integer(x,y,w,"Запись, Гц",options.rate,1,options.hz);y+=31;
   integer(x,y,w,"Подшаги",options.sub,1,8);y+=31;
   integer(x,y,w,"Итерации контактов",options.iterations,1,8);y+=37;
   rect(x,y-5,w,1,border);
   number(x,y,w,"Гравитация, м/с²",options.gravity,0,50,.1f,"%.2f");y+=31;
   if(!options.air.factor()){label(x,y+14,"Вакуум",14,muted);label(x+w,y+14,"Без сопротивления",14,orange,2);}
   else number(x,y,w,"Сопр. при 1,225 кг/м³",options.drag,0,3,.02f,"%.2f");
   y+=31;
   number(x,y,w,"Трение",options.friction,0,1,.05f,"%.2f");y+=31;
   number(x,y,w,"Отскок",options.restitution,0,1,.05f,"%.2f");y+=31;
   number(x,y,w,"Прочность связей",options.strength,.1f,5,.1f,"%.2f");y+=35;
   if(!options.nodes&&btn(x+151,y,145,28,"Крепёж и износ",1,13))showWear=true;
   if(btn(x,y,options.nodes?w:146,28,options.nodes?"Сбросить настройки физики":"Сброс физики",0,13)){
    Options d=options;options.defaults();options.wear=WearSettings::standard();options.air=d.air;options.detail=d.detail;options.threads=d.threads;options.device=d.device;
    options.ramMB=d.ramMB;options.disk=d.disk;options.video=d.video;options.videoMB=d.videoMB;modified=true;
   }
  }else if(tab==1){
   auto& devices=sim.compute.devices;
   label(x,y+5,"Вычислитель",14,muted);
   if(!options.nodes&&btn(x+w-122,y-8,122,26,sim.sleepDisabled?"Сон выкл.":"Сон вкл.",!sim.sleepDisabled,13))
    sim.sleepDisabled=!sim.sleepDisabled;
   if(btn(x,y+24,33,35,"<")||btn(x+w-33,y+24,33,35,">")){
    if(options.nodes)notify("Узловой расчёт работает на CPU");
    else{
    int inc=input.x<x+40?-1:1;
    options.device=(options.device+devices.n+inc)%devices.n;modified=true;
    if(!options.device)options.video=false;
    if(devices.n==1)fault="Доступен только CPU. Проверьте драйверы GPU";
    }
   }
   Device d=devices.list[options.device];
   char name[140];formatText(name,"%s   %d / %d",backend(d.kind),options.device+1,options.nodes?1:devices.n);
   label(x+w/2,y+41,name,16,orange,1);
   if(!options.device)formatText(name,"Логических процессоров   /   %d",cpus());
   else formatText(name,"%.34s",d.name);
   label(x+w/2,y+81,name,minv(14.f,14.f*w/maxv(1.f,width(name,14))),white,1);
   if(options.device==0)integer(x,y+104,w,"Потоки CPU",options.threads,1,threads);
   else label(x,y+120,"Контакты на GPU, связи на CPU",14,muted);
   label(x,y+158,options.nodes?"Для узлов доступны CPU, RAM и диск":devices.n>1?"Переключайте устройства стрелками":"CUDA и OpenCL не обнаружены",13,muted);
   rect(x,y+181,w,1,border);label(x,y+207,"Хранение записи",16);
   if(btn(x,y+229,92,35,"RAM",!options.disk&&!options.video)){options.disk=false;options.video=false;modified=true;}
   if(btn(x+101,y+229,94,35,"VRAM",options.video)){
    if(options.nodes)notify("Для узлов выберите RAM или диск");
    else if(!options.device)notify("Для VRAM выберите видеокарту");
    else{options.disk=false;options.video=true;modified=true;}
   }
   if(btn(x+204,y+229,92,35,"Диск",options.disk)){options.disk=true;options.video=false;modified=true;}
   if(options.disk){label(x,y+292,"Временный файл. После возврата",14,muted);label(x,y+312,"в редактор запись удалится.",14,muted);}
   else integer(x,y+281,w,"Лимит кэша, МиБ",options.video?options.videoMB:options.ramMB,16,4096,16);
   label(x,y+345,"Проба запустит до 45 подшагов",13,muted);label(x,y+365,"без задержки. Оценка примерная.",13,muted);
   if(btn(x,y+382,w,34,"Оценить время расчёта",0,14))start(true);
  }else{
   if(eventIndex>=scene.count)eventIndex=scene.count-1;
   char b[80];
   if(btn(x,y,34,31,"<")&&scene.count)eventIndex=(eventIndex<0?scene.count-1:eventIndex-1);
   if(btn(x+w-34,y,34,31,">"))eventIndex=eventIndex+1>=scene.count?-1:eventIndex+1;
   if(eventIndex>=0)formatText(b,"Событие %d из %d",eventIndex+1,scene.count);else formatText(b,"Новый шаблон");
   label(x+w/2,y+15,b,15,white,1);y+=52;
   Event& e=eventIndex>=0?scene.events[eventIndex]:brush;
   if(eventIndex<0)e.projectile=tool==2;
   if(e.projectile){
    int step=btn(x,y,34,30,"<")?-1:btn(x+w-34,y,34,30,">")?1:0;
    if(step){
     int total=materialCount+1+scene.recipes.count;
     int pos=e.ball.recipe?materialCount+e.ball.recipe:e.material;
     int next=(pos+step+total)%total;
     float mass=clamp(e.massKg(),.001f,scene.limits.mass);
     e.ball={};e.material=0;e.mass=mass;
     if(next<=materialCount)e.material=next;
     else scene.recipes.bind(e,next-materialCount);
     modified=true;
    }
    formatText(b,"Шар    /    %s",scene.ballTitle(e));
    label(x+w*.5f,y+15,b,minv(15.f,15.f*220/maxv(1.f,width(b,15))),orange,1);
   }else label(x,y+10,"Заряд C4",17,orange);
   y+=41;
   if(e.projectile){
    if(e.manual())number(x,y,w,"Масса, кг",e.mass,.001f,scene.limits.mass,1,"%.4g");
    else{
     formatText(b,"%.5g кг",double(e.massKg()));label(x,y+14,"Масса по объёму",14,muted);
     label(x+w-4,y+14,b,16,white,2);
    }
    y+=42;
    number(x,y,w,"Скорость, м/с",e.speed,.1f,scene.limits.speed,5,"%.0f");y+=42;
    number(x,y,w,"Диаметр, м",e.diameter,.05f,scene.limits.diameter,.05f,"%.2f");y+=42;
   }else{
    number(x,y,w,"Импульс",e.power,1,80,1,"%.0f");y+=42;
    number(x,y,w,"Радиус, м",e.radius,.5f,12,.1f,"%.1f");y+=42;
   }
   number(x,y,w,"Задержка, с",e.delay,0,5,.05f,"%.2f");y+=56;
   if(eventIndex>=0){
    if(btn(x,y,w,34,"Удалить событие",0,14)){
     for(int k=eventIndex+1;k<scene.count;k++)scene.events[k-1]=scene.events[k];
     scene.count--;eventIndex=scene.count-1;modified=true;
    }
   }else label(x,y+15,"ЛКМ по сцене добавит событие",14,muted);
   if(e.projectile){
    formatText(b,"%.5g кг/м³      /      %.5g кДж",double(e.density()),.0005*e.massKg()*e.speed*e.speed);
    label(x,y+59,b,14,white);
    if(btn(x,y+76,w,31,"Настроить свой шар",1,14))openWorkshop(3);
   }else{
    label(x,y+72,"Новый заряд получает значения",13,muted);
    label(x,y+93,"текущего инструмента.",13,muted);
   }
   if(btn(x,y+(e.projectile?113:124),w,33,"Настроить новый инструмент",0,13)){eventIndex=-1;if(!tool)tool=1;}
  }
 }
 void summary(){
  float y=Ht-94;rect(0,y,W,94,0x141b23);rect(0,y,W,1,border);
  char v[120];Device d=sim.compute.devices.list[options.device];
  if(!options.device)formatText(v,"CPU    /    %d пот.",options.threads);else formatText(v,"%s + CPU",backend(d.kind));
  label(25,y+25,"Устройство",13,muted);label(25,y+57,v,18,orange);
  if(clicked(0,y,181,94))tab=1;
  int steps=options.steps()*options.slices();
  if(options.survey()){Options scan=options;scan.quality=0;steps+=scan.steps()*scan.slices();}
  formatText(v,"%d",steps);label(200,y+25,options.adaptive()?"Мин. шагов":"Шагов решателя",13,muted);label(200,y+57,v,18);
  formatText(v,"%d",options.frames());label(344,y+25,"Снимков",13,muted);label(344,y+57,v,18);
  int bodies=options.flex?MemberMesh::estimate(scene,&options):scene.n;
  u64 bytes=options.bytes(maxv(0,bodies));
  bool over=!options.disk&&bytes>u64(options.video?options.videoMB:options.ramMB)*1048576;
  formatText(v,options.fine()?"%.2f МиБ +":"%.2f МиБ",bytes/1048576.);label(482,y+25,options.disk?"Кэш на диске":options.video?"Кэш в VRAM":"Кэш в RAM",13,muted);
  if(bodies<0)formatText(v,"Лимит тел");
  label(482,y+57,v,18,(over||bodies<0)?0xff786b:white);
  if(clicked(462,y,169,94))tab=1;
  if(recovery.pending){
   formatText(v,"Автосохранение     %d / %d",recovery.last.tick,recovery.last.end);
   label(660,y+25,v,13,muted);
   if(btn(660,y+42,175,31,"Продолжить",1,15)){offer=true;replaceSave=false;}
  }else{
   label(660,y+25,"Оценка времени",13,muted);
   if(sim.estimate>0){formatText(v,"~ %.2f с",sim.estimate);label(660,y+57,v,18);}
   else if(btn(660,y+42,135,31,"Проба",0,15))start(true);
  }
  if(btn(W-310,y+18,288,56,over?"Изменить лимит":"Запечь     [ Пробел ]",2,18)){
   if(over)tab=1;else start(false);
  }
 }
 void markers(){
  for(int k=0;k<scene.count;k++){
   Event e=scene.inWorld(scene.events[k]);Point p=cam.project(e.p, W,Ht);
   if(e.projectile){
    auto origin=launch(e);p=cam.project(origin.p,W,Ht);Point last=p;
    for(int j=1;j<=48;j++){
     V a=origin.at(e.delay+j*.65/e.speed,scene.inWorld(options)).p;
     if(a.y<e.ballRadius())break;
     Point q=cam.project(a,W,Ht);
     if(j%2&&last.x>=0&&last.x<W&&q.x>=0&&q.x<W&&last.y>=0&&last.y<Ht&&q.y>=0&&q.y<Ht)
      line(last.x,last.y,q.x,q.y,1.5f,orange);
     last=q;
    }
    float z=dot(origin.p-cam.p,cam.d);
    if(z>0)p.y-=17+cam.focal*Ht*e.ballRadius()/z;
   }
   if(p.x<0||p.y<0||p.x>W||p.y>Ht)continue;
   circle(p.x,p.y,12,0x121820);circle(p.x,p.y,10,k==eventIndex?orange:white);
   char b[80];formatText(b,"%d",k+1);label(p.x,p.y,b,12,0x121820,1);
   if(k==eventIndex){
    formatText(b,"%s    %.2f с",e.projectile?"Снаряд":"C4",double(e.delay));
    line(p.x+8,p.y-8,p.x+27,p.y-35,1.8f,orange);box(p.x+26,p.y-49,114,28,0xee131a22);
    label(p.x+83,p.y-35,b,13,white,1);
   }
  }
 }
 void massOverlay(){
  float x=18,y=76,w=268;
  if(btn(x,y,132,34,"Центр масс  M",showMass?1:0,13))showMass=!showMass;
  if(!showMass)return;
  auto m=sim.cache.massAt(t,options.rate);
  y+=41;
  if(!m.id){
   box(x,y,w,meter.info?72:45,panel);label(x+14,y+22,"Остались отдельные блоки",14,muted);
   if(!meter.info)return;
   char line[80];formatText(line,"Разрывы на карте    %d / %d",m.failed,m.total);
   label(x+14,y+49,line,14,muted);
   return;
  }
  V projection={m.center.x,m.bearing?m.pivot.y:0,m.center.z};
  Point c=cam.project(m.center,W,Ht),p=cam.project(projection,W,Ht);
  auto visible=[](Point a){return a.x>=12&&a.x<=W-12&&a.y>=70&&a.y<=Ht-146;};
  if(visible(c)){
   if(visible(p)){
    const float dx=p.x-c.x,dy=p.y-c.y;
    float distance=root(dx*dx+dy*dy);
    int dots=clamp(int(distance/10),1,100);
    for(int k=0;k<dots;k++){
     float a=float(k)/dots,b=(k+.55f)/dots;
     line(c.x+dx*a,c.y+dy*a,c.x+dx*b,c.y+dy*b,3.8f,0xcd11171e);
     line(c.x+dx*a,c.y+dy*a,c.x+dx*b,c.y+dy*b,1.8f,white);
    }
    if(m.bearing){
     Point q=cam.project(m.pivot,W,Ht);
     if(visible(q)){
      line(p.x,p.y,q.x,q.y,5,0x11171e);line(p.x,p.y,q.x,q.y,2.5f,orange);
      circle(q.x,q.y,6,0x11171e);circle(q.x,q.y,3,orange);
     }
    }
    circle(p.x,p.y,5,0x11171e);circle(p.x,p.y,2.5f,white);
   }
   circle(c.x,c.y,11,0x11171e);circle(c.x,c.y,8,orange);circle(c.x,c.y,4,0x11171e);
   circle(c.x,c.y,2,white);
  }
  char msg[100];box(x,y,w,(m.bearing?232:202)-(meter.info?0:30),panel,8);
  label(x+15,y+22,"Самая тяжёлая часть",16,white);
  formatText(msg,"%.2f т     /     высота %.2f м",m.kg*.001,double(m.center.y*scene.dims.unit()));
  label(x+15,y+53,msg,15,muted);
  label(x+15,y+86,m.bearing?"Опрокидывание":m.demand>1?"Перегрузка связи":m.id>0?"В движении":m.angle>.0001f?"Упругий изгиб":"На опоре",15,orange);
  formatText(msg,"Макс. наклон     %.2f°",m.angle*57.29578);
  label(x+15,y+117,msg,14,white);
  formatText(msg,"Макс. нагрузка      %.0f %%",m.demand*100.);
  label(x+15,y+146,msg,14,m.demand>1?0xff9274:muted);
  if(meter.info){
   formatText(msg,"Разрывы на карте    %d / %d",m.failed,m.total);
   label(x+15,y+176,msg,14,muted);
  }
  if(m.bearing){
   formatText(msg,"Плечо силы тяжести    %.2f м",double(len(projection-m.pivot)*scene.dims.unit()));
   label(x+15,y+(meter.info?206:176),msg,14,white);
  }
 }
 void nodeOverlay(){
  if(!options.nodes||selected<0||!wires||(options.fine()&&(recorded[selected].broken&NodeShape::rubble)))return;
  auto& shape=recorded[selected];Point points[8];bool visible[8];
  for(int k=0;k<8;k++){
   points[k]=cam.project(shape.p[k],W,Ht);
   auto p=points[k];visible[k]=p.x>3&&p.x<W-3&&p.y>62&&p.y<Ht-136;
  }
  int id=0;
  for(int i=0;i<7;i++)for(int j=i+1;j<8;j++,id++){
   if(!visible[i]||!visible[j]||(shape.broken&(1u<<id)))continue;
   Point a=points[i],b=points[j];
   float strain=len(shape.p[i]-shape.p[j])/len(NodeShape::corner(i)-NodeShape::corner(j))-1.f;
   u32 tint=strain>.004f?0xffff7142:strain<-.004f?0xff47ceff:0xb0f2f7ff;
   line(a.x,a.y,b.x,b.y,1.55f,tint);
  }
  for(int i=0;i<8;i++)if(visible[i]){
   auto p=points[i];circle(p.x,p.y,5,0xff121920);circle(p.x,p.y,3,orange);
  }
 }
 void showProbe(float x,float y,float w,Probe value,bool computed,bool section=false){
  char msg[72];
  for(int j=0;j<2;j++){
   float next=y+j*24;
   label(x,next,j?(section?"Сжатие (оценка)":"Давление (оценка)"):"Кинетическая энергия",13,muted);
   double number=j?value.pascals:value.joules;
   const char* scale=number>=1.e9?"Г":number>=1.e6?"М":number>=1000?"к":"";
   if(j&&!computed)formatText(msg,"После расчёта");
   else formatText(msg,"%.4g %s%s",number/(number>=1.e9?1.e9:number>=1.e6?1.e6:number>=1000?1000.:1.),scale,j?"Па":"Дж");
   label(x+w,next,msg,minv(14.f,14.f*106/maxv(1.f,width(msg,14))),j?orange:0x86e5e8,2);
  }
 }
#include "projectile_inspector.hpp"
#include "heat_panel.hpp"
 void inspector(){
  float x=W-300,y=76;char s[128];
  if(options.local()&&showTrace){tracePanel(x,y);return;}
  if(options.adaptive()&&showEnergy){energyPanel(x,y);return;}
  auto& pieces=sim.lattice.debris;
  if(options.fine()){
   float top=y+(selected<0&&selectedShot<0?212:435);
   box(x,top,282,90,panel,9);
   formatText(s,"Осколки    %d / %d",pieces.track.visible,options.detail.limit);
   label(x+17,top+19,s,14,orange);
   formatText(s,"Запись    %.2f МиБ    %s",pieces.track.bytes/1048576.,pieces.track.diskBytes?"Диск":"RAM");
   label(x+17,top+44,s,13,muted);
   if(options.slabChips())formatText(s,"Раздроблено секций за расчёт    %d",pieces.chips);
   else formatText(s,"За весь расчёт    /    Сколов   %d",pieces.chips);
   label(x+17,top+68,pieces.blocked?"Лимит достигнут за время записи":s,13,pieces.blocked?orange:muted);
  }
  bool section=segmented&&selected>=0&&scene.member[selected].kind;
  box(x,y,282,selectedShot>=0?429:selected<0?(options.nodes?206:162):(options.nodes?429:section?(meter.info?364:338):319),panel,9);
  label(x+17,y+25,sim.partial?"Часть записи":"Запись",18);
  if(!sim.partial&&options.local()){
   if(btn(x+100,y+11,71,28,"Удар",1,14))showTrace=true;
   if(btn(x+176,y+11,91,28,"Энергия",0,14))showEnergy=true;
  }else if(!sim.partial&&options.adaptive()&&btn(x+152,y+11,115,28,"Энергия",1,14))showEnergy=true;
  formatText(s,"%d тел     /     %d Гц",scene.n,options.rate);label(x+17,y+61,s,15,muted);
  formatText(s,"%.2f МиБ     /     %s",double(sim.cache.frames)*(sim.cache.stride+sim.fasteners.stride())/1048576.,options.disk?"Диск":sim.fasteners.file.f?(options.video?"VRAM + диск":"RAM + диск"):options.video?"VRAM":"RAM");label(x+17,y+91,s,15,muted);
  formatText(s,"%s   /   %.2f с",backend(sim.compute.devices.list[options.device].kind),sim.elapsed);
  label(x+17,y+129,s,15,orange);
  if(selectedShot>=0){shotPanel(x,y);return;}
  if(options.nodes&&selected<0){
   label(x+17,y+160,options.local()?"Узлы++    /    Выберите блок":options.adaptive()?"Узлы+    /    Выберите блок":"Узлы    /    Выберите блок",14,white);
   if(meter.info){
    int broken=0;
    for(int i=0;i<scene.n;i++)for(u32 bits=recorded[i].broken&(NodeShape::rubble-1);bits;bits&=bits-1)broken++;
    formatText(s,"Разрывы внутри блоков    %d",broken);label(x+17,y+184,s,13,muted);
   }
  }
  if(selected>=0){
   rect(x+15,y+155,250,1,border);
   if(section){
    int id=sim.mesh.source[selected];
    int part=selected==id?1:selected-sim.mesh.firstExtra[id]+2;
    int total=MemberMesh::Cut::of(design.paint(id),sim.mesh.refined[id]).count();
    formatText(s,"№ %d    %s    /    секция %d из %d",id+1,scene.paint(selected).shapeTitle(),part,total);
    label(x+17,y+182,s,minv(15.f,15.f*248/maxv(1.f,width(s,15))));
    formatText(s,"Секция    %.3g кг     /     Вся деталь    %.3g кг",double(scene.kg[selected]),double(design.kg[id]));
    if(options.slabChips()&&pieces.replaced(selected,t)){
     int count=0;for(int j=0;j<pieces.track.visible;j++)count+=pieces.parts[pieces.track.view[j].id].owner==selected;
     formatText(s,"%d оск.  /  всего %.3g кг  /  центр масс",count,double(scene.kg[selected]));
    }
    label(x+17,y+317,s,minv(13.f,13.f*248/maxv(1.f,width(s,13))),muted);
    if(meter.info){
     int cuts=0;double first=-1;
     for(int k=sim.mesh.firstJoint;k<scene.jointCount;k++)if(sim.mesh.source[scene.joints[k].a]==id){
      double when=sim.connections.brokenAt[k];
      if(when>=0&&when<=t){cuts++;if(first<0||when<first)first=when;}
     }
     // A section can be intact after a bolt at its end has failed.
     // Report the first loss on this particular section at replay time.
     int loss=-1;
     for(int k=0;k<sim.mesh.firstJoint;k++){
      auto c=scene.joints[k];if(c.a!=selected&&c.b!=selected)continue;
      double when=sim.connections.brokenAt[k];
      if(when>=0&&when<=t&&(loss<0||when<sim.connections.brokenAt[loss]))loss=k;
     }
     if(loss>=0){
      auto c=scene.joints[loss];
      int other=sim.mesh.source[c.a==selected?c.b:c.a];
      formatText(s,"Изломы %d   /   Разрыв   %s с № %d   %.3f с",cuts,fastenerName(c.kind),other+1,sim.connections.brokenAt[loss]);
     }else if(cuts)formatText(s,"Изломов    %d    /    Первый    %.3f с",cuts,first);
     else formatText(s,"Деталь цела");
     label(x+17,y+343,s,minv(14.f,14.f*248/maxv(1.f,width(s,14))),cuts||loss>=0?orange:0x65efce);
    }
   }else{
    formatText(s,"№ %d    %s    %.1f кг",selected+1,scene.title(selected),double(scene.bakeMass(selected,options)));label(x+17,y+182,s,16);
   }
   V p=poses[selected].p*scene.dims.unit();formatText(s,"X  %.1f    Y  %.1f    Z  %.1f",double(p.x),double(p.y),double(p.z));label(x+17,y+213,s,14,muted);

   showProbe(x+17,y+269,248,readings[selected],true,section);
   if(options.nodes){
    if(options.fine()&&(recorded[selected].broken&NodeShape::rubble)){
     int count=0;for(int j=0;j<pieces.track.visible;j++)count+=pieces.parts[pieces.track.view[j].id].owner==selected;
     formatText(s,"Распад блока    /    %d частей",count);label(x+17,y+335,s,15,orange);
     label(x+17,y+369,"Выделены все его осколки",14,muted);
     label(x+17,y+397,"Координаты центра масс",13,muted);
    }else{
    int lost=0;for(int k=0;k<28;k++)lost+=int((recorded[selected].broken>>k)&1);
    formatText(s,"8 узлов    /    %d из 28 связей",28-lost);label(x+17,y+326,s,14,white);
    if(btn(x+14,y+343,254,32,"N     Каркас блока",wires,14))wires=!wires;
    circle(x+22,y+399,4,0xffff7142);label(x+33,y+399,"Растяжение",13,muted);
    circle(x+156,y+399,4,0xff47ceff);label(x+167,y+399,"Сжатие",13,muted);
   }
   }
   formatText(s,"Скорость    %.3g м/с",double(len(readings[selected].velocity)));
   label(x+17,y+243,s,14,muted);
  }
 }
 // Inspect the actual first contact. Preserve the time chosen by
 // the player so the lip can be compared before and after the strike.
 int craterShot()const{
  int best=-1;
  for(int i=0;i<scene.count;i++){
   const auto& f=sim.flights[i];
   if(!scene.events[i].projectile||!f.count||f.first<0||f.keys[f.first].time>t)continue;
   if(i==focusFlight)return i;
   if(best<0||f.keys[f.first].time>sim.flights[best].keys[sim.flights[best].first].time)best=i;
  }
  return best;
 }
 void inspectCrater(){
  int i=craterShot();if(i<0){notify("Сначала дождитесь попадания в конструкцию");return;}
  const auto& f=sim.flights[i];
  V dir=unit(f.contact-f.keys[f.first].p);
  V flatDir=unit({dir.x,0,dir.z});
  cam.yaw=(dir.x<0?-1.f:1.f)*float(acos(clamp(-flatDir.z,-1.f,1.f)))+.26f;
  cam.tilt=clamp(1.57079633f-float(acos(clamp(dir.y,-1.f,1.f)))-.14f,-1.51f,1.51f);
  cam.basis();cam.p=f.contact-cam.d*maxv(1.95f,1.27f*scene.events[i].diameter/scene.dims.unit());
  cam.p.y=maxv(.18f,cam.p.y);
  playing=scrub=false;selected=selectedShot=-1;
 }
 void jumpToShot(){
  for(int j=1;j<=scene.count;j++){
   int k=(focusFlight+j)%scene.count;
   auto& f=sim.flights[k];if(!f.count)continue;
   focusFlight=k;playing=scrub=false;speedIndex=1;selected=selectedShot=-1;
   auto e=scene.inWorld(scene.events[k]);int hit=f.impactKey();
   double target=hit>=0?f.keys[hit].time:minv(sim.recordedTime(),e.delay+3./e.speed);
   t=maxv(double(e.delay),target-maxv(1.7,double(e.diameter)*1.6)/e.speed);
   V center=f.sample(target,sim.opt).p;
   V dir=unit(V{e.dir.x,0,e.dir.z});
   cam.yaw=(dir.x<0?-1.f:1.f)*float(acos(clamp(-dir.z,-1.f,1.f)))+.99f;
   cam.tilt=-.21f;cam.basis();
   cam.p=center-e.dir*maxv(.65f,e.diameter*.7f)-cam.d*maxv(5.5f,e.diameter*5.f);
   return;
  }
 }
 void timeline(){
  double duration=sim.recordedTime();
  float y=Ht-134;rect(0,y,W,134,0x11171e);rect(0,y,W,1,0x3e4955);
  char s[96];
  formatText(s,sim.partial?"/   %.3f с":"/   %.2f с",duration);label(116,y+37,s,16,muted);
  int shots=0;for(int k=0;k<scene.count;k++)shots+=sim.flights[k].count>0;
  if(shots&&btn(238,y+18,172,32,shots>1?"След. снаряд    J":"К удару    J",1,14))jumpToShot();
  float x=W*.5f-136;
  for(int i=0;i<5;i++){
   float b=x+56*i;u32 c=hover(b,y+12,44,44)?orange:white;
   if(i==2){circle(b+22,y+34,22,orange);
    if(playing){rect(b+14,y+25,5,18,0x11171e);rect(b+24,y+25,5,18,0x11171e);}
    else tri({b+16,y+24},{b+16,y+44},{b+32,y+34},0x11171e);
   }else{
    float z=b+22,dir=i<2?-1.f:1.f;
    tri({z+dir*6,y+34},{z-dir*5,y+26},{z-dir*5,y+42},c);
    rect(z+dir*((i==0||i==4)?9.f:-10.f),y+25,2.4f,18,c);
   }
   if(clicked(b,y+12,44,44)){if(i==2)play();else if(i==1||i==3)stepFrame(i-2);else{t=i?duration:0;playing=false;}}
  }
  for(int i=0;i<6;i++){
   const char* text=i==0?"0.01×":i==1?"0.05×":i==2?"0.25×":i==3?"0.5×":i==4?"1×":"2×";
   if(btn(W-368+i*58,y+18,53,32,text,i==speedIndex,13))speedIndex=i;
  }
  float left=30,w=W-60;
  if(clicked(16,y+64,W-32,68)){scrub=true;playing=false;}
  if(scrub)t=clamp((input.x-left)/w,0.f,1.f)*duration;
  if(!input.hold)scrub=false;
  formatText(s,"%05.2f",t);label(26,y+35,s,28,orange);
  int seg=sim.partial?clamp(int(duration),1,10):options.duration<=12?options.duration:10;
  for(int i=0;i<=seg*10;i++){
   float u=left+w*i/(seg*10);int h=i%10==0?13:i%5==0?9:5;
   rect(u,y+103-h,1,h,inactive);
   if(!(i%10)){formatText(s,sim.partial?"%.3f":options.duration%seg?"%.1f":"%.0f",duration*i/(10*seg));label(u,y+76,s,13,muted,1);}
  }
  rect(left,y+108,w,6,border);float z=left+float(t/duration)*w;rect(left,y+108,z-left,6,orange);
  for(int k=0;k<scene.count;k++){
   auto& f=sim.flights[k];int hit=f.impactKey();if(hit<0)continue;
   float x=left+float(f.keys[hit].time/duration)*w;
   circle(x,y+111,5,0x151d27);circle(x,y+111,3,white);
  }
  tri({z-7,y+85},{z+7,y+85},{z,y+93},orange);rect(z-1,y+87,2,32,orange);
 }
 template<class View>
 void overlay(View& view,const Recovery& saved,bool off,double elapsed,int sleepingShards){
  const bool survey=options.survey(),scan=survey&&(!started||view.scanning);
  int tick=started?view.tick:0,total=started?view.endTick:measure?minv(45,options.steps()):options.steps();
  int hz=options.hz*options.sub;
  double time=double(tick)/hz;
  float fraction=float(tick)/total;
  if(survey)fraction=(fraction+(scan?0:1))*.5f;
  char msg[196];
  rect(0,0,W,68,0x11171e);
  cube(32,34,16,orange);label(61,33,"SimBox",26);rect(175,15,1,38,border);
  label(198,22,measure?"ПРОБНЫЙ РАСЧЁТ":scan?"ЗАПЕКАНИЕ    1 / 2":survey?"ЗАПЕКАНИЕ    2 / 2":"ЗАПЕКАНИЕ",13,orange);
  int air=0,pending=0;
  if(started)for(int i=0;i<view.scene.count;i++){
   auto& f=view.flights[i];
   if(!view.fired[i])pending++;
   if(f.count&&!f.keys[f.count-1].resting)air++;
  }
  bool rest=started&&view.sleepingBodies()>0;
  const char* phase=!started?"Подготовка модели":scan?"Поиск зон разрушения":
   options.nodes?(options.fine()?"Деформация и осколки":"Деформация узлов"):
   air?"Полёт и проверка контактов":rest&&!view.activeBodies()?(pending?"Ожидание события":"Равновесие · запись кадров"):
   view.quiet.risky?"Проверка прочности связей":options.flex?"Опоры, изгиб и крепёж":"Контакты и связи";
  if(job.live){
   long cmd=job.command.get();
   if(job.saving.get())phase="Запись на диск";
   else if(cmd)phase=cmd==BakeJob::CANCEL?"Отмена после шага":"Пауза после шага";
  }
  label(198,45,phase,17);
  auto counter=[&](float x,const char* title,int value,u32 color){
   rect(x-17,16,1,36,border);label(x,21,title,13,muted);
   if(started)formatText(msg,"%d",value);else formatText(msg,"—");
   label(x,45,msg,20,color);
  };
  counter(W-590,"Активные тела",started?view.activeBodies():0,white);
  counter(W-436,"Спящие тела",started?view.sleepingBodies():0,0x83e3d6);
  int failures=started?view.structure.broken+view.connections.broken:0;
  counter(W-290,"Разрывы связей",failures,failures?orange:white);
  counter(W-130,"В полёте",air,white);
  float y=Ht-145;
  rect(0,y,W,145,0x11171e);
  formatText(msg,"%d%%",int(100*fraction));label(24,y+31,msg,26,orange);
  formatText(msg,"Шаг    %d / %d",tick,total);label(118,y+31,msg,16);
  formatText(msg,"В модели    %.2f / %.2f с",time,double(total)/hz);label(360,y+31,msg,16);
  if(scan||measure)formatText(msg,"Без записи");
  else formatText(msg,"Кадры    %d / %d",started?view.cache.frames:0,options.frames());
  label(637,y+31,msg,15,muted);
  formatText(msg,"Прошло    %.2f с",elapsed);label(W-24,y+31,msg,16,white,2);
  box(24,y+57,W-48,7,border,3);
  if(fraction>0)box(24,y+57,(W-48)*fraction,7,orange,3);
  int rate=started&&options.nodes?view.lattice.options.baseHz():options.baseHz();
  formatText(msg,"%s    /    %s    /    %d Гц    /    %d событий впереди",
   backend(this->sim.compute.devices.list[options.device].kind),options.quality==2?"Точно":options.quality?"Баланс":"Быстро",rate,pending);
  label(24,y+92,msg,15);
  if(started&&options.adaptive()){
   auto& e=view.lattice.debris.energy;
   formatText(msg,"Пик %d Гц    /    Подшагов %d    /    Отсечек %d    /    Осколков %d",e.peakHz,e.steps,e.clamps,view.lattice.debris.live);
  }else if(started&&options.fine()){
   auto& d=view.lattice.debris;
   if(options.slabChips())formatText(msg,"Секций разбито   %d    /    Осколки   %d из %d    /    Спят   %d",d.chips,d.live,options.detail.limit,sleepingShards);
   else formatText(msg,"Зоны риска    %d    /    Осколки    %d из %d",d.refined,d.live,options.detail.limit);
  }else if(options.nodes||measure)formatText(msg,"Непрерывный расчёт без сна");
  else if(off)formatText(msg,"Сон отключён    /    Все шаги рассчитываются полностью");
  else if(rest&&view.activeBodies())formatText(msg,"Часть тел спит    /    Проверка контактов");
  else if(rest)formatText(msg,"Нагрузки сохранены    /    Контроль ударов и событий");
  else if(started&&view.quiet.risky)formatText(msg,"Сон отложен    /    Нагрузка или повреждения связей");
  else formatText(msg,"Проверка покоя    %.2f / 0.50 с",started?double(view.quiet.stable)/hz:0.);
  label(24,y+119,msg,14,muted);
  bool pause=!measure&&saved.enabled;
  float x=W-(pause?441:182);
  if(started&&!measure&&!options.nodes&&btn(x-151,y+84,141,41,off?"Сон выкл.":"Сон вкл.",!off,14)){
   if(job.live)job.disable.set(!off);
   else{this->sim.wakeBodies();this->sim.sleepDisabled=!off;}
  }
  if(btn(x,y+84,158,41,"Отменить    Esc",0,14))edit();
  const char* help="ПКМ   Обзор     WASD   Полёт     Q / E   Высота     F   К сцене";
  box(12,y-46,width(help,13)+24,30,panel);label(24,y-31,help,13,white);
  if(pause&&started&&mode==BAKE){
   if(saved.pending)formatText(msg,"На диске    /    шаг %d",saved.last.tick);
   else formatText(msg,"Автосохранение каждые 30 с");
   float w=width(msg,13)+28;
   box(W-w-16,y-46,w,30,panel);label(W-30,y-31,msg,13,muted,2);
   if(btn(x+168,y+84,249,41,"Сохранить и приостановить",1,14)){
    if(job.live)job.command.set(BakeJob::PAUSE);
    else{checkpoint();if(!saved.warning)edit();}
   }
  }
 }
 void pointer(){
  if(!input.click||mode==BAKE||field.active()||meter.ruler||meter.loads||overInstruments())return;
  if(!hidden&&(input.y<58||input.y>Ht-(mode==EDIT?94:134)))return;
  if(!hidden&&mode==EDIT&&((input.x<236&&input.y<645)||(input.x>=W-354&&input.y<653)))return;
  V dir=cam.ray(input.x,input.y,W,Ht);
  float entry=0;
  if(mode==PLAYBACK){
   if(input.right||overReplayPanels())return;
   selected=pickSurface(dir,entry,selectedShot);
   if(selectedShot>=0||selected>=0)showEnergy=showTrace=false;
   if(selectedShot>=0)focusFlight=selectedShot;
   return;
  }
  int index=pick(poses,scene.n,cam.p,dir,&scene,&entry,-1,!options.detail.grid);
  if(tool==0){selected=index;return;}
  if(index<0&&tool==1){notify("Выберите поверхность блока");return;}
  if(scene.count>=MAX_SHOTS){fault="Уже установлено 12 событий";return;}
  Event e=brush;e.projectile=tool==2;e.dir=dir;e.p=cam.p;
  if(eventIndex>=0&&scene.events[eventIndex].projectile==e.projectile){
   Event old=scene.events[eventIndex];e.delay=old.delay;
   if(e.projectile){e.ball=old.ball;e.material=old.material;e.mass=old.mass;e.speed=old.speed;e.diameter=old.diameter;}else{e.power=old.power;e.radius=old.radius;}
  }
  if(e.projectile){
   float advance=maxv(2.f,e.diameter*5/scene.dims.unit());
   if(index>=0)advance=clamp((scene.form[index]==CUBOID?entry-.01f:dot(scene.center(index)-cam.p,dir)-.53f)
      -e.ballRadius()/scene.dims.unit(),0.f,advance);
   e.p=cam.p+dir*advance;
  }
  if(tool==1){e.p=cam.p+dir*entry;e.ball={};e.material=0;e.mass=0;e.speed=0;e.diameter=0;}
  eventIndex=scene.count;scene.events[scene.count++]=e;tab=2;modified=true;
 }
 // Keep the broken/intact state in the background of modal dialogs.
 void pausedView(int w,int h){
  renderer.draw(cam,poses,scene,-1,w,h,nullptr,nullptr,nullptr,t,false,nullptr,nullptr,nullptr,
                0,-1,nullptr,nullptr,mode==PLAYBACK?&sim.connections:nullptr);
 }
 void frame(int winW,int winH,double dt){
  widthPx=winW;heightPx=winH;clock+=dt;
  S=minv(winW/1220.f,winH/760.f);S=minv(S,maxv(1.f,winH/900.f));
  W=winW/S;Ht=winH/S;input.x=mouseX/S;input.y=mouseY/S;
  item=0;modified=false;if(!input.hold)dragItem=0;
  auto& p=input.press;auto& k=input.key;
  renderer.air=options.air;
  if(closing){
   audio.pause();closePanel();pausedView(winW,winH);
   renderer.overlay();input.reset();return;
  }
  if(mode==PLAYBACK&&issue==NO_ISSUE){
   if(p['V']&&exporting==CLOSED)showVideo();
   if(exporting!=CLOSED){videoPanel(winW,winH);return;}
  }
  if(offer||issue!=NO_ISSUE){
   audio.pause();if(offer)recoverPanel();else issuePanel();pausedView(winW,winH);
   renderer.overlay();input.reset();return;
  }
  if(fault&&hover(W*.5f+width(fault,14)*.5f-1.5f,building&&mode==EDIT?175.f:75.f,30,30)&&input.click){
   fault=nullptr;input.reset();
  }
  options.unitScale=scene.dims.unit();
  editDigits();
  if(mode==EDIT&&building&&map.itemEdit.open){objectFrame(winW,winH);return;}
  if(mode==EDIT&&!workshop.page&&!meter.dialog&&!environment.open&&!hidden&&!k[17]){
   if(building&&(p['M']||clicked(W*.5f-361,75,133,41)))openWorkshop(1);
   else if(p['P']||(building?clicked(9,Ht-60,130,52):clicked(W-433,11,115,35)))openWorkshop(2);
  }
  if(mode==EDIT&&workshop.page){workshopPanel(winW,winH);return;}
  if(mode==EDIT&&!meter.dialog&&!environment.open&&!hidden&&!k[17]&&
     (p['H']||(building?clicked(W*.5f+181,75,98,41):clicked(W-309,11,126,35)))){
   field.finish(true);map.cancel();environment={true,options.air,options.drag};
   input.reset();
  }
  if(mode==EDIT&&environment.open){airPanel(winW,winH);return;}
  if(mode!=BAKE&&!hidden&&!input.key[17]){
   meter.canLoad=!options.nodes&&LoadPath::available(scene);
   if(!meter.canLoad)meter.loads=false;
   if(meter.canLoad&&!meter.dialog&&!field.active()&&
      (p['U']||clicked(W*.5f+173,building&&mode==EDIT?127:81,101,31))){
    meter.loads=!meter.loads;meter.locked=meter.focus=-1;
    meter.info=meter.ruler=false;map.cancel();notice=nullptr;input.click=false;
   }
   if(p['I']){meter.info=!meter.info;meter.loads=false;}
   if(p['L']){meter.ruler=!meter.ruler;meter.loads=false;meter.points=0;map.cancel();meter.dialog=false;}
   if((meter.ruler||meter.dialog||meter.loads)&&p[27]){meter.reset();p[27]=false;}
  }
  if(meter.dialog&&mode==EDIT&&building){studioFrame(winW,winH,0);return;}
  if(mode==EDIT&&!building&&k[17]&&(p['S']||p['O'])){
   bool save=p['S'];enterStudio();fileCommand(save,false);p['S']=p['O']=false;
  }
  if(mode==PLAYBACK&&!options.nodes&&!hidden){
   if(p['X']||clicked(343,11,122,35)){
    fxOpen=!fxOpen;input.click=false;
    if(fxOpen){showMass=heat.active=heat.menu=meter.info=meter.loads=meter.ruler=false;}
   }
   if(fxOpen&&p[27]){fxOpen=false;p[27]=false;}
   if(p['M']||p['B']||p['H']||meter.info||meter.loads||meter.ruler||clicked(18,76,268,34))fxOpen=false;
  }
  if(mode==PLAYBACK&&!hidden&&heat.active&&heat.menu&&p[27]){heat.menu=false;p[27]=false;}
  if(p[27]&&mode!=EDIT){edit();p[27]=false;}
  if(mode!=BAKE){
   if(mode==EDIT){
    if(!building&&(p['B']||(!hidden&&clicked(343,11,132,35)))){enterStudio();input.click=false;p['B']=false;}
    if(building&&p['B']){map.cancel();building=false;hidden=false;edit();}
    if(building){studioFrame(winW,winH,dt);return;}
   }
   if(p[9]){hidden=!hidden;meter.reset();}
   if(p['F']){if(scene.preset==3)mapFocus();else cam.frame(scene.preset);}
   if(mode==EDIT){
    for(int i=0;i<3;i++)if(p['1'+i]){tool=i;if(tool){tab=2;eventIndex=-1;}}
    if(p[32])start(false);
   }else{
    if(p['J'])jumpToShot();
    if(p['K'])inspectCrater();
    if(p['G'])options.detail.grid=!options.detail.grid;
    if(p['M'])showMass=!showMass;
    if(p['N']&&options.nodes)wires=!wires;
    if(p[32])play();if(p[37])stepFrame(-1);if(p[39])stepFrame(1);
    // A fast projectile must be picked where the user saw it.
    // Prime the audio queue at the first frame. A joint can already
    // fail a fraction of a millisecond after playback starts.
    if(playing&&!input.click&&!p[32]&&!firstReplayFrame){
     t+=dt*speed();if(t>=sim.recordedTime()){t=sim.recordedTime();playing=false;}
    }
    firstReplayFrame=false;
   }
  }else if(p['F']){if(scene.preset==3)mapFocus();else cam.frame(scene.preset);}
  {
   if(input.right){
    cam.yaw+=input.dx*.004f;cam.tilt=clamp(cam.tilt-input.dy*.004f,-1.535f,1.535f);
    cam.basis();
   }
   if(input.wheel&&!(mode==PLAYBACK&&fxOpen&&!hidden&&hover(18,117,290,379))&&(hidden||mode!=EDIT||input.x<W-345||input.y>653))
    cam.speed=clamp(cam.speed*float(pow(1.19,input.wheel)),.3f,90.f);
   if(!field.active())cam.p+=(cam.d*float(k['W']-k['S'])+cam.r*float(k['D']-k['A'])+V{0,float(k['E']-k['Q']),0})*
    (float(minv(dt,.09))*cam.speed*(k[16]?3.f:1.f));
   cam.p.y=maxv(cam.p.y,.18f);
  }
  cam.xoff=mode==EDIT?-22.f/W:0;
  cam.focal=scene.preset==1?1.f:mode==EDIT?clamp((W-620.f)/Ht*1.14f,.38f,1.04f):clamp(W/Ht*.72f,.55f,1.16f);
  if(!hidden&&mode!=BAKE){
   header();
   if(mode==EDIT){
    markers();sidebar();if(!meter.loads)rightPanel();summary();
    if(selected>=0&&!meter.ruler&&!meter.loads){
     char msg[90];formatText(msg,"Блок № %d   /   %s   /   %.1f кг",selected+1,scene.title(selected),double(scene.bakeMass(selected,options)));
     box(W*.5f-184,122,268,34,panel);label(W*.5f-50,139,msg,14,white,1);}
   }else if(mode==PLAYBACK){timeline();}
   if(mode!=BAKE){
    float y=Ht-(mode==EDIT?147:187);
    const char* s=mode==PLAYBACK&&craterShot()>=0?
     "ПКМ    Обзор     WASD    Полёт     Q / E    Высота     K    Кратер     F    К сцене     Tab    Панели":
     "ПКМ    Обзор      WASD    Полёт      Q / E    Высота      F    К сцене      Tab    Панели";
    if(mode==PLAYBACK&&!meter.ruler&&scene.count&&craterShot()<0)
     s="ЛКМ    Выбрать тело или снаряд     ПКМ    Обзор     WASD    Полёт     F    К сцене     Tab    Панели";
    if(mode==PLAYBACK&&sim.fasteners.count)s=fastenerMap()?
     "ЛКМ    Выбрать маркер     B    Закрыть карту крепежа     ПКМ    Обзор     WASD    Полёт":
     "ЛКМ    Выбрать объект     B    Прочность крепежа     ПКМ    Обзор     WASD    Полёт     F    К сцене";
    if(meter.loads)s="ЛКМ   Закрепить показания      ПКМ   Обзор      U   Закрыть нагрузки";
    float w=width(s,13)+36;box(W*.5f-w*.5f-42,y,w,34,0xd8141b23);label(W*.5f-42,y+17,s,13,white,1);
   }
  }
  if(mode==BAKE){
   if(job.live){
    auto& v=job.views[job.front];
    overlay(v,started?v.saved:job.initial,job.disable.get()!=0,seconds()-job.startTime,started?v.shards:0);
   }else overlay(sim,recovery,sim.sleepDisabled,started?sim.elapsed:0.,0);
   input.click=false;
  }
  if(mode==PLAYBACK&&!readFrame()){
   audio.pause();pausedView(winW,winH);
   renderer.overlay();input.reset();return;
  }
  if(mode==PLAYBACK&&playing&&replaySound())
   audio.tick(sim.lattice.debris.log,t,speed(),cam.p,cam.r);
  else audio.pause();
  if(mode==PLAYBACK&&!hidden&&fxOpen)fxPanel();
  if(mode==PLAYBACK){heatInput();pointer();}
  if(!hidden&&mode==PLAYBACK){connectionOverlay(true);nodeOverlay();massOverlay();if(!meter.loads)inspector();}
  if(!hidden&&mode!=BAKE)instruments();
  bool mapped=mode==PLAYBACK&&heat.active&&readHeat();
  if(!hidden&&mode==PLAYBACK)heatPanel();
  if(mode==EDIT)pointer();
  if(modified){sim.estimate=0;map.dirty=true;}
  if(notice&&clock<noticeUntil){float w=width(notice,15)+52;box((W-w)*.5f,120,w,43,panel);label(W*.5f,141,notice,15,orange,1);}
  faultBanner();
  if(mode==BAKE&&job.live){
   auto& v=job.views[job.front];
   if(!started)renderer.draw(cam,poses,scene,-1,winW,winH);
   else renderer.draw(cam,v.now,v.scene,-1,winW,winH,nullptr,v.opt.nodes?v.lattice.shape:nullptr,
    (v.opt.nodes||v.opt.slabChips())?&v.lattice.debris:nullptr,double(v.tick)/(v.opt.hz*v.opt.sub),!options.detail.grid,
    v.flights,&v.opt,&v.structure,0,-1,nullptr,nullptr,&v.connections,true,v.ends);
   renderer.overlay();input.reset();return;
  }
  if(mode==BAKE&&started&&sim.busy){
   renderer.draw(cam,sim.now,sim.scene,-1,winW,winH,nullptr,sim.opt.nodes?sim.lattice.shape:nullptr,
    (sim.opt.nodes||sim.opt.slabChips())?&sim.lattice.debris:nullptr,double(sim.tick)/(sim.opt.hz*sim.opt.sub),!options.detail.grid,
    sim.flights,&sim.opt,&sim.structure,0,-1,nullptr,nullptr,&sim.connections,true);
   renderer.overlay();input.reset();return;
  }
  renderer.draw(cam,poses,scene,meter.loads?meter.focus:selected,winW,winH,nullptr,mode==PLAYBACK&&options.nodes?recorded:nullptr,
   mode==PLAYBACK&&(options.nodes||options.slabChips())?&sim.lattice.debris:nullptr,t,!options.detail.grid,
   mode==PLAYBACK?sim.flights:nullptr,&options,&sim.structure,0,mode==PLAYBACK&&!meter.loads?selectedShot:-1,
   mapped?heat.bodyColors:nullptr,mapped?heat.shotColors:nullptr,mode==PLAYBACK?&sim.connections:nullptr);renderer.overlay();input.reset();
 }
};
inline void Application::resumeRun(){
 offer=replaceSave=false;issue=NO_ISSUE;
 map.history.mark(scene,&options);
 if(!recovery.restore(sim,file,scene,options)){
  edit();fault="Не удалось прочитать точку восстановления. Файлы оставлены на диске";return;
 }
 field.finish(false);meter.reset();map.reset(scene);map.copied=0;map.dirty=true;
 building=hidden=measure=playing=scrub=false;selected=selectedShot=-1;notice=nullptr;
 mapChanged(true);syncTools();setMaterial(0);started=true;mode=BAKE;
 for(int i=0;i<scene.n;i++)poses[i]=scene.pose(i);
}
inline void Application::recoverPanel(){
 auto& h=recovery.last;
 float x=W*.5f-278,y=Ht*.5f-119;
 rect(0,0,W,Ht,0x9909121b);box(x,y,556,238,0x151d27,10);
 label(x+25,y+32,"Продолжить расчёт?",21);
 char s[188];
 formatText(s,"%s    /    Шаг %d из %d",h.scan?"Поиск зон разрушения":"Симуляция",h.tick,h.end);
 label(x+25,y+78,s,16,orange);
 formatText(s,"%d блоков    /    %d кадров    /    %.1f с расчёта",h.blocks,h.frames,h.elapsed);
 label(x+25,y+109,s,15);
 label(x+25,y+146,replaceSave?"Новый расчёт удалит прежнюю точку восстановления.":"Закройте окно, чтобы оставить точку на потом.",14,muted);
 bool close=closeX(x+510,y+17)||input.press[27];
 bool fresh=replaceSave&&btn(x+24,y+178,236,39,"Удалить и начать новый",0,14);
 bool resume=btn(x+270,y+178,262,39,"Продолжить     Enter",2,15)||input.press[13];
 if(close){offer=replaceSave=false;}
 else if(fresh){offer=replaceSave=false;recovery.discard();start(false);}
 else if(resume)resumeRun();
}
#include "video_panel.hpp"
#include "impact_panel.hpp"
#include "workshop.hpp"
#include "environment.hpp"
#include "sandbox.hpp"
#include "load_panel.hpp"
#include "object_panel.hpp"
#include "instruments.hpp"
static Application app;
