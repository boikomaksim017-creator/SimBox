#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>
static MapEditor m;
static Scene s,loaded;
static MapFile file;
static Options opt;
static Simulation sim;
static void reset(){
 opt.defaults();s.make(3);s.dims={blockSide,.5f};m.defaults();m.reset(s);m.history.clear();
 m.chooseMember(s,BEAM);
}
static void put(V center,V span,Q q={}){
 Paint p=palette[2].paint;p.form=CUBOID;p.span=span;p.member={BEAM};p.member.align(1);
 p.orientation=storedRotation(q.w?q:Q{0,0,0,1});
 center.y+=m.floorPlane;Cell cell;
 assert(m.freePosition(s,center,p,cell)&&m.colliding(s,cell,p)<0);
 m.append(s,cell,p);s.fromDensity(s.n-1);
}
static auto face(int i,int axis){return m.pickedFace(s,i,axis,0,s.center(i));}
static auto ground(float x=0,float z=0){return m.groundFace({x,0,z});}
static bool near(float a,float b){return ab(a-b)<.00002f;}
static void valid(MapEditor::BracePlan plan){
 if(plan.error)fprintf(stderr,"Unexpected rejection: %s\n",plan.error);
 assert(!plan.error);
 Scene& preview=m.history.temp;preview=s;
 assert(!m.applyBrace(preview,plan,true));
 assert(!m.applyBrace(s,plan));
 assert(s.n==preview.n&&s.jointCount==preview.jointCount);
 int k=s.n-1;
 assert(samePaint(preview.paint(k),s.paint(k))&&len(s.center(k)-preview.center(k))<.00001f);
 for(int j=0;j<s.jointCount;j++){
  JointSite site;assert(jointSite(s,s.joints[j],site)&&site.area>0);
 }
 for(int j=0;j<k;j++)assert(!solidsOverlap(s,j,k));
 assert(file.encode(s,opt)&&file.verify(file.size()));file.unpack(loaded,opt);
 assert(samePaint(s.paint(k),loaded.paint(k)));
}
static void checkBake(){
 for(int flex=0;flex<2;flex++){
  opt.flex=flex;opt.duration=1;opt.quality=2;
  assert(sim.begin(loaded,opt));
  while(sim.busy)assert(sim.step());
  for(int j=0;j<sim.n;j++)assert(len(sim.now[j].p)<100);
  sim.stop();
 }
}
static void overlap(){
 reset();put({0,1,0},{2,2,1});put({.75f,3,.25f},{1.5f,1,1});
 auto a=face(0,2),b=face(1,-2);Paint original=s.paint(0);
 auto p=m.insertPreview(s,a,b);
 assert(!p.bolts);valid(p);
 auto box=fitBounds(s.home[2],s.paint(2));
 assert(near(box.center.x,.5f)&&near(box.center.z,.125f)&&near(box.center.y,m.floorPlane+2.25f));
 assert(near(box.half.x,.5f)&&near(box.half.z,.375f)&&near(box.half.y,.25f));
 assert(near(paintVolume(s.paint(2),s.dims.edge),.375f));
 assert(samePaint(original,s.paint(0))&&s.jointCount==0);
 assert(m.undo(s,false,opt)&&s.n==2&&m.undo(s,true,opt)&&s.n==3);
 assert(m.undo(s,false,opt));m.insertJoint=GLUE;
 auto r=m.insertPreview(s,b,a);assert(samePaint(r.ink,p.ink));valid(r);
 assert(s.jointCount==2&&s.joints[0].kind==GLUE);
 checkBake();
}
static void wedge(bool sharp){
 reset();float angle=.72f;
 Q q=axisTurn({0,0,1},angle);
 V x=rotate(q,{1,0,0}),y=rotate(q,{0,1,0});
 float gap=.5f*y.y+(sharp?0.f:.16f);
 put(V{0,gap,0}+x,{2,1,.6f},q);
 m.insertJoint=BOLT;
 auto a=face(0,-1),b=ground(2,1);
 auto p=m.insertPreview(s,a,b),r=m.insertPreview(s,b,a);
 assert(samePaint(p.ink,r.ink));valid(p);
 assert(s.mitre[1].any()&&s.jointCount==1&&s.joints[0].b==0);
 V v[8];mitreCorners(s.paint(1),s.pose(1),v);
 for(auto c:v){
  assert(ab(c.x)<=ab(y.x)*.5f+fitTolerance&&ab(c.z)<=.30001f);
  assert(near(c.y,m.floorPlane)||near(dot(c-a.center,x),0));
 }
 assert(near(paintVolume(s.paint(1),s.dims.edge),gap*ab(y.x)*.6f));
 checkBake();
}
static void freeSeat(){
 // A free wedge must transmit compression through *both* real faces.
 reset();float slope=.24f;
 auto q=axisTurn({0,0,1},slope);
 put(V{0,.5f,0}+rotate(q,{0,.2f,0}),{1.4f,.4f,.6f},q);
 valid(m.insertPreview(s,face(0,-2),ground()));
 assert(!s.jointCount);
 opt.flex=0;opt.duration=1;
 assert(sim.begin(loaded,opt));
 for(int reverse=0;reverse<2;reverse++){
  if(reverse){
   auto p=sim.body[0];sim.body[0]=sim.body[1];sim.body[1]=p;
  }
  for(int j=0;j<2;j++){auto& b=sim.body[j];b.vy=-.01f;b.vx=b.vz=0;b.omega={};b.normalImpulse=0;}
  sim.hash(sim.body);
  sim.bearings.solve(sim.body,2,sim.grid,.001f,.6f);
  int floorCount=0,topCount=0;
  for(int j=0;j<sim.bearings.count;j++){
   auto pt=sim.bearings.points[j];
   assert(ab(pt.target)<.001f);
   if(pt.b<0)floorCount++;else topCount++;
  }
  assert(floorCount==4&&topCount>=3);
  assert(sim.body[reverse].normalImpulse>0&&sim.body[1-reverse].normalImpulse>0);
 }
 sim.stop();
}
static void opposed(){
 reset();put({0,.5f,0},{2,1,.6f});
 auto q=axisTurn({0,0,1},.75f);
 put(V{0,1.65f,0}+rotate(q,{1,0,0}),{2,.6f,.6f},q);
 m.insertJoint=ANCHOR;
 auto a=face(0,2),b=face(1,-1);valid(m.insertPreview(s,a,b));
 assert(s.jointCount==2&&s.joints[0].kind==ANCHOR);
 V v[8];mitreCorners(s.paint(2),s.pose(2),v);
 for(auto c:v){
  assert(ab(c.z)<=.30001f);
  if(near(c.y,m.floorPlane+1))assert(ab(c.x)<=1.00001f);
  else assert(near(dot(c-b.center,b.normal),0)&&ab(dot(c-b.center,unit(b.u)))<=len(b.u)+fitTolerance);
 }
}
static void rejected(){
 reset();put({0,.5f,0},{1,1,1});put({2,2,0},{1,1,1});
 assert(m.insertPreview(s,face(0,2),face(1,-2)).error);
 assert(m.insertPreview(s,ground(),ground(1)).error);
 assert(m.insertPreview(s,face(0,-2),ground()).error);
 assert(m.insertPreview(s,face(0,2),ground()).error);
 put({0,3,0},{1,1,1});put({0,1.5f,0},{.4f,.3f,.4f});
 assert(m.insertPreview(s,face(0,2),face(2,-2)).error);
 assert(!m.history.cursor&&s.n==4);
}
static void floorTools(){
 reset();put({0,1.5f,0},{.6f,3,.6f});
 auto floor=ground(-3),cap=face(0,2);
 for(int rev=0;rev<2;rev++){
  m.chooseMember(s,rev?I_BEAM:BEAM);
  Paint p=m.brush;Cell c;
  const char* error=m.groundSpan(s,rev?cap:floor,rev?floor:cap,p,c);
  if(error)fprintf(stderr,"%s\n",error);
  assert(!error);
  auto box=fitBounds(position(c,s.phase),p);
  assert(near(box.center.y-box.half.y,m.floorPlane));
 }
 Paint p=m.brush;Cell c;
 assert(!m.groundSpan(s,ground(-3),ground(-1),p,c));
 assert(m.groundSpan(s,floor,floor,p,c));
 m.chooseMember(s,BEAM);
 auto f=face(0,-1);
 valid(m.bracePreview(s,floor,f));
 assert(s.jointCount==1&&s.joints[0].b==0);
 assert(m.undo(s,false,opt));valid(m.bracePreview(s,f,floor));
 assert(s.jointCount==1&&s.joints[0].b==0);
 reset();put({0,1.4f,0},{2,.25f,.2f},axisTurn({0,0,1},.8f));
 m.cutBolt=true;
 auto before=s.paint(0);V fixed=before.stock(s.home[0])+rotate(before.rotation(),{1,0,0});
 valid(m.cutPreview(s,0,ground(4)));
 auto after=s.paint(0);auto box=fitBounds(s.home[0],after);
 assert(!s.jointCount&&near(box.center.y-box.half.y,m.floorPlane));
 assert(len(after.stock(s.home[0])+rotate(after.rotation(),{after.span.x*.5f,0,0})-fixed)<.00001f);
 assert(m.cutPreview(s,0,ground()).error);
}
int main(){
 sim.detect();overlap();wedge(false);wedge(true);freeSeat();opposed();rejected();floorTools();
 puts("Inserts: finite footprints, wedge, floor, undo, joints, save, rigid/flex bake PASS");
}
