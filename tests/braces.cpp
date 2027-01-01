#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static MapEditor m;
static MapFile file;
static Scene s,loaded;
static Options opt;
static Simulation sim;
static void put(V center,V span,int kind,float angle=0){
 Paint p=palette[kind==COLUMN?0:2].paint;
 p.form=CUBOID;p.span=span;p.member.kind=kind;
 if(kind)p.member.align(kind==COLUMN?2:1);
 if(angle)p.orientation=axisTurn({0,0,1},angle);
 center.y+=m.floorPlane;Cell cell;
 assert(m.freePosition(s,center,p,cell)&&m.colliding(s,cell,p)<0);
 m.append(s,cell,p);s.fromDensity(s.n-1);
}
static void reset(){
 opt.defaults();s.make(3);m.defaults();m.reset(s);m.history.clear();m.dirty=false;
 put({0,1.71f,0},{.60f,3.42f,.5f},COLUMN);
 put({1.4f,3.17f,0},{2.2f,.5f,.5f},BEAM);
 s.joints[s.jointCount++]={0,1,100};
}
static auto post(){return m.pickedFace(s,0,1,0,{.3f,m.floorPlane+1.42f,0});}
static auto seat(){return m.pickedFace(s,1,-2,0,{1.8f,m.floorPlane+2.92f,0});}
static void checkJoint(int k){
 JointSite site;auto c=s.joints[k];
 assert(c.kind==BOLT&&jointSite(s,c,site)&&!solidsOverlap(s,c.a,c.b));
 assert(ab(site.area-.16f*.16f*root(2.f))<.00001f);
}
static void saveAndBake(){
 assert(file.encode(s,opt)&&file.data.version==19);
 auto bytes=file.size();
 assert(!file.verify(bytes-1)&&file.verify(bytes));file.unpack(loaded,opt);
 assert(samePaint(loaded.paint(2),s.paint(2))&&loaded.jointCount==s.jointCount);
 auto* raw=(byte*)&file.data+file.mitreOffset(2);
 Mitre bad={{1,0,0},{}};
 memcpy(raw,&bad,sizeof(bad));file.data.checksum=file.checksum();
 assert(!file.verify(bytes));
 for(int flex=0;flex<=1;flex++){
  opt.duration=1;opt.flex=flex;opt.quality=2;
  assert(sim.begin(loaded,opt));
  assert(sim.n==(flex?MemberMesh::estimate(loaded):loaded.n));
  float mass=0;V moment={};
  for(int i=0;i<sim.n;i++)if((flex?sim.mesh.source[i]:i)==2){
   mass+=sim.scene.kg[i];moment+=sim.scene.center(i)*sim.scene.kg[i];
   if(sim.scene.mitre[i].any())assert(sim.body[i].form==MITRE_FORM);
  }
  assert(ab(mass-s.kg[2])<.001f&&len(moment*(1/mass)-s.center(2))<.00001f);
  for(int k=0;k<sim.connections.firstCut;k++){JointSite site;assert(jointSite(sim.scene,sim.scene.joints[k],site));}
  while(sim.busy)assert(sim.step());
  for(int i=0;i<sim.n;i++)assert(len(sim.now[i].p)<100);
  sim.stop();
 }
}
static void dynamics(){
 Paint ink=s.paint(2);auto pose=s.pose(2);
 Particle a={},b={};a.radii=axis3(ink.span*.5f);loadMitre(a,ink);orient(a,pose.q);
 b.form=CUBOID;b.radii=axis3(s.halfSize(0));orient(b,s.rotation(0));
 V d=pose.p-s.center(0);Axis n;float h;
 assert(!solidContact(&a,&b,axis3(d+V{.001f,0,0}),&n,&h,0));
 assert(solidContact(&a,&b,axis3(d-V{.001f,0,0}),&n,&h,0));
 assert(ab(h-.001f)<.00001f&&n.x>.99999f);
 b.form=SPHERE;b.radii={.01f,.01f,.01f};
 V target=seat().point+V{.03f,0,0};
 assert(!solidContact(&a,&b,axis3(pose.p-target-V{0,.011f,0}),&n,&h,0));
 assert(solidContact(&a,&b,axis3(pose.p-target-V{0,.009f,0}),&n,&h,0));
 assert(n.y<-.99999f&&ab(h-.001f)<.00001f);
 for(int i=0;i<4;i++)ink.yaw();
 assert(ink.mitre.same(s.mitre[2])&&ink.validSpan());
}
static void pressureExample(){
 Options o;o.defaults();o.flex=1;o.gravity=10;o.duration=5;o.air.vacuum=1;
 s.make(3);s.dims.edge=blockSide;
 for(int k=0;k<2;k++){
   s.add(k?2:-2,0,0,1500);
   s.form[k]=CUBOID;s.span[k]={.5f,1.8f,.5f};s.member[k].kind=COLUMN;s.member[k].align(2);
   s.name[k]=k?ObjectName{"Под грузом"}:ObjectName{"Без груза"};
 }
 s.add(2,3,0,1000);s.form[2]=CUBOID;s.span[2]={.5f,.5f,.5f};
 s.surface[2]=palette[3].paint.surface;s.name[2]={"Груз 1000 кг"};
 s.joints[s.jointCount++]={1,2,100,GLUE,2,50,50};
 assert(file.encode(s,o));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Section-Pressure.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 o.defaults();
 file.unpack(s,o);assert(o.duration==5&&o.gravity==10&&o.flex);assert(sim.begin(s,o));
 while(sim.busy)assert(sim.step());
 assert(!sim.connections.broken);
 for(int frame=60;frame<=300;frame+=60){
  auto p=sim.cache.at(frame);assert(p);auto vals=sim.cache.readings(p);
  printf("t=%.1f s",frame/60.f);
  for(int k=0;k<2;k++)for(int j=0;j<3;j++){
   int i=sim.mesh.id(k,j);float target=(3-j)*20000+k*40000;
   printf(" %.3f kPa",vals[i].pascals*.001f);assert(ab(vals[i].pascals-target)<.005f*target);
  }
  printf(" mass_pressure %.3f kPa\n",vals[2].pascals*.001f);
 }
 sim.stop();
}

int main(){
 sim.detect();reset();m.limitKN=120;
 auto a=post(),b=seat();
 assert(m.bracePreview(s,a,a).error);
 auto plan=m.bracePreview(s,a,b);
 assert(!plan.error&&plan.bolts==2&&!m.applyBrace(s,plan));
 assert(s.jointCount==3&&s.n==3&&m.history.cursor==1&&s.joints[1].limit==120);
 checkJoint(1);checkJoint(2);
 auto overlap=m.bracePreview(s,b,a);
 assert(overlap.error&&m.applyBrace(s,overlap)&&s.n==3&&m.history.cursor==1);
 dynamics();saveAndBake();
 reset();put({1.05f,2.17f,0},{1.88f,.16f,.16f},PLAIN,.7853981634f);
 s.name[2]={"Связь"};s.kg[2]=60;
 auto old=s.paint(2);float rho=s.density(2);
 V end=old.stock(s.home[2])-rotate(old.rotation(),{.94f,0,0});
 auto cut=m.cutPreview(s,2,seat());
 assert(!cut.error&&!cut.bolts&&!m.applyBrace(s,cut));
 Paint beam=s.paint(2);
 assert(len(beam.stock(s.home[2])-rotate(beam.rotation(),{beam.span.x*.5f,0,0})-end)<.00001f);
 assert(ab(s.density(2)-rho)<.001f&&s.jointCount==1&&s.name[2].length()>0);
 // A bevel without a point fastener must still round-trip via v19.
 assert(file.encode(s,opt)&&file.data.version==19);
 assert(m.cutPreview(s,2,seat()).error);
 m.cutBolt=true;auto lower=m.cutPreview(s,2,post());
 assert(!lower.error&&lower.bolts==1&&!m.applyBrace(s,lower));checkJoint(1);
 assert(s.jointCount==2&&file.encode(s,opt));
 reset();auto reverse=m.bracePreview(s,seat(),post());
 assert(!reverse.error&&!m.applyBrace(s,reverse));checkJoint(1);checkJoint(2);
 pressureExample();
 puts("Braces: mitres, SAT, sphere, cuts, two bolts, reversed picks, SBX 19 and flex remap PASS");
}
