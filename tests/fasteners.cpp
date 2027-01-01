#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>
static Simulation sim;
static Scene s;
static Options o;
static MapFile file;

static void reset(){
 s.make(3);o.defaults();o.duration=1;o.gravity=0;o.drag=0;
}
static void run(){while(sim.busy)assert(sim.step());}
static int box(int x,int y,V center,V span,int material){
 int i=s.n;s.add(x,y,0);
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span;
 p.shift=center-solidCenter(s.home[i],p);
 s.set(i,p);s.fromDensity(i);
 return i;
}
static void door(){
 reset();o.gravity=9.81f;o.duration=2;o.realisticCubes=1;
 s.add(0,0,0);s.fromDensity(0);
 box(0,1,{0,1.796f,0},{.26f,2.4f,.26f},3);
 box(1,1,{.73f,1.75f,.09f},{1.2f,2.1f,.08f},2);
 s.name[0]={"Основание"};s.name[1]={"Стойка"};s.name[2]={"Дверь"};
 s.joints[s.jointCount++]={0,1,10000};
 s.joints[s.jointCount++]={1,2,100,HINGE,2,100,15};
 s.joints[s.jointCount++]={1,2,100,HINGE,2,100,85};
 s.events[0]={{1.05f,1.85f,-1.7f},{0,0,1},0,0,.2f,9,10,1,.20f};s.count=1;
 assert(file.encode(s,o)&&file.data.version==18);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Hinges.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 assert(sim.begin(s,o));run();
 auto& c=sim.connections;
 auto pose=sim.now[2];
 printf("Door: movement %.6g, axis %.6g, peak %.6g/%.6g kN, %d broken\n",
   len(pose.p-s.center(2)),pose.q.y,c.peak[1],c.peak[2],c.broken);
 assert(!c.broken&&ab(pose.q.y)>.15f&&ab(pose.q.x)+ab(pose.q.z)<.01f);
 for(int k=1;k<=2;k++){
  JointSite a;assert(jointSite(s,s.joints[k],a));
  V p=pose.p+rotate(pose.q,a.point-s.center(2));
  assert(len(p-a.point)<.003f);
 }
 // Strength and motion are independent: the same hit now tears both pins.
 s.joints[1].limit=s.joints[2].limit=.05f;
 assert(sim.begin(s,o));run();
 assert(c.brokenAt[1]>=0&&c.brokenAt[2]>=0&&c.brokenAt[0]<0);
 assert(!sameSeam(&sim.body[1],2));
}
static void bondedRoof(){
 // The 6x6 roof mesh and the four walls have different tile widths.
 // Narrow patches near corners must not carry a rigid full-width reaction.
 reset();o.gravity=9.81f;o.flex=1;o.quality=1;o.realisticCubes=1;
 auto panel=[](int x,int y,int normal,V size,V center){
  int i=box(x,y,center,size,0);
  s.member[i].kind=SLAB;s.member[i].align(normal);
  return i;
 };
 int slab=panel(0,4,2,{6,.18f,6},{0,2.494f,0});
 s.name[0]={"Крыша"};
 for(int d=-1;d<=1;d+=2){
  panel(d*5,0,1,{.4f,2.4f,6},{2.8f*d,1.204f,0});
  panel(d*2,0,3,{5.2f,2.4f,.4f},{0,1.204f,2.8f*d});
 }
 for(int i=1;i<s.n;i++)s.joints[s.jointCount++]={slab,i,200,MORTAR,2,50,50};
 assert(file.encode(s,o)&&file.data.version==18);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Mortar.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 assert(sim.begin(s,o)&&sim.connections.firstCut>4);run();
 float low=10,high=0;
 for(int i=0;i<sim.n;i++)if(sim.mesh.source[i]==slab){
  low=minv(low,sim.now[i].p.y);high=maxv(high,sim.now[i].p.y);
 }
 printf("Mortar: 6 m slab on four walls, %.4g mm spread, %d broken\n",
        (high-low)*1000,sim.connections.broken);
 assert(!sim.connections.broken&&low>2.48f&&high-low<.005f);
 // A weak bed must still tear. Once gone, ordinary contact can bear load.
 for(int i=0;i<s.jointCount;i++)s.joints[i].limit=.01f;
 assert(sim.begin(s,o));
 for(int i=0;i<3;i++)assert(sim.step());
 assert(sim.connections.broken>0);
 for(int i=0;i<sim.connections.firstCut;i++)if(sim.connections.brokenAt[i]>=0){
  auto c=sim.scene.joints[i];
  assert(!sameSeam(&sim.body[c.a],c.b)&&!sameSeam(&sim.body[c.b],c.a));
 }
}
static void combined(){
 // Pull a block off its fixed neighbour. Reverse the order of the rows
 // and of the layer's endpoints. The same fasteners must fail each time.
 for(int reverse=0;reverse<2;reverse++){
  reset();o.realisticCubes=1;s.add(0,0,0);s.add(0,1,0);
  int bed=reverse?2:0,a=1,b=reverse?0:2;
  s.jointCount=3;
  s.joints[bed]={reverse,1-reverse,100,GLUE,2,50,50};
  s.joints[a]={0,1,100,BOLT,2,20,50};
  s.joints[b]={0,1,100,BOLT,2,80,50};
  auto& c=sim.connections;
  auto pull=[&](float glue,float bolt){
   s.joints[bed].limit=glue;s.joints[a].limit=bolt;
   assert(sim.begin(s,o)&&!sim.structure.count&&sameSeam(&sim.body[0],1));
   sim.body[1].vy=1;sim.awake=true;run();
   assert(c.brokenAt[b]<0&&len(sim.now[1].p-s.center(1))<.001f);
  };
  pull(100,100);
  assert(!c.broken&&c.peak[bed]>5&&c.peak[a]>1&&ab(c.peak[a]-c.peak[b])<.01f);
  float shared=c.peak[a];
  pull(5,100);
  assert(c.broken==1&&c.brokenAt[bed]>0&&c.peak[a]>shared&&c.peak[b]>shared);
  assert(!sameSeam(&sim.body[0],1));
  pull(100,1);
  assert(c.broken==1&&c.brokenAt[a]>0&&sameSeam(&sim.body[0],1));
 }
 // The layer initially restrains rotation. Once it tears, the surviving
 // pin must still provide its original free axis and collision filter.
 for(int kind=HINGE;kind<=BALL_JOINT;kind++){
  reset();s.add(0,0,0);s.add(0,1,0);
  s.joints[s.jointCount++]={0,1,.1f,GLUE,2,50,50};
  s.joints[s.jointCount++]={0,1,100,byte(kind),2,50,50};
  assert(sim.begin(s,o));
  sim.body[1].omega={0,2,0};sim.awake=true;run();
  assert(sim.connections.broken==1&&sim.connections.brokenAt[0]>0);
  assert(ab(sim.now[1].q.y)>.7f&&sameSeam(&sim.body[0],1));
 }
}
static void layeredBeams(){
 // The bed splits into three patches. Each bolt lands in an outer
 // patch. After either set tears, both beams still share momentum.
 for(int weakBed=0;weakBed<2;weakBed++){
  reset();o.flex=1;
  for(int i=0;i<2;i++){
   box(0,i,{0,1.05f+.3f*i,0},{1.8f,.3f,.3f},3);
   s.member[i].kind=BEAM;s.member[i].align(1);
  }
  s.joints[s.jointCount++]={0,1,weakBed?.2f:1000.f,byte(weakBed?MORTAR:MONOLITH),2,50,50};
  for(int u=15;u<=85;u+=70)
   s.joints[s.jointCount++]={0,1,weakBed?1000.f:.2f,BOLT,2,byte(u),50};
  assert(sim.begin(s,o)&&sim.connections.firstCut==5);
  for(int i=0;i<sim.n;i++)if(sim.mesh.source[i]==1)sim.body[i].vy=.5f;
  sim.awake=true;run();
  auto& c=sim.connections;
  assert(c.broken==(weakBed?3:2));
  for(int k=0;k<c.firstCut;k++)
   assert((c.brokenAt[k]>0)==(surfaceJoint(sim.scene.joints[k].kind)==bool(weakBed)));
  for(int i=0;i<sim.n;i++)assert(ab(sim.body[i].vy-.25f)<.005f);
 }
}
static void rotation(int kind,int axis,bool free){
 reset();s.add(0,0,0);s.add(0,1,0);
 s.joints[s.jointCount++]={0,1,1.e6f,byte(kind),byte(axis),50,50};
 assert(sim.begin(s,o)&&sim.structure.count==0);
 sim.body[1].omega={0,2,0};sim.awake=true;
 run();
 assert(!sim.connections.broken);
 assert(free?ab(sim.now[1].q.y)>.7f:ab(sim.now[1].q.y)<.01f);
 // A later failure does not reactivate the implicit bond.
 o.realisticCubes=1;s.joints[0].limit=.01f;
 assert(sim.begin(s,o)&&sim.structure.count==0);
 sim.body[1].vy=20;sim.awake=true;run();
 assert(sim.connections.broken==1&&sim.now[1].p.y>10);
}
static void connectorResponse(){
 reset();s.add(0,0,0);s.add(0,1,0);
 s.jointCount=1;
 auto pull=[&](int kind,float load){
  s.joints[0]={0,1,10,byte(kind),2,50,50};
  assert(sim.begin(s,o));
  auto& r=sim.connections;
  return r.fastenerLoad(0,s.joints[0],{{0,load*1000,0},{}},1,1);
 };
 assert(pull(NAIL,5)>10&&pull(SCREW,5)<10);
 assert(pull(MORTAR,3)>10&&pull(MORTAR,-3)<10);
 assert(pull(GLUE,3)<10&&pull(TENON,3)>10);
 for(int k=1;k<ROPE;k++){ // Face fasteners in SBX 18
  assert(pull(k,1)>0&&file.encode(s,o));
  assert(sim.step()&&!sim.connections.broken);
 }
 o.nodes=true;assert(!sim.begin(s,o));
}
int main(){
 sim.detect();door();bondedRoof();combined();layeredBeams();
 rotation(HINGE,2,true);rotation(HINGE,1,false);rotation(BALL_JOINT,3,true);rotation(BOLT,2,false);
 connectorResponse();sim.stop();
 puts("Door, free pins, mixed fasteners, split beds and independent failure PASS");
}
