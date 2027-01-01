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
 for(int k=1;k<FASTENER_COUNT;k++){
  assert(pull(k,1)>0&&file.encode(s,o));
  assert(sim.step()&&!sim.connections.broken);
 }
 o.nodes=true;assert(!sim.begin(s,o));
}
int main(){
 sim.detect();door();
 rotation(HINGE,2,true);rotation(HINGE,1,false);rotation(BALL_JOINT,3,true);rotation(BOLT,2,false);
 connectorResponse();sim.stop();
 puts("Door with two pins, free axes, independent failure and fastener laws PASS");
}
