#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options opt;
static Simulation sim;
static MapFile file;

static void reset(){
 s.make(3);s.dims.edge=1;
 opt.defaults();m.defaults();m.reset(s);
}
// Specify centres, spans and test velocities in SI units.
static void put(V center,V span,int material,float kg,int kind=PLAIN,float yaw=0){
 float scale=1/s.dims.unit();
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span*scale;p.kg=kg;
 p.member.kind=kind;if(kind==SLAB)p.member.align(2);
 if(yaw)p.orientation=axisTurn({0,1,0},yaw);
 center=center*scale;center.y+=m.floorPlane;
 Cell cell;assert(m.freePosition(s,center,p,cell)&&m.colliding(s,cell,p)<0);
 m.append(s,cell,p);
}
static void example(){
 reset();
 for(int k=0;k<2;k++){
  float sign=k?1.f:-1.f,x=sign*2.15f,h=k?.30f:0;
  put({x,1+h,0},{2,2,2},0,20000);
  put({x+sign*1.2f,2.07f+h,0},{2.2f,.14f,2},2,400,SLAB);
  s.name[2*k]=k?ObjectName{"20 т на плите"}:ObjectName{"20 т на полу"};
  s.name[2*k+1]={"Доска 400 кг"};
  s.joints[k]={2*k,2*k+1,100,REBAR,2,50,50};
  JointSite site;assert(jointSite(s,s.joints[k],site));
 }
 s.jointCount=2;
 put({2.15f,.15f,0},{3.2f,.3f,2.6f},0,5990.4f,SLAB);
 s.name[4]={"Бетонная плита"};
 assert(file.encode(s,opt)&&file.verify(file.size()));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Supports.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 file.unpack(s,opt);
 assert(s.n==5&&s.jointCount==2&&opt.duration==10&&!opt.flex);
}
static void bake(){
 while(sim.busy)assert(sim.step());
 assert(sim.cache.frames==opt.frames());
}
struct Motion {float degrees,mm;};
static Motion peakMotion(int first,int end){
 Motion peak={};
 for(int f=0;f<sim.cache.frames;f++){
  auto p=sim.cache.at(f);assert(p);
  for(int i=first;i<end;i++){
   V up=rotate(p[i].q,{0,1,0});
   float angle=float(atan2(root(up.x*up.x+up.z*up.z),up.y)*57.295779513);
   float distance=len(p[i].p-sim.scene.center(i))*s.dims.unit()*1000;
   assert(angle>=0&&distance>=0);
   peak.degrees=maxv(peak.degrees,angle);peak.mm=maxv(peak.mm,distance);
  }
 }
 return peak;
}
static void cantilevers(int flex,int quality){
 opt.flex=flex;opt.quality=quality;
 assert(sim.begin(s,opt));
 assert(sim.n==(flex?MemberMesh::estimate(s):s.n));
 bake();
 // The centre of mass moves only 400 * 1.2 / 20400 m from the
 // centre of each 2 m wide base. Both blocks should stay level.
 for(int k=0;k<2;k++){
  auto peak=peakMotion(2*k,2*k+1);
  printf("support=%s flex=%d quality=%d bodies=%d duration=%ds peakTilt=%.6fdeg drift=%.5fmm rebar=%.2fkN breaks=%d\n",
         k?"slab":"floor",flex,quality,sim.n,opt.duration,peak.degrees,peak.mm,sim.connections.peak[k],sim.connections.broken);
  fflush(stdout);
  assert(peak.degrees<.02f&&peak.mm<1);
 }
 assert(!sim.connections.broken);
 sim.stop();
}
static void stackedSlabs(){
 // A wider slab with overhang in two directions. Rotating it in the
 // horizontal plane makes the contact polygon different on each tile.
 reset();opt.flex=1;opt.duration=4;
 put({0,.125f,0},{2.4f,.25f,2},0,2880,SLAB);
 put({.35f,.35f,.30f},{3.2f,.2f,2.6f},0,3993.6f,SLAB,.25f);
 assert(sim.begin(s,opt)&&sim.n>s.n);
 bake();
 auto peak=peakMotion(0,sim.n);
 printf("slabs yaw=.25rad flex=1 bodies=%d peakTilt=%.6fdeg drift=%.5fmm breaks=%d\n",
        sim.n,peak.degrees,peak.mm,sim.connections.broken);
 fflush(stdout);
 assert(peak.degrees<.1f&&peak.mm<1&&!sim.connections.broken);
 sim.stop();
}
static void tipping(){
 reset();opt.duration=2;
 put({0,.5f,0},{1.2f,1,1.2f},0,3600);
 // Remove the fastener and put the centre 0.30 m beyond the edge.
 put({.9f,1.1f,0},{2,.2f,1},2,400,SLAB);
 assert(sim.begin(s,opt));bake();
 auto peak=peakMotion(1,2);
 float drop=(s.center(1).y-sim.now[1].p.y)*s.dims.unit();
 printf("overhang peakTilt=%.3fdeg drop=%.3fm\n",peak.degrees,drop);
 assert(peak.degrees>30&&drop>.5f);
 sim.stop();
}
static void sliding(bool onSlab,float friction){
 reset();opt.duration=1;opt.drag=0;opt.friction=friction;
 put({0,onSlab?.5f:.2f,0},{.8f,.4f,.8f},0,300,SLAB);
 if(onSlab)put({0,.15f,0},{6,.3f,2},0,8640,SLAB);
 assert(sim.begin(s,opt));
 sim.body[0].vx=1.5f/s.dims.unit();
 bake();
 float distance=(sim.now[0].p.x-s.center(0).x)*s.dims.unit();
 float speed=sim.body[0].vx*s.dims.unit();
 printf("slide=%s friction=%.2f distance=%.3fm vx=%.3fm/s\n",onSlab?"slab":"floor",friction,distance,speed);
 if(friction)assert(distance>.01f&&distance<1&&ab(speed)<.3f);
 else assert(ab(distance-1.5f)<.01f&&ab(speed-1.5f)<.01f);
 sim.stop();
}
// Both spans terminate in the same column. A rigid loop through the
// roof, the two bolt/rebar pairs and the column used to concentrate
// startup torque at a single point before the supports saw gravity.
static void sharedColumn(){
 reset();opt.flex=1;opt.duration=2;opt.realisticCubes=0;
 put({0,1.5f,0},{.5f,3,.6f},0,2160,COLUMN);s.member[0].align(2);
 for(int sign=-1;sign<=1;sign+=2){
  int end=s.n,beam=end+1;
  put({4.5f*sign,1.5f,0},{.5f,3,.6f},0,2160,COLUMN);s.member[end].align(2);
  put({2.25f*sign,2.85f,0},{4,.3f,.6f},2,470,BEAM);s.member[beam].align(1);
  for(int support=0;support<=end;support+=end){
   s.joints[s.jointCount++]={support,beam,100,BOLT,2,35,50};
   s.joints[s.jointCount++]={support,beam,300,REBAR,2,65,50};
  }
 }
 put({0,3.05f,0},{9.5f,.1f,1.2f},0,2736,SLAB);
 s.joints[s.jointCount++]={2,5,100};
 s.joints[s.jointCount++]={4,5,100};
 for(int quality=1;quality<=2;quality++){
  opt.quality=quality;
  assert(sim.begin(s,opt));bake();
  auto motion=peakMotion(0,sim.n);
  printf("Shared column: quality=%d bodies=%d peak drift=%.5f mm breaks=%d\n",
         quality,sim.n,motion.mm,sim.connections.broken);
  assert(!sim.connections.broken&&motion.mm<5);
  sim.stop();
 }
 // A sufficiently weak seat must still release under self-weight.
 s.joints[0].limit=.01f;
 assert(sim.begin(s,opt));assert(sim.step());
 assert(sim.connections.brokenAt[0]>0);sim.stop();
}
int main(){
 sim.detect();
 example();
 cantilevers(0,1);
 cantilevers(1,1);
 cantilevers(1,2);
 sharedColumn();
 stackedSlabs();
 tipping();
 sliding(false,0);sliding(false,.58f);
 sliding(true,0);sliding(true,.58f);
 puts("Supports: cantilevers, stacked slabs, tipping and friction PASS");
}
