#include <initializer_list>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

// Reproduce the suspended deck using only normal editor events.
// Keep the west pier and remove the other three near their bases.
static Scene bridge;
static Simulation world;
static Pose sample[MAX_N];

static void charges(){
 bridge.make(2);
 for(float x : {-4.2f,4.2f,13.5f})
  bridge.events[bridge.count++]={{x,1.5f,1.5f},{},36.f,4.7f,.25f,0,0,0};
}
static float eastHeight(double seconds){
 assert(world.cache.sample(seconds,world.opt.rate,sample));
 int count=0;float sum=0;
 for(int i=0;i<bridge.n;i++){
  V p=bridge.home[i];
  if(p.x>6&&p.y>9){sum+=sample[i].p.y;count++;}
 }
 assert(count>0);return sum/count;
}
static void run(Options opt){
 assert(world.begin(bridge,opt));while(world.busy)assert(world.step());
}
static void contacts(){
 Particle a={},b={};
 orient(a,{0,0,0,1});
 orient(b,{0,0,.38268343f,.92387953f});
 Axis normal;float depth;
 // A rotated corner reaches beyond the old spherical approximation.
 assert(overlap3(a.axis,b.axis,ax(.66f,0,0),&normal,&depth));
 assert(depth>.045f&&depth<.065f);
 assert(!overlap3(a.axis,b.axis,ax(.75f,0,0),&normal,&depth));
 assert(extent3(b.axis,ax(0,1,0))>.41f);
}
int main(){
 contacts();
 world.detect();Options opt;opt.defaults();opt.duration=4;
 bridge.make(2);run(opt);
 assert(world.moving==0);
 float initial=eastHeight(0);
 assert(eastHeight(3.82)==initial);
 charges();run(opt);
 float before=eastHeight(.2),during=eastHeight(1),after=eastHeight(3.82);
 printf("East deck mean Y (m) at 0.20 / 1.00 / 3.82 s: %.3f / %.3f / %.3f\n",before,during,after);
 fflush(stdout);
 assert(before==initial);
 assert(after<initial-4.f);
 assert(during<initial-.4f);
 for(int i=0;i<bridge.n;i++){
  V p=bridge.home[i];
  if(p.x<-13&&p.y<.4f)assert(len(p-sample[i].p)<.001f);
 }
 // Without gravity there is no bending load on the remaining cantilever.
 opt.gravity=0;opt.duration=1;charges();run(opt);
 assert(eastHeight(.32)>initial-.02f);
 // High side impact leaves the footprint intact. The roof must respond,
 // even if the damaged masonry remains inside its support polygon.
 opt.defaults();opt.duration=6;
 bridge.make(1);bridge.events[bridge.count++]={{1.8f,12.15f,2.7f},{},23.f,5.35f,.25f,0,0,0};
 run(opt);
 int roof=bridge.n-1;
 float peak=0;int frame=0;
 for(int i=0;i<=opt.duration*opt.rate;i++){
  V d=world.cache.at(i)[roof].p-bridge.home[roof];
  if(len(d)>peak){peak=len(d);frame=i;}
 }
 printf("Sway side impact: roof peak %.6f m at frame %d, moving %d, pieces %d\n",peak,frame,world.moving,world.pieceCount);
 fflush(stdout);
 assert(peak>.005f);
 for(int i=0;i<6;i++){
  V p=world.cache.at(i*opt.rate)[roof].p-bridge.home[roof];
  auto m=world.cache.massAt(i,opt.rate);
  printf("Flex t=%d: roof dx/z %.4f / %.4f, angle %.4f deg, demand %.2f\n",i,p.x,p.z,m.angle*57.2958,m.demand);
 }
 world.stop();
}
