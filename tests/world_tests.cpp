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
static float freeResponse(int sub,int side){
 // A sub-threshold hit excites an intact, symmetric stack. It must move
 // through equilibrium, reverse direction and settle without losing blocks.
 bridge.make(3);
 for(int y=0;y<10;y++)for(int x=-1;x<=1;x++)for(int z=-1;z<=1;z++)
  bridge.add(float(x),float(y),float(z));
 bridge.events[bridge.count++]={{side*1.1f,5.25f,0},{},2.4f,2.1f,.25f,0,0,0};
 Options o;o.defaults();o.duration=6;o.sub=sub;run(o);
 float low=0,high=0,tail=0;int roof=85;
 for(int k=0;k<world.cache.frames;k++){
  float x=world.cache.at(k)[roof].p.x;
  if(k<=15)assert(ab(x)<.00001f);
  if(k>300)tail=maxv(tail,ab(x));
  low=minv(low,x);high=maxv(high,x);
 }
 printf("Flex intact: side %d, sub %d, min/max %.5f/%.5f m, tail %.5f m, released %d\n",
  side,sub,low,high,tail,world.moving);fflush(stdout);
 assert(!world.moving&&low<-.004f&&high>.004f&&tail<.45f*maxv(-low,high));
 assert(world.cache.at(24)[roof].p.x*side<0);
 return maxv(high,-low);
}
enum class Response { Stable, Fracture, Tip };
static void overload(float joint,float load,Response outcome){
 // The centre is still inside the footing, but bending puts the far edge
 // in tension. Reducing the lower joint alone must change the outcome.
 bridge.make(3);
 bridge.add(0,0,0);bridge.add(-1,1,0);bridge.add(0,1,0);bridge.add(1,1,0,load*blockKg);
 bridge.surface[0].bond=joint;
 bridge.events[bridge.count++]={{.9f,.9f,0},{},.1f,.5f,.05f,0,0,0};
 Options o;o.defaults();o.duration=3;
 assert(world.begin(bridge,o));
 int lost=0;
 while(world.busy){assert(world.step());if(world.moving&&!lost)lost=world.tick;}
 printf("Flex overload: mass %.2f, bond %.2f, first release tick %d, damage %.3f\n",load,joint,lost,world.fatigue[2]);fflush(stdout);
 if(outcome==Response::Fracture)assert(lost>2&&world.fatigue[2]>=1);
 else if(outcome==Response::Tip)assert(lost>2&&world.fatigue[2]<1&&world.pieceCount&&world.pieces[1].toppling);
 else assert(!lost&&world.fatigue[2]<1);
}
// A section rebuild must not pull the roof back to the edit pose.
// A lateral pulse is followed by local loss of support during the swing.
static void continuity(bool changeCourse,int sub){
 bridge.make(1);
 bridge.events[bridge.count++]={{1.8f,12.15f,2.7f},{},1.6f,5.35f,.65f,0,0,0};
 Options o;o.defaults();o.duration=2;o.sub=sub;
 assert(world.begin(bridge,o));
 int roof=bridge.n-1;
 while(world.tick<o.hz*sub*11/10)assert(world.step());
 int oldRoot=world.owner[roof];assert(oldRoot>=0);
 int from=world.modes[oldRoot].section.level;
 V x=world.now[roof].p,v=vel(world.body[roof]);
 assert(len(x-bridge.home[roof])>.015f&&len(v)>.001f);
 if(changeCourse){
  for(int i=0;i<bridge.n;i++){
   V p=bridge.home[i];
   if(p.y>4.8f&&p.y<5.4f&&p.x>1.7f)world.release(i,{2,0,0});
  }
 }else world.release(0,{-2,0,0});
 world.recheck=true;
 assert(world.step());
 int root=world.owner[roof];assert(root>=0);
 int to=world.modes[root].section.level;
 V step=world.now[roof].p-x;
 float dt=1.f/(o.hz*sub),error=len(step-v*dt);
 printf("Recoil: course %d->%d, root %d->%d, sub %d, displacement %.6f m, step %.6f m, prediction error %.7f m, speed %.4f -> %.4f m/s\n",
   from,to,oldRoot,root,sub,len(x-bridge.home[roof]),len(step),error,len(v),len(vel(world.body[roof])));fflush(stdout);
 if(changeCourse)assert(from!=to);else assert(root!=oldRoot);
 assert(error<.002f/sub);
}
// Scan the entire interval, including the two adjacent 60 Hz samples
// around 1.44 s. A frozen roof or one that detached early cannot pass.
static void traceSide(float x,float y,float power,float radius){
 bridge.make(1);bridge.events[bridge.count++]={{x,y,2.7f},{},power,radius,.65f,0,0,0};
 Options o;o.defaults();o.duration=2;assert(world.begin(bridge,o));
 int roof=bridge.n-50;float peak=0,swing=0;int frame=0;int from=0,to=0,changes=0;
 while(world.busy){
  V p=world.now[roof].p,v=vel(world.body[roof]);int r=world.owner[roof];
  int level=r>=0?world.modes[r].section.level:0;
  assert(world.step());
  assert(!world.body[roof].live);
  int root=world.owner[roof],next=root>=0?world.modes[root].section.level:0;
  V recorded=world.cache.at(world.tick)[roof].p;
  assert(len(recorded-world.now[roof].p)<1.e-6f);
  float jump=len(recorded-p-v*(1.f/60));
  if(world.tick>60){
   swing=maxv(swing,len(recorded-bridge.home[roof]));
   if(level!=next)changes++;
  }
  if(world.tick==61||world.tick==86||world.tick==87||world.tick==108)
   printf("Recoil frame %d: course %d->%d, deflection %.5f m, step %.5f m, speed %.4f m/s\n",
    world.tick,level,next,len(recorded-bridge.home[roof]),len(recorded-p),len(vel(world.body[roof])));

  if(world.tick>40&&jump>peak){peak=jump;frame=world.tick;from=level;to=next;}
 }
 printf("Recoil scan: x=%.1f y=%.1f power %.1f r=%.2f max error %.5f m at %d, course %d -> %d, moving %d\n",
  x,y,power,radius,peak,frame,from,to,world.moving);fflush(stdout);
 assert(peak<.01f&&swing>.05f&&changes>0);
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
 if(world.pieceCount){
  Piece& piece=world.pieces[1];
  printf("Flex release: centre (%.2f %.2f %.2f), pivot (%.2f %.2f %.2f), angle %.2f speed %.3f\n",
   piece.home.x,piece.home.y,piece.home.z,piece.pivot.x,piece.pivot.y,piece.pivot.z,piece.angle,piece.speed);
 }
 printf("Sway side impact: roof peak %.6f m at frame %d, moving %d, pieces %d\n",peak,frame,world.moving,world.pieceCount);
 fflush(stdout);
 int ruptures=0;
 for(int i=0;i<bridge.n;i++)ruptures+=world.fatigue[i]>=1;
 printf("Flex weakened tower: failed joints %d, final roof Y %.3f m\n",ruptures,world.cache.at(world.cache.frames-1)[roof].p.y);fflush(stdout);
 assert(peak>.005f&&peak<20.f&&ruptures>0&&world.cache.at(world.cache.frames-1)[roof].p.y<12.f);
 for(int i=0;i<6;i++){
  V p=world.cache.at(i*opt.rate)[roof].p-bridge.home[roof];
  auto m=world.cache.massAt(i,opt.rate);
  printf("Flex t=%d: roof dx/z %.4f / %.4f, angle %.4f deg, demand %.2f\n",i,p.x,p.z,m.angle*57.2958,m.demand);
 }
 float amplitude=freeResponse(1,1);
 assert(ab(freeResponse(4,1)-amplitude)<.06f*amplitude);
 freeResponse(1,-1);
 // The higher mass can move the centre outside the joint before
 // fracture. Check both limit states and their intact controls.
 overload(1,3.25f,Response::Stable);overload(.3f,3.25f,Response::Tip);
 overload(1,2.9f,Response::Stable);overload(.3f,2.9f,Response::Fracture);
 traceSide(2.4f,11.1f,20,4.7f);
 traceSide(1.8f,11.1f,18,4.7f);
 continuity(true,1);continuity(false,1);continuity(true,4);
 world.stop();
}
