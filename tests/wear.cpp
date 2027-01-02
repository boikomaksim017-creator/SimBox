#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>
static Simulation sim;
static Scene s;
static Options o;
static MapFile file;
static void box(int x,V center,V span,int material){
 int i=s.n;s.add(x,1,0);
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span;
 p.shift=center-solidCenter(s.home[i],p);s.set(i,p);s.fromDensity(i);
}
static void door(float capacity){
 s.make(3);o.defaults();o.wear=WearSettings::standard();o.realisticCubes=1;
 s.add(0,0,0);s.fromDensity(0);
 box(0,{0,1.796f,0},{.26f,2.4f,.26f},3);
 box(1,{.73f,1.75f,.09f},{1.2f,2.1f,.08f},2);
 s.joints[s.jointCount++]={0,1,10000};
 HingeStop z={-110,0,35000,capacity,.5f};
 s.joints[s.jointCount++]={1,2,100,HINGE,2,100,15,z};
 s.joints[s.jointCount++]={1,2,100,HINGE,2,100,85,z};
 s.events[0]={{1.05f,1.75f,-1.7f},{0,0,1},0,0,.65f,2,20,1,.36f};s.count=1;
}
static void run(){while(sim.busy)assert(sim.step());}
static void stops(){
 auto& r=sim.connections;
 for(int weak=0;weak<=1;weak++){
  door(weak?50:10000);
  assert(file.encode(s,o)&&file.data.version==21);
  file.unpack(s,o);
  assert(s.joints[1].stop.low==-110&&s.joints[2].stop.capacity==(weak?50:10000));
  assert(o.wear.flags==31&&o.wear.rate==1);
  if(!weak&&getenv("SIMBOX_PACKAGE_EXAMPLES")){
   const char* name="Door-Stop.sbx";int i=0;
   do{file.path[i]=PathChar(name[i]);}while(name[i++]);
   assert(!file.exists()&&file.write()&&file.read());
  }
  assert(sim.begin(s,o));
  float minAngle=0;
  while(sim.busy){
   assert(sim.step());Q q=sim.now[2].q;
   minAngle=minv(minAngle,float(2*atan2(q.y,q.w)/Connections::rad));
  }
  printf("Door: %.3f deg, stop %.2f Nm, release %.4f, pin %.3f kN\n",
         minAngle,r.wear[1].peakStop,r.wear[1].stopAt,r.peak[1]);
  assert(!r.broken&&r.damage[1]==0&&r.damage[2]==0);
  for(int j=1;j<=2;j++){
   assert(r.wear[j].peakStop>0);
   assert((r.wear[j].stopAt>0)==bool(weak));
  }
  assert(weak?minAngle< -130:(minAngle< -109&&minAngle> -115));
  sim.stop();
 }
 door(50);s.joints[2].stop.capacity=10000;o.disk=true;
 assert(sim.begin(s,o));while(sim.tick<300)assert(sim.step());
 assert(r.wear[1].stopAt>0&&r.wear[2].stopAt<0);
 assert(sim.fasteners.count==3&&sim.fasteners.file.f&&sim.cache.frames>1);
 int checkpoint=sim.cache.frames-1;
 auto early=sim.fasteners.at(checkpoint)[1];
 Recovery save={};save.inspect(true);save.discard();assert(save.save(sim,file,s,o));
 run();auto pose=sim.now[2];auto stop=r.wear[1].stopAt;
 auto end=sim.fasteners.at(sim.cache.frames-1)[1];
 float peak=r.seatPeak[1];sim.stop();
 assert(save.restore(sim,file,s,o));
 assert(!memcmp(&early,sim.fasteners.at(checkpoint)+1,sizeof(early)));
 run();
 assert(peak==r.seatPeak[1]&&!memcmp(&end,sim.fasteners.at(sim.cache.frames-1)+1,sizeof(end)));
 assert(stop==r.wear[1].stopAt&&!memcmp(&pose,sim.now+2,sizeof(Pose)));save.discard();sim.stop();
 door(100);s.joints[1].stop.low=10;assert(!file.encode(s,o));
 door(100);o.wear.rate=8;assert(!file.encode(s,o));
 door(100);s.joints[2].stop.capacity=-1;assert(!sim.begin(s,o));
 door(100);s.joints[1].limit=s.joints[2].limit=.05f;
 assert(sim.begin(s,o));run();assert(r.brokenAt[1]>=0&&r.brokenAt[2]>=0);sim.stop();
}
static void damage(){
 auto& r=sim.connections;
 o.defaults();o.wear=WearSettings::standard();
 for(int i=0;i<FASTENER_COUNT;i++){
  Connection c={0,1,10,byte(i)};r.wear[0]={};r.damage[0]=0;r.seatLaw[0]={1000,false};
  r.impulse[0]={{1,0,0},{}};r.seam[0].normal={1,0,0};
  auto load=[&](float ratio){
   r.demand[0]=10*ratio;r.damage[0]=r.assess(0,c,o,.001f,true).damage;
  };
  for(int j=0;j<1000;j++)load(.8f);
  assert(!r.damage[0]);load(0);assert(r.damage[0]>0);
  auto d=r.damage[0];load(1.1f);assert(r.damage[0]>d&&r.damage[0]<1);
  for(int j=0;j<2000&&r.damage[0]<1;j++)load(1.1f);
  assert(r.damage[0]==1);
  r.damage[0]=0;load(2.5f);assert(r.damage[0]==1);
 }
 Connection rope={0,1,10,ROPE};
 r.wear[0]={};r.damage[0]=0;r.demand[0]=9.3f;
 assert(r.assess(0,rope,o,.1f,true).damage>0&&r.wear[0].elongation>0);
 o.wear.flags&=~WearSettings::CREEP;
 assert(r.assess(0,rope,o,.1f,true).damage==0);
 r.seatLaw[0].capacity=.001f;
 assert(r.assess(0,rope,o,.1f,false).cause==2);
 Connection bolt={0,1,100,BOLT,2,50,50};
 r.wear[0]={};r.damage[0]=0;r.seam[0].normal={1,0,0};r.demand[0]=25;
 r.seatLaw[0]={16.64f,false};r.seatRatio[0]=r.seatPeak[0]=0;r.impulse[0].x={-30,20,0};
 auto a=r.assess(0,bolt,o,.001f,false);
 assert(a.cause==2&&ab(r.seatRatio[0]-20/16.64f)<.0001f);
 float peak=r.seatRatio[0];r.impulse[0].x={-30,0,0};
 r.assess(0,bolt,o,.001f,false);
 assert(!r.seatRatio[0]&&r.seatPeak[0]==peak&&!r.damage[0]);
 o.wear={WearSettings::INSTANT,1};r.demand[0]=10.01f;
 assert(r.assess(0,rope,o,.1f,false).damage==1);
}
int main(){
 sim.detect();stops();damage();
 puts("Stop, independent failure, recovery and all wear laws PASS");
}
