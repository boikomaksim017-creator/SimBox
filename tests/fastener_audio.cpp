#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/impact_audio.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static Scene s;
static Options o;
static Simulation sim;
static MapFile file;

// Two independent cantilevers, two drop heights. The glue tears on the
// left before the rebar snaps on the right, with silence between them.
static void cantilever(int x,bool bar){
 float cx=x*pitch;
 int base=s.n;s.add(x,0,0);s.fromDensity(base);
 auto part=[&](int dx,int y,V span,V center,int kind,int material){
  int i=s.n;s.add(x+dx,y,0);
  Paint p=palette[material].paint;p.form=CUBOID;p.span=span;p.member.kind=kind;
  if(kind)p.member.align(kind==COLUMN?2:1);
  p.shift=center-solidCenter(s.home[i],p);s.set(i,p);s.fromDensity(i);
  return i;
 };
 int post=part(0,1,{.56f,3,.56f},{cx,2.096f,0},COLUMN,0);
 int beam=part(1,5,{2.4f,.4f,.4f},{cx+1.48f,3.396f,0},BEAM,2);
 int load=part(3,bar?13:8,{.5f,.5f,.5f},{cx+1.9f,bar?8.f:5.f,0},PLAIN,1);
 s.name[base]={"Основание"};s.name[post]={"Стойка"};
 s.name[beam]=bar?ObjectName{"Арматура"}:ObjectName{"Клеевой шов"};
 s.name[load]={"Груз 225 кг"};
 s.joints[s.jointCount++]={base,post,2000};
 s.joints[s.jointCount++]={post,beam,100,byte(bar?REBAR:GLUE),2,50,50};
}

static void bake(){
 assert(sim.begin(s,o));
 while(sim.busy)assert(sim.step());
}

static void verify(const FractureLog& log,int j,float speed){
 constexpr int n=ImpactAudio::chunk,onset=141;
 auto& c=log.cues[j];
 short pcm[2*n],again[2*n];
 double start=c.time-onset*double(speed)/ImpactAudio::rate;
 auto render=[&](short* dest,int len,double at){
  ImpactAudio::mix(dest,len,log,at,speed,{0,3,4},{1,0,0});
 };
 render(pcm,n,start);
 int left=0,right=0;
 for(int i=0;i<onset*2;i++)assert(!pcm[i]);
 for(int i=onset;i<n;i++){
  left+=abs(int(pcm[2*i]));right+=abs(int(pcm[2*i+1]));
 }
 assert(left>0&&right>0&&(j?right>left:left>right));
 // Arbitrary scrubs and AVI-sized chunks must not retrigger the snap.
 render(again,n,c.time+.182*speed);
 for(short x:again)assert(x==0);
 render(again,250,start);
 render(again+500,n-250,start+250.*speed/ImpactAudio::rate);
 assert(!memcmp(pcm,again,sizeof(pcm)));
}

int main(){
 s.make(3);o.defaults();o.duration=2;o.iterations=o.sub=4;
 cantilever(-6,false);cantilever(2,true);
 assert(o.detail.sound&&file.encode(s,o));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Fastener-Sound.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 file.unpack(s,o);sim.detect();bake();
 auto& log=sim.lattice.debris.log;
 assert(log.count==2&&!log.dropped&&sim.connections.broken==2);
 for(int j=0;j<2;j++){
  auto& c=log.cues[j];int k=j?3:1;
  assert(c.time==sim.connections.brokenAt[k]&&c.type==FASTENER_BREAK&&c.kind==s.joints[k].kind);
  assert((j?c.time>.90&&c.time<1.1:c.time>.45&&c.time<.6));
  assert((j?c.p.x>1:c.p.x< -3)&&ab(c.p.y-3.396f)<.01f);
  verify(log,j,1);verify(log,j,.01f);verify(log,j,2);
  printf("%s at %.6f s, x %.3f\n",fastenerName(c.kind),c.time,c.p.x);
 }
 // Re-bake the same map with stronger connections. Ground impacts
 // alone must not produce a snap or retain events from the first take.
 for(int k=0;k<s.jointCount;k++)s.joints[k].limit=1.e6f;
 bake();assert(!sim.connections.broken&&!log.count);
 sim.stop();
 puts("Fastener breaks: substep timing, stereo, speed, seek and replay PASS");
}
