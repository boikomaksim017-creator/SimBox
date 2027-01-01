#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
#include <initializer_list>

// CI uses a CPU OpenCL ICD to execute the real accelerator code. This
// explicit selection is test-only. It does not expose a CPU as a GPU in EDIT.
static Simulation world;
static Scene scene;
static Pose poses[MAX_N];
int main(){
 world.detect();
 auto& compute=world.compute;
 auto& cl=compute.cl;
 H platform=nullptr,device=nullptr;
 assert(cl.clGetPlatformIDs&&cl.clGetPlatformIDs(1,&platform,nullptr)==0);
 assert(cl.clGetDeviceIDs(platform,2,1,&device,nullptr)==0);
 int id=compute.devices.n;compute.devices.add(1,device,"PoCL validation");
 Options opt;opt.defaults();opt.duration=2;opt.device=id;opt.video=true;
 scene.make(2);
 const float piers[]={-4.2f,4.2f,13.5f};
 for(float x:piers)scene.events[scene.count++]={{x,1.5f,1.5f},{},36.f,4.7f,.25f,0,0,0};
 assert(world.begin(scene,opt));
 {
  Particle a[2]={},b[2]={};
  for(auto& p:a){p.kg=20;p.y=5;p.cellScale=.15f;orient(p,{0,0,0,1});}
  a[0].form=CUBOID;a[0].radii=ax(3.f,.1f,.2f);a[1].x=2.8f;a[1].y=5.35f;
  world.n=2;world.hash(a);world.n=scene.n;
  assert(compute.run({a,b,world.grid,2,0,0,.01f}));
  assert(b[0].y<5&&b[1].y>5.35f);
  // An intact flex seam has its own constraint. The accelerator must
  // preserve both neighbour lists and resume contact after a rupture.
  a[0].adjacent[0]=2;a[1].adjacent[0]=1;
  assert(compute.run({a,b,world.grid,2,0,0,.01f}));
  assert(b[0].y==5&&b[1].y==5.35f&&b[0].adjacent[0]==2&&b[1].adjacent[0]==1);
  b[0].adjacent[0]=b[1].adjacent[0]=0;
  assert(compute.run({b,a,world.grid,2,0,0,.01f}));
  assert(a[0].y<5&&a[1].y>5.35f);
 }
 // A block fits into the bore, then touches the inside of the right wall.
 for(float x:{0.f,.31f}){
  Particle a[2]={},b[2]={};
  for(auto& p:a){p.kg=20;p.y=5;p.cellScale=.2f;orient(p,{0,0,0,1});}
  a[0].form=CUBOID;a[0].radii=ax(.6f,.6f,1.8f);a[1].x=x;
  loadProfile(a[0],Profile::build({TUBE,1,2,.08f},{1.2f,1.2f,3.6f}));
  world.n=2;world.hash(a);world.n=scene.n;
  assert(compute.run({a,b,world.grid,2,0,0,.01f}));
  assert(x==0?b[1].x==0:b[1].x<x&&b[0].x>0);
 }
 for(int part=0;part<2;part++){
  Particle a[2]={},b[2]={};
  for(int i=0;i<2;i++){
   a[i].kg=48;a[i].x=i*.56f;a[i].y=5;a[i].vx=i?-1:1;
   a[i].live=a[i].part=part;orient(a[i],{0,0,0,1});
  }
  world.n=2;world.hash(a);world.n=scene.n;
  assert(compute.run({a,b,world.grid,2,0,0,.01f}));
  assert(b[1].x-b[0].x>.58f&&ab(b[0].vx)<.001f&&ab(b[1].vx)<.001f);
 }
 {
  Particle a[2]={},b[2]={};
  for(int i=0;i<2;i++){a[i].kg=20;a[i].form=i?PRISM:SPHERE;orient(a[i],{0,0,0,1});}
  a[0].x=.35f;a[0].y=5.2f;a[1].y=5;
  world.n=2;world.hash(a);world.n=scene.n;
  assert(compute.run({a,b,world.grid,2,0,0,.01f}));
  assert(b[0].x>.35f&&b[0].y>5.2f&&b[1].x<0);
 }
 while(world.busy)assert(world.step());
 assert(world.cache.sample(2,opt.rate,poses));
 float sum=0;int count=0;
 for(int i=0;i<scene.n;i++){
  V p=scene.home[i],r=poses[i].p;
  assert(std::isfinite(r.x+r.y+r.z)&&r.y>.295f);
  if(p.x>6&&p.y>9){sum+=r.y;count++;}
 }
 printf("OpenCL, 2 s: east deck mean Y %.3f m\n",sum/count);
 assert(count>0&&sum/count<6);
 scene.make(1);scene.demo();opt.duration=4;
 assert(world.begin(scene,opt));
 while(world.busy)assert(world.step());
 assert(world.cache.sample(2.9,opt.rate,poses));
 V mean={};count=0;
 for(int i=0;i<scene.n;i++)if(scene.home[i].y>17.3f){mean+=poses[i].p;++count;}
 mean=mean*(1.f/count);
 auto m=world.cache.massAt(2.9,opt.rate);
 printf("OpenCL, tower at 2.9 s: roof X/Z %.3f / %.3f m, mass %.0f kg, bearing %d\n",
   mean.x,mean.z,m.kg,int(m.bearing));
 fflush(stdout);
 assert(count==50&&mean.x>1&&mean.z>1&&mean.y<16);
 bool tipping=false;
 for(int i=39;i<=174;i++){
  auto f=world.cache.massFrames[i];tipping|=f.bearing&&f.kg>40000;
 }
 assert(tipping);
 // Run the same 500-block incident through the real OpenCL kernel.
 scene.make(0);scene.demo();opt.duration=3;
 assert(world.begin(scene,opt));
 float peak=0,at=0;
 while(world.busy){
  assert(world.step());
  float worst=0;
  for(int i=0;i<world.n;i++)for(int j=0;j<i;j++){
   if(world.owner[i]!=world.owner[j])continue;
   const auto& a=world.body[i];const auto& b=world.body[j];
   V d=pos(a)-pos(b);if(dot(d,d)>1.052f)continue;
   Axis normal;float depth;
   if(overlap3(a.axis,b.axis,axis3(d),&normal,&depth))worst=maxv(worst,depth);
  }
  peak=maxv(peak,worst);
  if(world.tick==96)at=worst;
 }
 printf("OpenCL, wall: 1.60 s %.6f m, peak %.6f m, broken %d / %d\n",at,peak,world.structure.broken,world.structure.count);
 fflush(stdout);
 assert(at<.001f&&peak<.005f&&world.linksLost>0&&world.structure.count==1180);
 scene.make(3);scene.add(-3,4,0);scene.add(3,4,0);
 scene.set(0,palette[5].paint);scene.set(1,palette[1].paint);
 opt.duration=1;
 assert(world.begin(scene,opt));while(world.busy)assert(world.step());
 assert(world.cache.sample(.97,opt.rate,poses));
 printf("OpenCL, rubber/brick Y %.3f / %.3f\n",poses[0].p.y,poses[1].p.y);
 assert(poses[0].p.y>poses[1].p.y+.5f);
 world.stop();
}
