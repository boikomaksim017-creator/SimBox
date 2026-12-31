#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

// CI uses a CPU OpenCL ICD to execute the real accelerator code. This
// explicit selection is test-only. It does not expose a CPU as a GPU in EDIT.
static Simulation world;
static Scene bridge;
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
 bridge.make(2);
 const float piers[]={-4.2f,4.2f,13.5f};
 for(float x:piers)bridge.events[bridge.count++]={{x,1.5f,1.5f},{},36.f,4.7f,.25f,0,0,0};
 assert(world.begin(bridge,opt));
 while(world.busy)assert(world.step());
 assert(world.cache.sample(2,opt.rate,poses));
 float sum=0;int count=0;
 for(int i=0;i<bridge.n;i++){
  V p=bridge.home[i],r=poses[i].p;
  assert(std::isfinite(r.x+r.y+r.z)&&r.y>.295f);
  if(p.x>6&&p.y>9){sum+=r.y;count++;}
 }
 printf("OpenCL, 2 s: east deck mean Y %.3f m\n",sum/count);
 assert(count>0&&sum/count<6);
 world.stop();
}
