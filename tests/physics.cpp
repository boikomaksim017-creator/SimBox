#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
Simulation sim;Scene scene;Options opts;
Pose cpu[MAX_N],disk[MAX_N],first[MAX_N];
void run(){
 assert(sim.begin(scene,opts));
 while(sim.busy)assert(sim.step());
 assert(sim.cache.frames==opts.frames());assert(sim.cache.sample(opts.duration,opts.rate,disk));
 for(int i=0;i<scene.n;i++){
  auto p=disk[i].p;assert(std::isfinite(p.x+p.y+p.z)&&p.y>=.299f);
  auto q=disk[i].q;assert(ab(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.00001f);
 }
 printf("%d bodies, %d active, %d steps, %d frames, %.3f sec\n",sim.n,sim.moving,sim.tick,sim.cache.frames,sim.elapsed);
}
int main(){
 sim.detect();opts.defaults();printf("CPU slots %d, devices %d\n",cpus(),sim.compute.devices.n);
 for(int i=0;i<3;i++){
  scene.make(i);printf("n = %d\n",scene.n);assert(scene.n==500+1000*i);
  if(i==2){assert(opts.bytes(scene.n)==36ull*2500*601);assert(opts.bytes(3000)==36ull*3000*601);}
  run();assert(sim.moving==0);scene.demo();run();assert(sim.moving>0);
  assert(sim.cache.sample(0,opts.rate,first));assert(sim.cache.sample(.50,opts.rate,cpu));
  assert(!memcmp(first,cpu,scene.n*sizeof(Pose)));assert(memcmp(first,disk,scene.n*sizeof(Pose)));
  assert(!sim.cache.at(opts.frames()));assert(!sim.cache.at(-1));
 }
 memcpy(cpu,disk,sizeof(cpu));opts.threads=3;opts.rate=23;opts.disk=true;
 run();assert(!memcmp(cpu,disk,scene.n*sizeof(Pose)));
 assert(sim.cache.sample(.5,opts.rate,disk));assert(!memcmp(first,disk,scene.n*sizeof(Pose)));
 opts.disk=false;opts.ramMB=1;assert(!sim.begin(scene,opts));assert(!sim.busy&&!sim.cache.ram);
 opts.defaults();opts.duration=2;opts.sub=2;scene.make(0);scene.count=1;
 scene.events[0]={{0,3,14},{0,0,-1},0,0,0,18,190,1};
 run();assert(sim.moving>0);
 assert(sim.begin(scene,opts));assert(sim.step());sim.stop();assert(!sim.busy&&!sim.cache.frames);
 opts.rate=75;assert(!sim.begin(scene,opts));opts.defaults();
 opts.device=100;assert(!sim.begin(scene,opts));opts.defaults();
 assert(sim.begin(scene,opts,true));while(sim.busy)assert(sim.step());assert(sim.estimate>0&&!sim.cache.frames);
 sim.stop();
 opts.defaults();opts.video=true;assert(!sim.begin(scene,opts));
 opts.defaults();scene.make(0);scene.demo();scene.events[0].delay=0;
 opts.duration=1;opts.rate=30;opts.hz=120;opts.threads=2;run();
 assert(sim.moving>0);int moving=sim.moving;
 opts.strength=5.f;run();assert(sim.moving<moving);
 opts.defaults();scene.make(2);scene.demo();opts.rate=1000;opts.hz=1000;opts.duration=60;
 assert(opts.bytes(scene.n)==36ull*2500*60001);assert(!sim.begin(scene,opts));
 for(int i=1;i<sim.compute.devices.n;++i){
  opts.defaults();opts.device=i;opts.video=true;opts.duration=1;scene.make(0);scene.demo();
  printf("Testing GPU %d, %s\n",i,sim.compute.devices.list[i].name);
  run();assert(sim.moving>0);assert(sim.cache.sample(.5,opts.rate,cpu));
  assert(sim.cache.sample(0,opts.rate,disk));assert(!memcmp(cpu,disk,scene.n*sizeof(Pose)));
 }
 sim.stop();puts("PASS");
}
