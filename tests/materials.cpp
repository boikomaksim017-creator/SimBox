#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation sim;
static Scene scene;
static Options options;
static Pose sample[MAX_N];
static float shot(float cohesion){
 scene.make(3);
 for(int y=0;y<3;y++)for(int x=-2;x<=2;x++)scene.add(float(x),float(y),0);
 for(int i=0;i<scene.n;i++)scene.surface[i].bond=cohesion;
 scene.events[scene.count++]={{0,.9f,.3f},{},5.f,1.2f,0,0,0,0};
 assert(sim.begin(scene,options));while(sim.busy)assert(sim.step());
 return float(sim.moving);
}
static float drop(int kind){
 scene.make(3);scene.add(0,4,0);scene.set(0,palette[kind].paint);
 assert(sim.begin(scene,options));while(sim.busy)assert(sim.step());
 assert(sim.cache.sample(.97,options.rate,sample));return sample[0].p.y;
}
int main(){
 sim.detect();options.defaults();options.duration=1;
 float weak=shot(.1f),strong=shot(4);
 float rubber=drop(5),brick=drop(1);
 printf("Materials: weak/strong joint active %.0f / %.0f, rubber/brick Y %.3f / %.3f\n",weak,strong,rubber,brick);
 fflush(stdout);assert(weak>strong&&strong==0&&rubber>brick+.5f);
 scene.make(3);scene.add(0,0,0);scene.add(0,1,0);scene.surface[1].bond=0;
 assert(sim.begin(scene,options)&&sim.step());
 assert(!sim.body[0].live&&sim.body[1].live&&sim.structure.neighbor[0][2]<0);
 scene.make(3);scene.add(0,0,0);scene.add(0,1,0);
 scene.set(1,palette[3].paint);int pair[]={0,1};
 MassProperties m=MassProperties::of(scene,pair,2);
 assert(m.kg==205&&m.center().y>.75f);
 sim.stop();
}
