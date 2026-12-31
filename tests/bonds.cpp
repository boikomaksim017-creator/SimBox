#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation sim;
static Scene model;
static Options opt;

static float wall(){
 model.make(0);model.demo();opt.duration=3;
 assert(sim.begin(model,opt));
 float peak=0,at=0;int frame=0;
 while(sim.busy){
  assert(sim.step());
  float worst=0;
  for(int i=0;i<model.n;i++)for(int j:sim.structure.neighbor[i]){
   if(j<=i)continue;
   const auto& a=sim.body[i];const auto& b=sim.body[j];
   if((a.live||b.live)&&!(a.part&&a.part==b.part))continue;
   Axis normal;float depth;
   if(overlap3(a.axis,b.axis,axis3(pos(a)-pos(b)),&normal,&depth))worst=maxv(worst,depth);
  }
  if(worst>peak){peak=worst;frame=sim.tick;}
  if(sim.tick==96)at=worst;
 }
 printf("Wall: 500 blocks, penetration at 1.60 s %.6f m, peak %.6f m at %d, released %d\n",at,peak,frame,sim.moving);fflush(stdout);
 assert(sim.moving>0);
 return peak;
}
static void connectedContact(int part){
 // Two blocks compressed into one another with their bond still intact.
 Particle a[2]={},b[2]={};
 for(int i=0;i<2;i++){
  a[i].kg=48;a[i].x=i*.56f;a[i].y=5;a[i].vx=i?-1:1;
  a[i].part=part;a[i].live=part!=0;
  orient(a[i],{0,0,0,1});
 }
 sim.n=2;sim.hash(a);
 for(int i=0;i<2;i++)contact(i,a,b,sim.grid,0,0,.01f);
 printf("Bond contact: group %d, separation %.5f, velocities %.4f / %.4f\n",part,b[1].x-b[0].x,b[0].vx,b[1].vx);fflush(stdout);
 assert(b[1].x-b[0].x>.58f&&ab(b[0].vx)<.001f&&ab(b[1].vx)<.001f);
}
int main(){
 sim.detect();opt.defaults();
 float worst=wall();
 connectedContact(0);connectedContact(1);
 assert(worst<.01f);
 sim.stop();
}
