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
 assert(sim.structure.count==1180);
 for(int k=0;k<sim.structure.count;k++){
  const Joint& f=sim.structure.joints[k];
  assert(sim.structure.link[f.a][2*f.axis]==k&&sim.structure.link[f.b][2*f.axis+1]==k);
 }
 float peak=0,at=0,anyPeak=0,anyAt=0;int frame=0;
 while(sim.busy){
  assert(sim.step());
  float worst=0,any=0;
  for(int i=0;i<model.n;i++)for(int j=i+1;j<model.n;j++){
   const auto& a=sim.body[i];const auto& b=sim.body[j];
   V d=pos(a)-pos(b);if(dot(d,d)>1.052f)continue;
   Axis normal;float depth;
   if(overlap3(a.axis,b.axis,axis3(d),&normal,&depth)){
    any=maxv(any,depth);
    if(sim.owner[i]==sim.owner[j])worst=maxv(worst,depth);
   }
  }
  if(worst>peak){peak=worst;frame=sim.tick;}
  anyPeak=maxv(anyPeak,any);
  if(sim.tick==96){at=worst;anyAt=any;}
 }
 printf("Wall: 500 blocks, penetration at 1.60 s %.6f m, peak %.6f m at %d, released %d\n",at,peak,frame,sim.moving);fflush(stdout);
 printf("Wall: all pairs including separated rubble, 1.60 s %.6f m, peak %.6f m, broken %d / %d\n",anyAt,anyPeak,sim.structure.broken,sim.structure.count);fflush(stdout);
 assert(sim.moving>0&&sim.linksLost>0&&sim.structure.broken<sim.structure.count);
 auto before=sim.cache.massAt(.5,60),after=sim.cache.massAt(1.6,60);
 assert(!before.failed&&after.failed>0&&before.total==1180&&after.total==1180);
 assert(at<.001f&&anyAt<.002f&&anyPeak<.025f);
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
static void loadPath(){
 model.make(3);
 for(int i=0;i<4;i++)model.add(0,i,0);
 opt.defaults();assert(sim.begin(model,opt));
 for(int i=0;i<3;i++){
  const auto& f=sim.structure.joints[sim.structure.link[i][2]];
  assert(ab(f.compression-(3-i)*blockKg*opt.gravity)<.05f);
  assert(f.shear<.001f&&f.bending<.001f);
 }
 opt.gravity=0;assert(sim.begin(model,opt));
 for(int k=0;k<3;k++)assert(sim.structure.joints[k].demand==0);
 // A closed loop. Twist just one weakened face beyond its capacity.
 model.make(3);model.add(0,2,0);model.add(1,2,0);model.add(0,3,0);model.add(1,3,0);
 assert(sim.begin(model,opt));
 auto& g=sim.structure;int id=g.link[0][0];auto& weak=g.joints[id];
 weak.capacity=.0001f;
 sim.body[1].omega.x=1;
 assert(sim.step());
 assert(weak.twist>0&&weak.damage==1&&weak.broken&&g.broken==1);
 assert(g.neighbor[0][0]<0&&g.neighbor[1][1]<0&&sim.owner[0]==sim.owner[1]);
 // The two blocks are still joined through the other three faces.
 assert(g.joints[g.link[0][2]].demand>0);
 // Close the crack while the long path is still connected. No direct
 // weld remains to separate these neighbours, only the contact solver.
 float torque=weak.twist;
 opt.hz=1000;assert(sim.begin(model,opt));
 g.sever(g.link[0][0],model);sim.recheck=true;
 sim.body[1].x=sim.now[1].p.x=.59f;
 sim.body[0].vx=1;sim.body[1].vx=-1;
 assert(sim.step()&&sim.owner[0]==sim.owner[1]&&g.broken==1);
 float gap=sim.body[1].x-sim.body[0].x;
 assert(gap>=blockSide-.0007f);
 printf("Bond loop: indirect contact separation %.6f m\n",gap);
 printf("Bond loop: one failed face, remaining path intact, torsion %.2f Nm\n",torque);
}
static void compressed(){
 model.make(3);model.add(0,2,0);model.add(1,2,0);
 opt.defaults();opt.gravity=0;opt.hz=1000;
 assert(sim.begin(model,opt));
 sim.body[1].x=sim.now[1].p.x=.59f;
 sim.body[0].vx=1;sim.body[1].vx=-1;
 assert(sim.step());
 const auto& j=sim.structure.joints[0];
 float spacing=sim.body[1].x-sim.body[0].x;
 printf("Bond pair: %.2f N compression, spacing %.6f m\n",j.compression,spacing);
 assert(!j.broken&&j.compression>0&&spacing>blockSide-.0007f);
 assert(sim.body[1].vx>=sim.body[0].vx-.001f);
}
int main(){
 sim.detect();opt.defaults();
 float worst=wall();
 connectedContact(0);connectedContact(1);
 compressed();loadPath();
 assert(worst<.005f);
 sim.stop();
}
