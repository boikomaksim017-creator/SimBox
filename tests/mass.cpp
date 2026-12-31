#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

static Simulation model;
static Scene tower;
static Pose frames[MAX_N];

// A diagonal undercut keeps supports on both sides of each world axis.
// An axis-aligned bounding box alone misses this failure.
static void undercut(float limit,int sign=1,int first=0){
 tower.make(1);
 int n=0;
 for(int k=0;k<tower.n;k++){
  V p=tower.home[k];
  if(p.y>first*pitch&&p.y<(first+3)*pitch&&sign*(p.x+p.z)>limit+.01f)continue;
  tower.kg[n]=tower.kg[k];tower.home[n++]=p;
 }
 tower.n=n;
}
static void bake(Options options){
 assert(model.begin(tower,options));
 while(model.busy)assert(model.step());
}
static V roof(double time){
 assert(model.cache.sample(time,model.opt.rate,frames));
 V sum={};int n=0;
 for(int i=0;i<tower.n;i++)if(tower.home[i].y>17.3f){
  sum+=frames[i].p;++n;
 }
 assert(n==50);return sum*(1.f/n);
}
int main(){
 int ids[]={0,1};
 tower.add(0,0,0,12);tower.add(2,0,0,36);
 auto mass=MassProperties::of(tower,ids,2);
 assert(mass.kg==48&&len(mass.center()-V{.9f,.3f,0})<1.e-6f);
 double I=MassProperties::inertia(tower,ids,2,{0,0,0},{0,0,1});
 assert(ab(float(I-48*(.09+blockSide*blockSide/6.)-36*1.44))<.0001f);
 model.detect();
 Options opt;opt.defaults();opt.duration=8;
 undercut(2.4f);bake(opt);
 assert(len(roof(7.17)-roof(0))<.001f);
 undercut(-1.2f);bake(opt);
 V initial=roof(0),start=roof(1),end=roof(7.17);
 printf("Diagonal tower: initial Y %.3f, X/Z after 1s %.3f / %.3f, Y at 7.17s %.3f\n",
   initial.y,start.x,start.z,end.y);
 fflush(stdout);
 assert(start.x>.1f&&start.z>.1f);
 assert(end.y<initial.y-8);
 opt.duration=1;
 undercut(-1.2f,-1);bake(opt);
 assert(len(roof(1)-V{-start.x,start.y,-start.z})<.001f);
 opt.sub=4;undercut(-1.2f);bake(opt);
 assert(len(roof(1)-start)<.002f);
 opt.sub=1;undercut(-1.2f,1,6);bake(opt);
 V raised=roof(1);
 printf("Elevated cut: roof X/Z %.3f / %.3f, foundation Y %.3f\n",raised.x,raised.z,frames[0].p.y);
 assert(raised.x>.05f&&raised.z>.05f&&len(frames[0].p-tower.home[0])<.001f);
 opt.gravity=0;undercut(-1.2f);bake(opt);
 assert(len(roof(1)-initial)<.001f);
 opt.defaults();opt.duration=8;tower.make(1);
 tower.events[tower.count++]={{2.1f,1.5f,2.7f},{},36.f,6.1f,.25f,0,0,0};
 bake(opt);
 V impact=roof(2.5),fallen=roof(7.17);
 printf("Tower blast: at 2.5s X/Z %.3f / %.3f, Y at 7.17s %.3f m, pieces %d\n",
  impact.x,impact.z,fallen.y,model.pieceCount);
 fflush(stdout);
 assert(impact.x>0&&impact.z>0&&fallen.y<initial.y-8);
 model.stop();
}
