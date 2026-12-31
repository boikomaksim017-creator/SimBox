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
  tower.home[n++]=p;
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
 model.stop();
}
