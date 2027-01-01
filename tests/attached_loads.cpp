#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/world_loads.hpp"
#include <cassert>

static LoadPath loads;
static Scene s;
static Pose pose[MAX_N];
static int part(V center,V span,float kg){
 int i=s.n;s.add(0,0,0,kg);s.form[i]=CUBOID;s.span[i]=span;
 s.shift[i]=center-s.center(i);
 pose[i]={center,{0,0,0,1}};
 return i;
}
static void weld(int a,int b){
 V p;assert(jointContact(s,a,b,p));s.joints[s.jointCount++]={a,b,50};
}
static void check(double a,double b){assert(std::abs(a-b)<.001*maxv(1.,std::abs(b)));}
static void planks(){
 s.make(3);
 int base=part({0,1.004f,0},{.4f,2,.4f},500);
 int a=part({-1.2f,1.504f,0},{2,.2f,.4f},20);
 int b=part({ 1.2f,1.504f,0},{2,.2f,.4f},20);
 int box=part({1.8f,1.804f,0},{.4f,.4f,.4f},70);
 int top=part({1.8f,2.104f,0},{.2f,.2f,.2f},50);
 weld(a,base);weld(base,b);weld(box,top);
 loads.solveAttached(s,pose,10,nullptr,0);
 auto& r=loads.item;
 assert(!loads.unbalanced&&!loads.overflow);
 assert(r[a].jointSupport&&r[b].jointSupport&&!r[box].jointSupport&&!r[top].jointSupport);
 check(r[a].sent,200);check(r[b].incoming,1200);check(r[b].sent,1400);
 check(r[base].incoming,1600);check(loads.ground,6600);
 check(loads.links[r[b].begin].jointY,1.504);
 // A broken joint affects only its branch, including when seeking backward.
 double breaks[]={-1,.5,-1};
 loads.solveAttached(s,pose,10,breaks,.5);
 check(r[base].incoming,200);check(r[b].sent,0);check(loads.ground,5200);
 assert(loads.unbalanced==3&&!r[b].jointSupport);
 loads.solveAttached(s,pose,10,breaks,.49);
 check(r[b].sent,1400);check(loads.ground,loads.weight);
 // The dynamics preload remains compression-only.
 loads.solve(s,pose,10);
 check(loads.ground,5000);assert(!r[a].jointSupport&&!r[b].jointSupport);
}

static void hanger(){
 s.make(3);
 // Insert in reverse order. A suspended load under the beam must go up
 // to the beam first, then down into the columns without revisiting it.
 int hanging=part({0,1.804f,0},{.4f,.4f,.4f},40);
 int beam=part({0,2.104f,0},{2.4f,.2f,.4f},60);
 int left=part({-1,1.004f,0},{.4f,2,.4f},100);
 int right=part({1,1.004f,0},{.4f,2,.4f},100);
 weld(beam,hanging);weld(left,beam);weld(beam,right);
 loads.solveAttached(s,pose,10,nullptr,0);
 auto& r=loads.item;
 assert(!loads.unbalanced&&r[hanging].jointSupport&&!r[beam].jointSupport);
 check(r[hanging].sent,400);check(r[beam].sent,1000);
 check(r[left].incoming,500);check(r[right].incoming,500);check(loads.ground,3000);
}

static void cycle(){
 s.make(3);
 int a=part({0,1.004f,0},{.4f,2,.4f},300);
 int b=part({.4f,1.004f,0},{.4f,.4f,.4f},20);
 int c=part({.8f,1.004f,0},{.4f,.4f,.4f},20);
 int d=part({1.2f,1.004f,0},{.4f,2,.4f},300);
 int slab=part({.6f,1.304f,0},{.8f,.2f,.4f},60);
 weld(a,b);weld(b,c);weld(c,d);weld(b,slab);weld(c,slab);
 loads.solveAttached(s,pose,10,nullptr,0);
 assert(!loads.unbalanced&&!loads.item[slab].jointSupport);
 check(loads.item[a].incoming,500);check(loads.item[d].incoming,500);
 check(loads.ground,7000);
 double breaks[]={-1,-1,.1,-1,-1};
 loads.solveAttached(s,pose,10,breaks,.5);
 check(loads.item[d].incoming,0);check(loads.item[a].incoming,1000);
 check(loads.ground,7000);
}
int main(){
 planks();hanger();cycle();
 puts("Attached loads: laden plank, suspended weight, loops and playback seeking PASS");
}
