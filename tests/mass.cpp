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
static void lever(){
 // Same geometry, different masses. The complete base is still balanced,
 // but its narrow supporting joint now carries a large bending moment.
 Options opt;opt.defaults();opt.duration=1;opt.drag=0;
 tower.n=tower.count=0;
 tower.add(0,0,0);tower.add(-1,1,0);tower.add(0,1,0);tower.add(1,1,0);
 bake(opt);assert(model.moving==0);
 tower.kg[3]=4.2f*blockKg;
 assert(model.begin(tower,opt));
 assert(model.structure.neighbor[0][2]==2&&model.structure.neighbor[2][3]==0);
 assert(model.structure.neighbor[1][0]==2&&model.structure.neighbor[2][1]==1);
 int feet=0;
 memset(model.structure.seen,0,tower.n*sizeof(bool));
 int count=model.structure.collect(0,model.body,feet);
 assert(feet==1&&count==4);
 const auto& face=model.structure.joints[model.structure.link[0][2]];
 float weight=6.2f*blockKg*opt.gravity;
 float x=(4.2f-1)*pitch/6.2f;
 printf("Weighted beam: COM X %.5f, support %.2f N, moment %.2f Nm\n",x,face.compression,face.bending);
 fflush(stdout);
 assert(x>blockSide*.5f);
 assert(ab(face.compression-weight)<.1f&&ab(face.bending-weight*x)<.1f);
 assert(face.demand<1&&model.step()&&model.moving==0);
 // Once the support is removed the three welded blocks fall freely.
 model.release(0,{0,0,-10});
 assert(model.step()&&face.broken&&model.moving==4);
 assert(vel(model.body[2]).y<-.15f&&model.structure.broken==1);
}
static void unequalImpact(){
 // A 12 kg cube at 2 m/s and a resting 36 kg cube, no restitution.
 // Both must leave a centred, isolated contact at 0.5 m/s.
 Particle a[2]={},b[2]={};
 for(int i=0;i<2;++i){
  a[i].live=1;a[i].kg=i?36.f:12.f;
  a[i].x=i*.59f;a[i].y=5;a[i].vx=i?0.f:2.f;
  orient(a[i],{0,0,0,1});
 }
 model.n=2;model.hash(a);
 for(int i=0;i<2;++i){
  contact(i,a,b,model.grid,0,0,.01f);
  assert(ab(b[i].vx-.5f)<.0001f);
 }
}
int main(){
 int ids[]={0,1};
 tower.add(0,0,0,12);tower.add(2,0,0,36);
 auto mass=MassProperties::of(tower,ids,2);
 assert(mass.kg==48&&len(mass.center()-V{.9f,.3f,0})<1.e-6f);
 double I=MassProperties::inertia(tower,ids,2,{0,0,0},{0,0,1});
 assert(ab(float(I-48*(.09+blockSide*blockSide/6.)-36*1.44))<.0001f);
 model.detect();unequalImpact();lever();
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
 // Opposite sweep order and discrete fractures perturb the motion.
 // Compare the trajectory to within 1 cm on this 18 m tower.
 assert(len(roof(1)-V{-start.x,start.y,-start.z})<.01f);
 opt.sub=4;undercut(-1.2f);bake(opt);
 assert(len(roof(1)-start)<.05f);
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
