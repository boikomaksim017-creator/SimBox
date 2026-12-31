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
 // but the upper beam by itself becomes unstable at the first joint.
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
 auto cut=model.structure.weakest(tower,model.body,count,opt);
 Balance b={};
 int moving=model.structure.unsupported(tower,model.body,count,b);
 printf("Beam balance: n=%d feet=%d cut=%d stress=%.4f unbalanced=%d level=%d X=%.5f margin=%.5f\n",
  count,feet,cut.axis,cut.ratio,moving,b.level,b.mass.center().x,b.margin);
 assert(model.step());
 printf("Beam response: pieces=%d moving=%d base=%d mass=%.2f\n",model.pieceCount,model.moving,model.body[0].live,model.heaviest().kg);
 fflush(stdout);
 assert(moving==3&&b.level==1&&b.margin<0&&cut.axis<0);
 assert(model.pieceCount==1&&model.moving==3&&!model.body[0].live);
 Piece& p=model.pieces[1];
 assert(p.toppling&&p.hinged&&ab(p.pivot.x-.296f)<1.e-5f&&ab(p.pivot.y-pitch)<1.e-5f);
 float x=(4.2f-1)*.6f/6.2f;
 float I=(.896f*.896f+.296f*.296f+4.2f*.304f*.304f+6.2f*(.3f*.3f+blockSide*blockSide/6))*blockKg;
 float torque=6.2f*blockKg*opt.gravity*(x-.296f);
 printf("Weighted beam: COM X %.5f, pivot X %.5f, torque %.3f Nm, inertia %.3f kg m^2\n",
  p.home.x,p.pivot.x,torque,p.inertiaKgM2);
 assert(ab(p.home.x-x)<1.e-6f&&ab(float(p.inertiaKgM2)-I)<.001f);
 assert(ab(p.angle-.5f*torque/I/(opt.hz*opt.hz))<1.e-8f);
 // A second event removes the pivot. The angular speed survives lift-off.
 float speed=p.speed;
 model.release(0,{0,0,-10});model.recheck=true;
 assert(model.step());
 assert(!p.hinged&&!p.shattered&&ab(speed-p.speed)<1.e-6f);
 assert(p.velocity.y<-.15f);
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
