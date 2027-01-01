#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>

static Simulation sim;
static Scene s;
static Options o;

static void reset(){
 s.make(3);o.defaults();o.duration=1;o.gravity=10;o.drag=0;o.flex=1;
}
static void run(){while(sim.busy)assert(sim.step());}
static int member(Cell c,int kind,int along,V span,float kg,V shift={}){
 int i=s.n;s.add(c.x,c.y,c.z,kg);
 s.form[i]=CUBOID;s.span[i]=span;s.shift[i]=shift;
 s.member[i].kind=kind;if(kind)s.member[i].align(along);
 if(kind>=I_BEAM)s.member[i].wall=.02f;
 return i;
}
static void cantilever(int kind,float kg){
 reset();s.add(0,0,0);
 member({1,0,0},kind,kind==SLAB?2:1,{2.4f,.3f,.3f},kg,{-.004f,.146f,0});
 s.joints[s.jointCount++]={0,1,1.e6f};
}
static void deflect(){
 // Same fixture for all section shapes. A weld supports the near end
 // and the free end bends down before anything separates.
 auto& r=sim.connections;
 for(int kind=BEAM;kind<=TUBE;kind++){
  cantilever(kind,40);
  assert(sim.begin(s,o));
  int tip=sim.n-1;
  float y=sim.now[tip].p.y;
  run();
  assert(r.broken==0&&r.peak[1]>0&&r.damage[1]==0);
  assert(ab(sim.now[1].p.y-y)<.0001f);
  assert(y-sim.now[tip].p.y>.00001f&&y-sim.now[tip].p.y<.0005f&&sim.now[tip].q.z<-.000005f);

  s.kg[1]=(kind==ANGLE||kind==TEE)?600.f:2240.f;
  assert(sim.begin(s,o));
  float sag=0;
  while(sim.busy&&!r.broken){
   assert(sim.step());
   if(!r.broken)sag=maxv(sag,y-sim.now[tip].p.y);
  }
  assert(sag>.0002f&&sag<.02f&&r.broken>0&&r.brokenAt[0]<0);
  int failed=-1;
  for(int k=1;k<sim.scene.jointCount;k++)if(r.brokenAt[k]>0)failed=k;
  assert(failed>=1&&r.damage[failed]==1);
  double time=r.brokenAt[failed];run();
  assert(r.brokenAt[failed]==time&&sim.previous.failed>=1);
  assert(r.peak[failed]>r.limit(failed,sim.scene.joints[failed],sim.opt));
  // Original scene and rebake retain one intact authoring object.
  assert(s.n==2&&s.jointCount==1&&s.span[1].x==2.4f);
  assert(sim.begin(s,o)&&!r.broken&&r.brokenAt[failed]<0&&r.damage[failed]==0);
 }
 // Turning a profile through 90 degrees swaps its strong and weak axes.
 cantilever(I_BEAM,280);assert(sim.begin(s,o));run();
 assert(!r.broken);float strong=r.section[1].stiffness.z;
 s.member[1].u=2;s.member[1].v=-3;
 assert(sim.begin(s,o)&&r.section[1].stiffness.z<strong*.5f);run();
 assert(r.brokenAt[1]>.1&&r.brokenAt[0]<0);
 // Strength sliders protect the section without changing the map weld.
 o.strength=3;assert(sim.begin(s,o));run();assert(!r.broken);
 o.strength=1;s.surface[1].hardness=3.2f;
 assert(sim.begin(s,o));run();assert(!r.broken);
 // Legacy mode still models the beam as a single rigid body.
 o.flex=0;s.surface[1].hardness=1;
 assert(sim.begin(s,o));run();
 assert(!r.broken&&sim.n==2&&len(sim.now[1].p-s.center(1))<.0001f);
}

static void compression(){
 // An upright column on a cube. At 25 MPa the section carries 562.5 kN.
 // Three of four pieces weigh on the bottom cut. Shrinking at constant
 // mass preserves the reaction but quarters the capacity.
 reset();s.add(0,0,0);
 member({0,1,0},COLUMN,2,{.15f,2.4f,.15f},37500,{0,-.008f,0});
 s.joints[s.jointCount++]={0,1,1000};
 auto& r=sim.connections;
 assert(sim.begin(s,o));run();
 // Normalize combined loading by tensile capacity. Pure compression
 // must give 281.25 kN / 562.5 kN and then four times that ratio.
 assert(!r.broken&&ab(r.demand[1]/r.section[1].capacity-.5f)<.001f);
 assert(ab(r.limit(1,sim.scene.joints[1],sim.opt)-58.5f)<.01f);
 s.dims.edge*=.5f;
 assert(sim.begin(s,o));assert(sim.step());
 // Exact section ratio for the same static load. The first dynamic
 // step also contains the transient compression of the shorter column.
 auto& cut=r.section[1];
 Degrees load={{0,-281250.f/s.dims.unit(),0},{}};
 assert(ab(cut.equivalent(load,s.dims.unit(),1)/cut.capacity-2.f)<.001f);
 assert(!r.broken&&r.damage[1]>0&&r.demand[1]/cut.capacity>1.5f&&r.demand[1]/cut.capacity<2.6f);
 run();
 assert(r.brokenAt[0]<0&&r.brokenAt[1]>.04&&r.brokenAt[1]<.07);
}

static void impulse(){
 reset();member({0,12,0},BEAM,1,{2.4f,.3f,.3f},140);
 auto& r=sim.connections;
 assert(sim.begin(s,o));run();
 assert(!r.broken&&sim.now[0].p.y<s.center(0).y-4);
 for(int k=0;k<sim.scene.jointCount;k++)assert(r.peak[k]<.001f);
 // A transverse tap on the end excites bending. With no external
 // impulses the sum of spin and orbital angular momentum is unchanged.
 assert(sim.begin(s,o)&&sim.n==4);
 auto solve=[&](){return r.solve(sim.scene,sim.opt,sim.now,sim.body,sim.rest,
                                 sim.structure.velocity,1.f/240,1./240);};
 sim.body[3].vy=1;
 assert(!solve());
 V linear={},angular={};
 for(int i=0;i<sim.n;i++){
  const auto& b=sim.body[i];
  V p=vel(b)*b.kg;linear+=p;
  angular+=cross(sim.now[i].p-sim.now[0].p,p)+r.inertia[i].apply(vector3(b.omega));
 }
 assert(len(linear-V{0,35,0})<.001f&&len(angular-V{0,0,63})<.001f);
 assert(ab(sim.body[3].omega.z-sim.body[2].omega.z)>.001f);
 // A hard pull breaks just the last cut in one step. The rejected
 // impulse cannot transfer momentum or damage to the surviving cuts.
 o.strength=.1f;
 assert(sim.begin(s,o));sim.body[3].vx=64;
 assert(solve()==1&&r.brokenAt[2]>0&&r.damage[2]==1);
 assert(r.damage[0]==0&&r.damage[1]==0&&sim.body[3].vx==64);
 for(int i=0;i<3;i++)assert(sim.body[i].vx==0);
}
static void floorLoad(){
 // No authored welds. A complete slab bridges two rails and receives
 // its extra load through contacts. A heavy block fractures the slab.
 auto put=[](int kind,int axis,V size,V center){
  int i=member({},kind,axis,size,1);
  s.home[i]=center-solidCenter({},s.paint(i));s.fromDensity(i);
  return i;
 };
 reset();
 for(int i=-1;i<=1;i+=2)put(BEAM,3,{.4f,.3f,2.4f},{1.6f*i,.154f,0});
 int slab=put(SLAB,2,{3.6f,.18f,2.4f},{0,.394f,0});
 assert(sim.begin(s,o));run();
 float low=1,high=0;
 for(int i=0;i<sim.n;i++)if(sim.mesh.source[i]==slab){
  low=minv(low,sim.now[i].p.y);high=maxv(high,sim.now[i].p.y);
 }
 printf("Concrete 3.6 m slab on two supports: spread %.5f mm, %d fractures\n",1000*(high-low),sim.connections.broken);
 assert(!sim.connections.broken&&high-low>.00001f&&high-low<.003f);
 int load=put(PLAIN,0,{.48f,.5f,.48f},{0,.734f,0});
 s.kg[load]=5000;
 assert(sim.begin(s,o));run();
 bool split=false;
 for(int k=0;k<sim.scene.jointCount;k++)if(sim.connections.brokenAt[k]>0)
  split|=sim.mesh.source[sim.scene.joints[k].a]==slab;
 assert(split);
}
static void slabContacts(){
 reset();member({0,3,0},SLAB,2,{1.2f,.15f,1.2f},400);
 assert(sim.begin(s,o)&&sim.n==4&&sim.scene.jointCount==4);
 auto check=[](int a,int b,bool intact){
  assert(bool(sameSeam(&sim.body[a],b))==intact);
  assert(bool(sameSeam(&sim.body[b],a))==intact);
 };
 auto crack=[](int a,int b){
  for(int k=0;k<sim.scene.jointCount;k++){
   auto c=sim.scene.joints[k];
   if((c.a==a&&c.b==b)||(c.a==b&&c.b==a)){
    sim.connections.brokenAt[k]=0;sim.connections.broken++;
    sim.refreshSeams();return;
   }
  }
  assert(false);
 };
 check(0,1,true);check(2,3,true);check(0,2,true);check(1,3,true);
 check(0,3,true);check(1,2,true);
 // One intact path around a common corner still prevents self-contact.
 crack(0,1);
 check(0,1,false);check(0,3,true);check(1,2,true);
 // After a complete split, opposite tiles can touch even diagonally.
 crack(2,3);
 check(2,3,false);check(0,3,false);check(1,2,false);
 check(0,2,true);check(1,3,true);
}
static void redundantWelds(){
 // A closed weld loop next to a flexible object should not amplify
 // roundoff in its redundant constraints into enormous reactions.
 reset();
 for(int i=0;i<4;i++){
  member({i==1||i==2,2,i>1},PLAIN,0,{.6f,.6f,.6f},100);
  s.joints[s.jointCount++]={i,(i+1)%4,100};
 }
 member({-5,5,0},BEAM,1,{.6f,.6f,.6f},100);
 assert(sim.begin(s,o));sim.body[0].vx=.1f;
 for(int i=0;i<5;i++)assert(sim.step());
 assert(!sim.connections.broken);
 for(int k=0;k<4;k++)assert(sim.connections.peak[k]<10);
}
int main(){
 sim.detect();
 deflect();compression();impulse();floorLoad();slabContacts();redundantWelds();
 sim.stop();
 puts("Member sections: elastic bending, rupture, scale, compression and momentum PASS");
}
