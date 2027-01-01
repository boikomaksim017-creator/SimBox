#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static Simulation sim;
static Scene scene;
static MapFile file;
static Options options;
static void near(float a,float b){assert(ab(a-b)<maxv(.00001f,ab(b)*.0001f));}

static void sameSection(){
 // Give a structural section the exact length and cross-section of a
 // lattice link. Compare both stiffness and failure under the same load.
 for(int i=0;i<materialCount;i++)for(float u=.5f;u<=2;u*=2){
  Paint p=palette[i].paint;
  p.form=CUBOID;p.span={pitch,blockSide,blockSide};
  p.member.kind=BEAM;p.member.align(1);
  auto m=materialLaw(p.surface);
  assert(m.E>0&&m.nu>0&&m.nu<.5f&&m.tension>0&&m.compression>0&&m.shear>0);
  Joint f={};f.physical(p.surface,p.surface,u);
  Connections::Section c={};c.init(p,1,u);
  near(f.stiffness,c.linearK.x);near(f.stiffness*f.shearRatio(),c.linearK.y);
  near(f.stiffness*Joint::gyration,c.stiffness.y);
  near(f.stiffness*Joint::gyration*f.twistRatio(),c.stiffness.x);
  float area=u*u*blockSide*blockSide;
  near(1000*c.capacity,m.tension*area);
  auto compare=[&](V force,V moment){
   f.force=force;f.moment=moment;f.measure({1,0,0},1);
   near(f.demand,c.equivalent({force,moment},u,1)/c.capacity);
  };
  compare({m.tension*area/u,0,0},{});near(f.demand,1);
  compare({-m.compression*area/u,0,0},{});near(f.demand,1);
  compare({0,m.shear*area/u,0},{});near(f.demand,1);
  compare({17437,-352,331},{83,-781,374});
  float stiffness=c.stiffness.y;
  p.surface.hardness*=2;
  c.init(p,1,u);near(stiffness,c.stiffness.y);near(1000*c.capacity,2*m.tension*area);
 }
 auto concrete=palette[0].paint.surface,steel=palette[3].paint.surface;
 auto mixed=faceLaw(concrete,steel);
 near(mixed.E,faceLaw(steel,concrete).E);
 assert(materialsSI[5].E<mixed.E&&mixed.E>materialsSI[0].E&&mixed.E<materialsSI[3].E);
 near(mixed.tension,materialsSI[0].tension);
 concrete.bond*=.25f;near(faceLaw(concrete,steel).tension,.25f*mixed.tension);
}

static void yielding(){
 Surface steel=palette[3].paint.surface;
 Joint j={};j.physical(steel,steel,1);
 Connections::Section c={};
 Paint p=palette[3].paint;p.form=CUBOID;p.span={pitch,blockSide,blockSide};
 p.member.kind=BEAM;p.member.align(1);c.init(p,1,1);
 V set={};
 auto load=[&](float stress){
  j.moment={0,0,stress*blockSide*blockSide*blockSide/6};
  j.measure({1,0,0},1,{0,0,0,1},.01f);
  c.flow(set,j.moment*.01f,1,.01f,1);
  near(set.z,j.plastic.z);
 };
 load(200.e6f);assert(!set.z);
 load(280.e6f);assert(set.z>0&&j.demand<1);
 float residual=set.z;load(0);assert(set.z==residual);
}

static void pair(){
 options.defaults();options.duration=1;options.gravity=0;
 scene.make(3);scene.add(0,0,0,500);scene.add(0,1,0,500);
 assert(sim.begin(scene,options));
 assert(sim.structure.count==1&&sim.structure.joints[0].stiffness==9.e6f);
 options.realisticCubes=1;
 for(int k=0;k<2;k++){
  scene.surface[0]=scene.surface[1]=palette[k?3:0].paint.surface;
  assert(sim.begin(scene,options)&&sim.structure.count==1);
  assert(sim.scene.kg[1]==500&&sim.body[0].pinned);
  sim.body[1].vy=180;
  assert(sim.step());
  assert(sim.structure.broken==(k?0:1));
 }
 scene.surface[1].bond=0;
 assert(sim.begin(scene,options)&&!sim.structure.count);
 scene.surface[1].bond=1;scene.shift[1].x=.02f;
 assert(sim.begin(scene,options)&&!sim.structure.count);
}

static void bridges(){
 // Same concrete paint, span and supports. The front bridge is made of
 // cubes, the rear is one continuous member with two manual anchors.
 scene.make(3);options.defaults();options.flex=1;options.realisticCubes=1;
 options.duration=2;
 for(int z=-2;z<=2;z+=4){
  for(int x=-3;x<=3;x+=6)scene.add(x,0,z);
  if(z==2){
   for(int x=-3;x<=3;x++)scene.add(x,1,z);
  }else{
   scene.add(-3,1,z);
   scene.form[2]=CUBOID;scene.span[2]={6*pitch+blockSide,blockSide,blockSide};
   scene.member[2].kind=BEAM;scene.member[2].align(1);
   scene.shift[2].y=blockSide-pitch;
   scene.joints[scene.jointCount++]={0,2,5000};
   scene.joints[scene.jointCount++]={1,2,5000};
  }
 }
 for(int i=0;i<scene.n;i++)scene.fromDensity(i);
 assert(file.encode(scene,options)&&file.data.version==17);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Materials.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 float reference=0;
 for(int i=1;i>=0;i--){
  options.realisticCubes=i;
  assert(sim.begin(scene,options));
  assert(sim.structure.count==8&&sim.mesh.firstJoint==2);
  assert(sim.connections.section[2].law.E==materialsSI[0].E);
  assert((sim.structure.joints[0].law.E>0)==bool(i));
  while(sim.busy)assert(sim.step());
  printf("Two bridges, mode %d, breaks %d / %d, centre drop (mm) %.4g / %.4g\n",i,
    sim.structure.broken,sim.connections.broken,1000*(scene.center(8).y-sim.now[8].p.y),
    1000*(scene.center(2).y-sim.now[sim.mesh.id(2,3)].p.y));
  float memberDrop=scene.center(2).y-sim.now[sim.mesh.id(2,3)].p.y;
  float cubeDrop=scene.center(8).y-sim.now[8].p.y;
  assert(!sim.connections.broken&&memberDrop>0&&memberDrop<.0001f);
  if(i){
   // Matching order of deflection despite the different support joints.
   assert(!sim.structure.broken&&cubeDrop>.3f*memberDrop&&cubeDrop<3*memberDrop);
   reference=memberDrop;
   for(int j=0;j<sim.n;j++)assert(len(sim.now[j].p-sim.scene.center(j))<.005f);
  }else{
   // Original mass-independent game thresholds cannot support these
   // density-based cubes. Switching does not change the other span.
   assert(sim.structure.broken>0&&cubeDrop>.3f);
   assert(ab(memberDrop-reference)<.000002f);
  }
 }
}
int main(){
 sim.detect();sameSection();yielding();pair();bridges();sim.stop();
 puts("SI material laws, scaling, mixed joints, steel set, impulse, legacy and mixed bridges PASS");
}
