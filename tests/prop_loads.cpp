#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/world_loads.hpp"
#include <cassert>

static Scene scene;
static LoadPath loads;
static Pose pose[MAX_N];

static void check(double actual,double expected){
 assert(std::abs(actual-expected)<1.e-5*maxv(1.,std::abs(expected)));
}
static int add(int x,int y,int z,int form,int part,float kg){
 int i=scene.n;scene.add(float(x),float(y),float(z),kg);
 scene.form[i]=form;scene.part[i]=part;
 pose[i]={scene.center(i),{0,0,0,1}};
 return i;
}
static int slab(int x,float thickness){
 int i=add(x,0,-2,CUBOID,0,800);
 scene.span[i]={3.6f,thickness,2.4f};
 scene.member[i].kind=SLAB;scene.member[i].align(2);
 pose[i].p=scene.center(i);return i;
}

static void twoSlabs(){
 scene.make(3);
 constexpr float thickness=.18f;
 int loaded=slab(-8,thickness),empty=slab(2,thickness);
 // Thirteen pieces previously excluded from the load overlay. Each retains
 // its own mass, including the lighter furniture in a full-cell collider.
 double extra=0;
 for(int k=0;k<13;k++){
  int form=k<10?BLOCK:k==10?PRISM:k==11?PRISM_X:SPHERE;
  int i=add(-8+k%6,1,-2+k/6,form,k<10?PANEL+k%8:0,float(k+1));
  scene.shift[i].y=thickness-pitch;pose[i].p=scene.center(i);
  extra+=scene.kg[i];
 }
 pose[scene.n-1].q=normalized({.2f,.3f,0,1});
 for(int pass=0;pass<2;pass++){
  scene.dims.edge=pass?blockSide*.5f:blockSide;
  float g=pass?5.f:9.81f;
  loads.solve(scene,pose,g);
  assert(!loads.excluded&&!loads.overflow&&!loads.unbalanced);
  check(loads.item[loaded].incoming,extra*g);
  check(loads.item[empty].incoming,0);
  check(loads.item[loaded].ground,(800+extra)*g);
  check(loads.item[empty].ground,800*g);
  check(loads.weight,(1600+extra)*g);
  check(loads.ground,loads.weight);
  for(int i=2;i<scene.n;i++){
   assert(loads.item[i].supports==1);
   check(loads.item[i].sent,scene.kg[i]*g);
  }
 }
 // The 8 mm allowance for two grid cubes never applies over a slab.
 pose[2].p.y+=pitch-blockSide;
 loads.solve(scene,pose,10);
 assert(!loads.item[2].connected);
 check(loads.item[loaded].incoming,(extra-scene.kg[2])*10);
}

static void pointAndRidge(){
 scene.make(3);
 int foot=slab(-3,.18f);
 int ball=add(0,1,0,SPHERE,0,100);
 int wedge=add(1,1,0,PRISM,0,50);
 int onBall=add(0,2,0,BLOCK,0,10);
 int onRidge=add(1,2,0,BLOCK,0,20);
 float top=pose[foot].p.y+.09f;
 pose[ball].p.y=top+blockSide/2;
 pose[wedge].p.y=top+blockSide/3;
 pose[onBall].p.y=pose[onRidge].p.y=top+blockSide*1.5f;
 loads.solve(scene,pose,10);
 check(loads.item[foot].incoming,1500);
 assert(!loads.item[onBall].connected&&!loads.item[onRidge].connected);
 // Overhanging sphere with its bottom pole outside the bearing face.
 pose[ball].p.x=pose[foot].p.x+scene.span[foot].x*.5f+.01f;
 pose[wedge].q={1,0,0,0}; // upside down on its ridge
 loads.solve(scene,pose,10);
 check(loads.item[foot].incoming,0);
 assert(loads.excluded==1&&!loads.item[ball].connected);
}

static void gridClearance(){
 scene.make(3);
 for(int i=0;i<8;i++)add(0,i,0,BLOCK,0,25);
 loads.solve(scene,pose,10);
 check(loads.ground,2000);check(loads.item[0].incoming,1750);
 assert(!loads.excluded&&!loads.unbalanced);
 pose[7].p.y+=.002f;
 loads.solve(scene,pose,10);
 check(loads.ground,1750);assert(!loads.item[7].connected);
 // A slab with the same dimensions as a cube has no grid mortar.
 pose[7].p=scene.home[7];
 scene.form[7]=CUBOID;scene.span[7]=V{1,1,1}*blockSide;
 loads.solve(scene,pose,10);
 check(loads.ground,1750);assert(!loads.item[7].connected);
}
int main(){
 twoSlabs();pointAndRidge();gridClearance();
 puts("Furniture and shapes on paired slabs, true gaps, point bearing and cube grid PASS");
}
