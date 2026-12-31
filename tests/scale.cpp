#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>
static Scene scene,restored;
static Simulation world;
static MapFile file;
static bool closeTo(float a,float b){return ab(a-b)<.0001f*maxv(1.f,ab(b));}
int main(){
 world.detect();Options o;o.defaults();o.duration=1;o.drag=0;
 scene.make(3);scene.add(0,0,0);
 Event e={{0,3,7},{0,0,-1},0,0,0,50,20,1,.2f,4};
 assert(closeTo(e.massKg(),32.882003f)&&closeTo(e.density(),7850));
 for(int k=1;k<=8;k++){
  e.material=k;e.diameter=.05f;float m=e.massKg();assert(e.validBall());
  e.diameter=.1f;assert(closeTo(e.massKg(),8*m));
  e.diameter=3;assert(e.validBall()&&closeTo(e.density(),densities[k-1]));
 }
 e.material=0;assert(e.massKg()==50);
 e.material=4;e.diameter=.2f;
 scene.events[0]=e;scene.count=1;
 for(int k=0;k<3;k++){
  scene.dims={blockSide*(k==0?.5f:k==1?1.f:2.f),.25f};
  float scale=scene.dims.unit();
  assert(world.begin(scene,o));
  auto shot=world.scene.events[0];
  auto a=launch(shot),b=a.at(.2,world.opt);
  assert(closeTo((a.p.z-b.p.z)*scale,4)&&closeTo((a.p.y-b.p.y)*scale,.1962f));
  assert(closeTo(shot.diameter*scale,.2f)&&closeTo(shot.mass,e.massKg()));
  world.stop();
 }
 scene.dims={.5f,.2f};
 scene.add(1,1,0);scene.add(-1,1,0);scene.add(3,0,0);
 scene.form[1]=SPHERE;scene.form[2]=PRISM;scene.form[3]=PRISM_X;
 for(int k=0;k<4;k++)scene.kg[k]=volume(scene.form[k],.5f)*2400;
 assert(file.encode(scene,o));file.unpack(restored,o);
 assert(restored.dims.edge==.5f&&restored.dims.grid==.2f&&restored.events[0].material==4);
 for(int k=0;k<4;k++)assert(closeTo(restored.density(k),2400)&&samePaint(scene.paint(k),restored.paint(k)));
 file.data.events[0].material=10;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.encode(scene,o));file.data.dims.grid=0;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.encode(scene,o));file.data.blocks[0].paint.form=4;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 o.nodes=true;assert(!world.begin(scene,o));o.nodes=false;
 scene.count=0;assert(world.begin(scene,o));assert(!world.structure.count);
 while(world.busy)assert(world.step());
 assert(world.now[1].p.y<.34f&&world.now[2].p.y<.24f&&!world.body[3].pinned);
 // Occupied and empty parts of the same bounding cube. The sphere misses
 // the upper corner entirely, then makes a glancing contact on the slope.
 Particle a={},b={};a.form=SPHERE;b.form=PRISM;
 orient(a,{0,0,0,1});orient(b,{0,0,0,1});Axis n,m;float h,f;
 assert(!solidContact(&a,&b,ax(.55f,.34f,0),&n,&h,0));
 Axis delta=ax(.35f,.2f,0);
 assert(solidContact(&a,&b,delta,&n,&h,0)&&n.x>.85f&&n.y>.4f);
 assert(solidContact(&b,&a,mul3(delta,-1),&m,&f,0)&&closeTo(h,f)&&product(m,n)<-.999f);
 for(int shape=SPHERE;shape<=PRISM_X;shape++){
  BallHit hit;
  BallSweep sweep{{.253f,.241f,3},{0,0,-6},{},.02f,7,-1,-1,&hit};
  if(shape==PRISM_X){sweep.origin={3,.241f,.253f};sweep.travel={-6,0,0};}
  sweep.solid({},{0,0,0,1},shape);assert(hit.id<0);
  sweep.origin=sweep.travel*(-.5f);
  sweep.solid({},{0,0,0,1},shape);assert(hit.id==7&&hit.fraction<.5f);
 }
 // Changing the incoming material also changes restitution, at equal speed.
 float last=0;
 for(int k=0;k<2;k++){
  Event ball=e;ball.material=k?6:7;ball=scene.inWorld(ball);
  FlightPoint v={{},{0,-10,0}};
  BallHit floor;floor.normal={0,1,0};world.ballResponse(ball,v,floor);
  assert(v.v.y>last);last=v.v.y;
 }
 Event custom=e;custom.material=0;custom.ball={0,1,1600,.8f,.9f};
 custom=scene.inWorld(custom);
 FlightPoint high={{},{3,-10,0}},low=high;
 BallHit floor;floor.normal={0,1,0};world.ballResponse(custom,high,floor);
 custom.ball.friction=custom.ball.restitution=0;
 world.ballResponse(custom,low,floor);
 assert(high.v.y>low.v.y&&ab(high.v.x)<ab(low.v.x));
 printf("Scale: SI flight, 8 densities, shape sweeps, material bounce and SBX v9 PASS\n");
}
