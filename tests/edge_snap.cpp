#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>

static Scene s,loaded;
static MapEditor m;
static MapFile file;
static Options opt;
static float u;
static V world(V p){return p*(1/u)+V{0,m.floorPlane,0};}
static bool near(V a,V b){return len(a-b)<.00001f;}
static Paint panel(V meters,int normal){
 Paint p=palette[normal==2?0:1].paint;p.form=CUBOID;
 p.span=meters*(1/u);p.member.kind=SLAB;p.member.align(normal);
 p.kg=densities[p.surface.kind]*paintVolume(p,s.dims.edge);return p;
}
static void put(Paint p,V point){
 Cell c;
 assert(m.freePosition(s,world(point),p,c)&&m.colliding(s,c,p)<0);
 m.append(s,c,p);
}
static void reset(float edge){
 opt.defaults();s.make(3);s.dims.edge=edge;u=s.dims.unit();
 m.defaults();m.reset(s);m.construction=true;m.alignMode=0;
 m.brush=panel({4.8f,.18f,3.6f},2);
}
static void room(float edge){
 reset(edge);
 // Outside walls lie at x = ±2.4 m and z = ±1.8 m.
 for(int i=-1;i<=1;i+=2)put(panel({4.8f,2.4f,.2f},3),{0,1.2f,i*1.7f});
 for(int i=-1;i<=1;i+=2)put(panel({.2f,2.4f,3.2f},1),{i*2.3f,1.2f,0});
}
static void example(){
 room(blockSide);
 // Grab the roof with Ctrl and move it towards the centre of the room.
 // The initial 45 mm overhang on each axis is outside the capture zone.
 put(m.brush,{.045f,2.49f,.045f});
 s.name[0]={"Задняя стена"};s.name[1]={"Передняя стена"};
 s.name[2]={"Левая стена"};s.name[3]={"Правая стена"};s.name[4]={"Перекрытие"};
 assert(file.encode(s,opt));
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Corner.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 file.unpack(loaded,opt);
 assert(loaded.n==5&&near(loaded.center(4),world({.045f,2.49f,.045f})));
 for(int i=0;i<4;i++){
  V point;assert(jointContact(loaded,i,4,point)&&!solidsOverlap(loaded,i,4));
 }
}
static void check(float x,float z,int mask){
 m.clearPlan();
 Cell c;Paint p=m.brush;
 assert(m.placeFree(s,-1,1,1,world({x,0,z}),c,p));
 assert(m.edgeSnap.mask==mask);
 assert(near(p.span,m.brush.span)&&p.kg==m.brush.kg);
 V center=envelope(position(c,s.phase),p).center;
 assert(near(center,world({mask&1?0.f:x,(m.atHeight?m.heightM:2.4f)+.09f,mask&4?0.f:z})));
 for(int i=0;i<s.n;i++)assert(!solidsOverlap(position(c,s.phase),p,s.home[i],s.paint(i)));
}
static void checkScale(float edge){
 room(edge);
 check(.004f,-.021f,5);
 check(-.023f,.009f,5);
 check(-.018f,.06f,1);
 check(.05f,-.012f,4);
 check(.05f,-.055f,0);
 m.atHeight=true;m.heightM=2.4f;
 check(.014f,.014f,5);
 m.heightM=2.6f;check(.015f,.014f,0);
 m.atHeight=false;m.alignMode=2;
 check(.004f,-.004f,0);
}
static void partialRoof(){
 // Neither wall spans the roof. Each can supply just one outer edge.
 // This corner is deliberately off the origin and off the grid.
 reset(blockSide);
 V center={1.137f,0,-.653f};
 put(panel({.2f,2.4f,2.9f},1),center+V{-2.3f,1.2f,0});
 put(panel({4.2f,2.4f,.2f},3),center+V{0,1.2f,1.7f});
 Cell c;Paint p=m.brush;
 assert(m.placeFree(s,-1,1,1,world(center+V{.011f,0,-.017f}),c,p));
 assert(m.edgeSnap.mask==5);
 assert(near(envelope(position(c,s.phase),p).center,world(center+V{0,2.49f,0})));
}
static void movement(){
 // A butt seam and matching side edges. An arrow must leave the
 // transverse offset intact. Ctrl-drag can align both in one gesture.
 reset(blockSide);
 Paint slab=panel({2.f,.18f,1.2f},2);
 put(slab,{-1,.09f,0});put(slab,{1.05f,.09f,.06f});
 m.selectMatching(s,[](int i){return i==1;});m.movingXZ=true;
 m.moveAxis=1;m.moveDelta={-.04f,0,0};m.snapMove(s,false);
 assert(m.edgeSnap.mask==1&&near(m.moveDelta,{-.05f,0,0}));
 m.moveAxis=0;m.moveDelta={-.04f,0,-.047f};m.snapMove(s,false);
 assert(m.edgeSnap.mask==5&&near(m.moveDelta,{-.05f,0,-.06f}));
 assert(m.fineMove(s,m.moveDelta)&&!solidsOverlap(s,0,1));
 V point;assert(jointContact(s,0,1,point));
 // A flush alignment would run into the high stop. Leave the legal
 // raw position available, without advertising that edge as aligned.
 room(blockSide);
 Paint stop=palette[1].paint;stop.form=SPHERE;stop.diameter=.1f;
 put(stop,{2.445f,2.49f,0});
 check(-.012f,.070f,0);
 // A rotated horizontal pair uses the two in-plane directions.
 reset(blockSide);
 Q q=axisTurn({0,1,0},.36f);
 slab.orientation=storedRotation(q);
 put(slab,{0,.09f,0});
 V raw=world({0,.27f,0})+rotate(q,{-.011f,0,.017f});
 V delta=m.snapEdges(s,slab,raw,5);
 assert(m.edgeSnap.mask==5&&near(raw+delta,world({0,.27f,0})));
}
int main(){
 example();checkScale(blockSide);checkScale(1.f);checkScale(.3f);partialRoof();movement();
 puts("Edge snap: two-axis corners, single edges, metric range, locked height and free cursor PASS");
}
