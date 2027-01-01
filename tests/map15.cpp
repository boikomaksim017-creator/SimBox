#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>

static Scene scene,loaded;
static MapFile file;
static Options opt;
static Simulation sim;

static void plates(){
 scene.make(3);opt.defaults();opt.duration=1;
 // Two plates touch over the whole face. Their old 2x1x2 cell
 // reservations overlap but their distinct anchors remain addressable.
 Paint p=palette[0].paint;
 p.form=CUBOID;p.span={1.2f,.18f,1.2f};p.member.kind=SLAB;p.member.align(2);
 scene.add(0,0,0);scene.set(0,p);
 p.shift={-pitch,.18f,0};scene.add(1,0,0);scene.set(1,p);
}
static void reject(){
 file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
}
static void compact(){
 plates();file.quick(95);
 assert(file.encode(scene,opt)&&file.data.version==15&&file.flexFlag()==0);
 assert(!file.exists()&&file.write()&&file.read());
 assert(!remove("SimBox-Map-95.sbx"));
 opt.flex=1;file.unpack(loaded,opt);
 assert(!opt.flex&&loaded.n==2&&!loaded.name[0].value[0]&&samePaint(scene.paint(1),loaded.paint(1)));
 V point;
 assert(jointContact(loaded,0,1,point)&&!solidsOverlap(loaded,0,1));
 // Collision checks apply without any authored joint, including
 // two unshifted pieces and anchors outside the map.
 V shift=scene.shift[1];scene.shift[1]={};
 assert(!file.encode(scene,opt));
 scene.shift[1]=shift;scene.shift[1].y-=.001f;
 assert(!file.encode(scene,opt));
 scene.home[1]=scene.home[0];scene.shift[1]={0,.18f,0};
 assert(!solidsOverlap(scene,0,1)&&!file.encode(scene,opt));
 // The last logical cell need not provide space for the whole extent.
 plates();scene.erase(1);scene.home[0].x=39*pitch;
 scene.shift[0].x=-pitch;
 assert(file.encode(scene,opt)&&file.data.version==15);
 scene.shift[0].x+=.001f;assert(!file.encode(scene,opt));
 scene.home[0].x=40*pitch;scene.shift[0].x=-2*pitch;
 assert(!file.encode(scene,opt));
}
static void names(){
 plates();opt.flex=1;
 scene.name[0]={"Плита A"};scene.name[1]={"Этаж 2"};
 scene.name[1].value[47]='x';
 scene.joints[scene.jointCount++]={0,1,135};
 assert(file.encode(scene,opt)&&file.data.version==15&&file.flexFlag()==1);
 u32 len=file.size();
 assert(len==file.jointOffset(1)+sizeof(int)+2*sizeof(ObjectName));
 assert(!file.verify(len-1)&&!file.verify(len+1));
 opt.flex=0;file.unpack(loaded,opt);
 assert(opt.flex&&loaded.jointCount==1&&loaded.joints[0].limit==135);
 assert(!strcmp(loaded.objectTitle(0),"Плита A")&&!strcmp(loaded.objectTitle(1),"Этаж 2"));
 assert(!loaded.name[1].value[47]); // stale bytes were not persisted
 loaded.set(0,loaded.paint(0));assert(!strcmp(loaded.objectTitle(0),"Плита A"));
 loaded.erase(0);assert(!strcmp(loaded.objectTitle(0),"Этаж 2"));
 loaded.add(3,0,0);assert(!loaded.name[1].value[0]);
 loaded.make(0);assert(!loaded.name[0].value[0]);
 byte* raw=(byte*)&file.data;
 raw[file.nameOffset(0)]=0xff;reject();
 assert(file.encode(scene,opt));
 memset(raw+file.nameOffset(1),'X',sizeof(ObjectName));reject();
 assert(file.encode(scene,opt));
 int flag=2;memcpy(raw+file.jointOffset(1),&flag,sizeof(flag));reject();
 assert(file.encode(scene,opt));
 file.data.version=14;assert(!file.verify(len));
 scene.name[1].value[0]='\n';assert(!file.encode(scene,opt));
 // Names alone promote an ordinary cube map, including a node bake.
 scene.make(3);scene.add(0,0,0);opt.defaults();opt.nodes=true;
 scene.name[0]={"Куб"};
 assert(file.encode(scene,opt)&&file.data.version==15);
 file.unpack(loaded,opt);assert(opt.nodes&&!opt.flex&&!strcmp(loaded.objectTitle(0),"Куб"));
 scene.name[0]={};
 assert(file.encode(scene,opt)&&file.data.version==9);
 file.unpack(loaded,opt);assert(!loaded.name[0].value[0]);
}
static void shapes(){
 // An empty corner of the bounding box is usable. Touch exactly and
 // then advance 1 mm to exercise both orders of each shape pair.
 Paint cube=palette[0].paint,ball=cube,prism=cube,cross=cube;
 ball.form=SPHERE;prism.form=PRISM;cross.form=PRISM_X;
 float r=blockSide*.5f;
 auto touch=[](Paint a,Paint b,V offset,V axis){
  V origin=envelope({},a).center-envelope({},b).center;
  for(int i=-1;i<=1;i++){
   V p=origin+offset+axis*(i*.001f);
   assert(solidsOverlap({},a,p,b)==(i<0));
   assert(solidsOverlap(p,b,{},a)==(i<0));
  }
 };
 V diagonal=unit({1,1,0}),normal=unit({2,1,0});
 touch(ball,ball,diagonal*(2*r),diagonal);
 touch(cube,ball,V{r,r,0}+diagonal*r,diagonal);
 touch(prism,ball,V{r*.5f,0,0}+normal*r,normal);
 touch(cross,ball,V{0,normal.y*r,(.5f+normal.x)*r},{0,0,1});
 touch(prism,cube,{1.5f*r,r,0},{1,0,0});
 touch(prism,prism,{1.5f*r,r,0},{1,0,0});
 touch(prism,cross,{1.5f*r,r,0},{1,0,0});
 Paint tube=cube;tube.form=CUBOID;tube.span={1.2f,1.2f,2.4f};
 tube.member.kind=TUBE;tube.member.align(3);tube.member.wall=.06f;
 V corner=unit({-1,0,1});
 touch(tube,ball,V{.54f,0,1.2f}+corner*r,corner);

 // Validate the same placement again at the actual map I/O boundary.
 scene.make(3);scene.add(0,0,0);scene.add(1,0,0);
 scene.set(0,prism);scene.set(1,ball);scene.name[0]={"Призма"};
 scene.shift[1]=V{r*.5f,0,0}+normal*r-V{pitch,0,0};
 opt.defaults();assert(file.encode(scene,opt));
 scene.shift[1]+=normal*(-.001f);assert(!file.encode(scene,opt));
}
static void checkpoint(int flex){
 plates();opt.flex=flex;scene.name[1]={"Перекрытие"};
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(scene,opt)&&sim.step());
 int tick=sim.tick,bodies=sim.n;
 assert(save.save(sim,file,scene,opt));
 sim.stop();scene.make(0);opt.defaults();opt.flex=!flex;
 Recovery boot={};assert(boot.inspect(true)&&boot.restore(sim,file,scene,opt));
 assert(scene.n==2&&sim.n==bodies&&sim.tick==tick&&opt.flex==flex);
 assert(!strcmp(scene.objectTitle(1),"Перекрытие"));
 assert(scene.shift[1].y==.18f&&scene.shift[1].x==-pitch);
 assert(sim.step());sim.stop();boot.discard();
}
int main(){
 sim.detect();compact();names();shapes();checkpoint(0);checkpoint(1);
 puts("SBX15 names, dense anchors, precise solids and checkpoint restore PASS");
}
