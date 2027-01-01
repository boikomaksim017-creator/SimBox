#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>
#include <limits>

static Scene scene,loaded;
static MapFile file;
static Options opt;
static Simulation sim;

static void reset(){
 scene.make(3);opt.defaults();opt.duration=1;
}
static void reject(int i,MapFile::Transform t){
 assert(file.read());
 memcpy((byte*)&file.data+file.transformOffset(i),&t,sizeof(t));
 file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
}
static void roundTrip(){
 reset();opt.flex=1;
 Paint p=palette[3].paint;
 p.form=CUBOID;p.span={2.75f,.2f,.14f};p.member={ANGLE,3,2,.014f};
 p.orientation=storedRotation(axisTurn(unit({1,2,-3}),.468f));p.shift={.024f,.114f,0};
 scene.add(0,5,0);scene.set(0,p);scene.name[0]={"Уголок"};
 scene.add(-4,1,1);scene.form[1]=SPHERE;scene.diameter[1]=.215f;
 scene.add(-2,3,-4);scene.form[2]=PRISM;scene.diameter[2]=1.376f;
 scene.orientation[2]=storedRotation(axisTurn({0,0,1},.723f));
 scene.add(-2,0,4);scene.add(-2,1,4);
 scene.form[3]=scene.form[4]=CUBOID;
 scene.span[3]=scene.span[4]={.3f,pitch,.3f};
 scene.joints[scene.jointCount++]={3,4,125};
 file.quick(96);assert(!file.exists());
 assert(file.encode(scene,opt)&&file.data.version==16&&file.write()&&file.read());
 assert(file.size()==file.nameOffset(scene.n)+scene.n*sizeof(MapFile::Transform));
 assert(!file.verify(file.size()-1)&&!file.verify(file.size()+1));
 opt.flex=0;file.unpack(loaded,opt);
 assert(opt.flex&&loaded.n==5&&loaded.jointCount==1&&loaded.joints[0].limit==125);
 assert(!strcmp(loaded.objectTitle(0),"Уголок"));
 for(int i=0;i<scene.n;i++){
  assert(samePaint(loaded.paint(i),scene.paint(i)));
  assert(len(loaded.center(i)-scene.center(i))<.000001f);
  assert(loaded.side(i)==scene.side(i));
 }
 // Include the transform bytes in the checksum. Even a rechecksummed
 // file must reject invalid quaternions and incompatible dimensions.
 ((byte*)&file.data)[file.transformOffset(1)]^=1;
 assert(!file.verify(file.size()));
 reject(1,{{2,0,0,1},0});reject(1,{{0,0,0,.4f},0});
 reject(1,{{std::numeric_limits<float>::quiet_NaN(),0,0,1},0});
 reject(1,{{},std::numeric_limits<float>::infinity()});
 reject(1,{{},-1});reject(1,{{},.001f});reject(0,{p.orientation,.2f});
 assert(!remove("SimBox-Map-96.sbx"));
}
static void versions(){
 reset();scene.add(0,2,0);
 scene.diameter[0]=.8f;
 assert(file.encode(scene,opt)&&file.data.version==16);
 file.unpack(loaded,opt);assert(loaded.side(0)==.8f);
 scene.diameter[0]=0;scene.orientation[0]=storedRotation(axisTurn({1,0,0},.123f));
 assert(file.encode(scene,opt)&&file.data.version==16);
 file.unpack(loaded,opt);assert(loaded.turned(0));
 opt.nodes=true;assert(!file.encode(scene,opt));
 scene.orientation[0]={};scene.name[0]={"A"};
 assert(file.encode(scene,opt)&&file.data.version==15);
 file.unpack(loaded,opt);
 assert(!loaded.turned(0)&&!loaded.shifted(0)&&loaded.rotation(0).w==1&&loaded.side(0)==blockSide);
 scene.name[0]={};
 assert(file.encode(scene,opt)&&file.data.version==9);
}
static void oriented(){
 reset();
 // Parallel diagonal beams have overlapping AABBs and disjoint solids.
 // At exact face contact the joint must be valid after a round trip.
 Paint p=palette[2].paint;
 p.form=CUBOID;p.span={2.4f,.24f,.2f};
 p.orientation=storedRotation(axisTurn({0,1,0},.718f));
 scene.add(-2,1,0);scene.set(0,p);
 scene.add(-2,1,1);
 V normal=rotate(p.rotation(),{0,0,1});
 p.shift=normal*p.span.z-V{0,0,pitch};scene.set(1,p);
 scene.joints[scene.jointCount++]={0,1,42};
 assert(file.encode(scene,opt)&&file.data.version==16);
 file.unpack(loaded,opt);
 V point;assert(jointContact(loaded,0,1,point)&&!solidsOverlap(loaded,0,1));
 scene.jointCount=0;scene.shift[1]+=normal*(-.001f);
 assert(!file.encode(scene,opt));
}
static void resume(){
 reset();scene.add(0,4,0);scene.form[0]=PRISM_X;scene.diameter[0]=.9f;
 scene.orientation[0]=storedRotation(axisTurn(unit({1,2,3}),.357f));
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(scene,opt)&&sim.step());
 int tick=sim.tick;Pose baked=sim.now[0];
 assert(save.save(sim,file,scene,opt)&&file.data.version==16);sim.stop();
 Recovery boot={};assert(boot.inspect(true)&&boot.restore(sim,file,loaded,opt));
 assert(sim.tick==tick&&samePaint(loaded.paint(0),scene.paint(0)));
 assert(!memcmp(&baked,&sim.now[0],sizeof(Pose)));
 assert(sim.step());sim.stop();boot.discard();
}
int main(){
 sim.detect();roundTrip();versions();oriented();resume();
 puts("SBX16 rotations, primitive size, oriented contact, corruption rejection and checkpoint PASS");
}
