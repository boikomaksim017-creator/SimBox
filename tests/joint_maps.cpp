#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>
#include <initializer_list>
#include <limits>

static Scene scene,loaded;
static MapFile file;
static Options opt;
static SolidSweep sweep;

static void plate(int x,int y,float dx){
 Paint p=palette[2].paint;
 p.form=CUBOID;p.span={.18f,.6f,.6f};p.member.kind=SLAB;p.member.align(1);
 p.shift={dx,0,0};
 scene.add(float(x),float(y),0);scene.set(scene.n-1,p);
}
static void reject(Connection c){
 assert(file.read());
 memcpy((byte*)&file.data+file.jointOffset(1),&c,sizeof(c));
 file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
}
int main(){
 opt.defaults();scene.make(3);
 // Neighbouring .18 m walls meet exactly even with a .60 m grid.
 plate(0,0,0);plate(1,0,-.42f);plate(1,1,-.42f);
 scene.joints[0]={0,1,14.25f};scene.joints[1]={2,1,800};scene.jointCount=2;
 V at;
 assert(jointContact(scene,0,1,at)&&ab(at.x-.09f)<.00001f);
 assert(jointContact(scene,1,2,at)&&!jointContact(scene,0,2,at));
 int found=0;
 assert(sweep.pairs(scene,[&](int a,int b){
  assert(a<b);if(jointContact(scene,a,b,at))found++;return true;
 })&&found==2);
 assert(!sweep.pairs(scene,[](int,int){return false;}));

 file.quick(93);assert(!file.exists());
 assert(file.encode(scene,opt)&&file.data.version==13&&file.write()&&file.read());
 assert(file.size()==file.jointOffset(2)&&file.jointCount()==2);
 assert(!file.verify(file.size()-1)&&!file.verify(file.jointOffset(0)-1));
 file.unpack(loaded,opt);
 assert(loaded.jointCount==2&&loaded.n==scene.n);
 for(int i=0;i<loaded.n;i++)assert(samePaint(loaded.paint(i),scene.paint(i)));
 for(int i=0;i<2;i++){
  Connection a=loaded.joints[i],b=scene.joints[i];
  assert(a.a==b.a&&a.b==b.b&&a.limit==b.limit);
 }
 auto p=loaded.paint(1);p.yaw();
 assert(p.shift.x==0&&p.shift.z==-.42f);
 p.yaw();p.yaw();p.yaw();assert(samePaint(p,loaded.paint(1)));

 // Even a freshly recomputed checksum cannot authorize invalid endpoints,
 // edge-only contacts, the same joint in reverse, or a bogus strength.
 reject({0,0,100});reject({1,0,99});reject({2,0,100});
 reject({1,-1,100});reject({1,3,100});reject({1,2,.009f});
 reject({1,2,1.e9f});reject({1,2,std::numeric_limits<float>::quiet_NaN()});
 for(int n:{-1,MAX_CONNECTIONS+1}){
  assert(file.read());u32 bytes=file.size();
  memcpy((byte*)&file.data+file.shiftOffset(3),&n,sizeof(n));
  assert(file.size()==0&&!file.verify(bytes));
 }
 assert(!remove("SimBox-Map-93.sbx"));
 scene.jointCount=0;
 assert(file.encode(scene,opt)&&file.data.version==13);
 file.unpack(loaded,opt);assert(loaded.jointCount==0&&loaded.shift[1].x==-.42f);
 // Logical reservations are disjoint in all three invalid scenes.
 scene.shift[1].x=-.45f;assert(!file.encode(scene,opt));
 scene.shift[1].x=100;assert(!file.encode(scene,opt));
 scene.shift[1].x=std::numeric_limits<float>::infinity();assert(!file.encode(scene,opt));
 scene.shift[1].x=-.42f;scene.jointCount=2;
 scene.erase(0);
 assert(scene.jointCount==1&&scene.joints[0].a==0&&scene.joints[0].b==1);
 assert(scene.joints[0].limit==800&&file.encode(scene,opt));
 scene.erase(1);assert(scene.jointCount==0);

 // No offsets are needed for vertically stacked full-height parts.
 scene.make(3);plate(0,0,0);plate(0,1,0);
 scene.joints[0]={0,1,1.e8f};scene.jointCount=1;
 assert(file.encode(scene,opt)&&file.data.version==13);file.unpack(loaded,opt);
 assert(loaded.jointCount==1&&loaded.joints[0].limit==1.e8f);
 scene.jointCount=0;assert(file.encode(scene,opt)&&file.data.version==12);
 file.unpack(loaded,opt);assert(!loaded.jointCount&&!loaded.paint(1).shifted());
 loaded.shift[0]={1,1,1};loaded.jointCount=1;loaded.make(0);
 assert(!loaded.jointCount&&!loaded.paint(0).shifted());
 assert(file.encode(loaded,opt)&&file.data.version==9);
 // At full capacity the packed tail extends to the last few KiB of Data.
 scene.make(3);scene.limits.blocks=MAX_N;
 p=palette[2].paint;p.form=CUBOID;p.span={pitch,pitch,pitch};p.shift.x=.0002f;
 for(int x=0;x<32;x++)for(int y=0;y<32;y++)for(int z=0;z<32;z++){
  scene.add(float(x-16),float(y),float(z-16));
  int i=scene.n-1;scene.set(i,p);
  if(x)scene.joints[scene.jointCount++]={i,i-1024,100};
  if(y)scene.joints[scene.jointCount++]={i,i-32,100};
  if(z)scene.joints[scene.jointCount++]={i,i-1,100};
 }
 assert(file.encode(scene,opt));file.unpack(loaded,opt);
 assert(loaded.jointCount==95232&&loaded.n==MAX_N);
 assert(loaded.joints[loaded.jointCount-1].b==MAX_N-2);
 puts("SBX13 offsets, face joints, invalid links, overlaps, erase, legacy reload and 95232 joints PASS");
}
