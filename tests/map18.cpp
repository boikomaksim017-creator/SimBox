#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>
#include <limits>

static Scene source,loaded;
static MapFile file;
static Options opt;
static Simulation sim;

static void panels(){
 opt.defaults();source.make(3);
 for(int i=0;i<3;i++){
  source.add(float(i),0,0);
  source.form[i]=CUBOID;source.span[i]={pitch,1.8f,.2f};
 }
 source.joints[0]={0,1,25,HINGE,2,50,20};
 source.joints[1]={0,1,35,HINGE,2,50,80};
 source.joints[2]={2,1,150};
 source.jointCount=3;
}

static void compatibility(){
 panels();
 // Check actual legacy bytes, including the stride of consecutive links.
 // Opening a legacy map over typed connectors must clear all four bytes.
 source.jointCount=2;
 source.joints[0]={0,1,32};source.joints[1]={2,1,64};
 const MapFile::LegacyJoint old[]={{0,1,32},{2,1,64}};
 for(int realistic=0;realistic<=1;realistic++){
  opt.realisticCubes=realistic;
  assert(file.encode(source,opt)&&file.data.version==(realistic?17u:13u));
  assert(file.jointOffset(2)-file.jointOffset(0)==24);
  assert(!memcmp((const byte*)&file.data+file.jointOffset(0),old,24));
  loaded.joints[0]=loaded.joints[1]={0,1,30,HINGE,3,10,90};
  file.unpack(loaded,opt);
  assert(loaded.jointCount==2&&opt.realisticCubes==realistic);
  for(int k=0;k<2;k++){
   auto c=loaded.joints[k];
   assert(c.kind==WELD&&c.validFastener()&&c.a==old[k].a&&c.b==old[k].b&&c.limit==old[k].limit);
  }
 }
 source.joints[1].axis=1;
 assert(!file.encode(source,opt)); // Never silently truncate malformed metadata.
}

static void roundTrip(){
 panels();source.name[1]={"Дверь"};
 file.quick(92);assert(!file.exists());
 assert(file.encode(source,opt)&&file.data.version==18&&file.write()&&file.read());
 assert(!remove("SimBox-Map-92.sbx"));
 assert(file.jointOffset(3)-file.jointOffset(0)==48);
 assert(!file.verify(file.size()-1)&&!file.verify(file.size()+1));
 opt.realisticCubes=1;file.unpack(loaded,opt);
 assert(!opt.realisticCubes&&!opt.flex&&loaded.jointCount==3);
 assert(!strcmp(loaded.objectTitle(1),"Дверь"));
 assert(!memcmp(source.joints,loaded.joints,3*sizeof(Connection)));
 JointSite a={},b={};
 assert(jointSite(loaded,loaded.joints[0],a)&&jointSite(loaded,loaded.joints[1],b));
 assert(b.point.y-a.point.y>1.f);
 opt.realisticCubes=1;opt.flex=1;
 for(int k=1;k<ROPE;k++){ // Face fasteners in SBX 18
  source.jointCount=1;source.joints[0]={1,0,20,byte(k),3,0,100};
  assert(file.encode(source,opt)&&file.data.version==18);
  Options result={};file.unpack(loaded,result);
  assert(result.realisticCubes&&result.flex);
  assert(loaded.jointCount==1&&!memcmp(loaded.joints,source.joints,sizeof(Connection)));
 }
}

static void layered(){
 panels();
 file.quick(92);assert(!file.exists());
 const byte kinds[]={GLUE,MORTAR,MONOLITH};
 for(byte kind:kinds)for(int slot=0;slot<3;slot++){
  // The layer can precede, separate or follow the point fasteners.
  source.joints[slot]={1,0,120,kind,2,50,50};
  source.joints[(slot+1)%3]={0,1,25,BOLT,2,50,50};
  source.joints[(slot+2)%3]={0,1,40,SCREW,2,75,25};
  assert(file.encode(source,opt)&&file.data.version==18&&file.write()&&file.read());
  assert(!remove("SimBox-Map-92.sbx"));
  file.unpack(loaded,opt);
  assert(loaded.jointCount==3&&!memcmp(source.joints,loaded.joints,3*sizeof(Connection)));
  // An intervening point must not hide an existing layer, or vice versa.
  source.jointCount=4;
  source.joints[3]={0,1,15,GLUE,1,0,90};assert(!file.encode(source,opt));
  source.joints[3]={1,0,25,RIVET,3,50,50};assert(!file.encode(source,opt));
  source.joints[3]={0,1,90};assert(!file.encode(source,opt));
  source.jointCount=3;
 }
}

static void malformed(){
 panels();
 auto reject=[](Connection c){
  assert(file.encode(source,opt));
  memcpy((byte*)&file.data+file.jointOffset(1),&c,16 /* SBX 18 prefix */);
  file.data.checksum=file.checksum();
  assert(!file.verify(file.size()));
 };
 reject({0,1,1,HINGE,2,50,20}); // Same site.
 reject({1,0,1,SCREW,3,50,20}); // Reversed, different kind and axis.
 reject({1,0,1}); // A legacy weld excludes any other connector.
 reject({1,2,1,NAIL,1,70,50}); // The legacy weld comes last.
 source.joints[0]={1,0,10,GLUE,2,50,50};
 reject({0,1,1,MORTAR,1,25,75});
 reject({0,1,1,GLUE,1,25,75});
 reject({0,1,1,MONOLITH,1,25,75});
 reject({0,1,1});
 reject({1,2,10,GLUE,2,50,50});
 panels();
 source.joints[0]={0,1,10};
 source.joints[1]={1,0,10,GLUE,2,50,50};assert(!file.encode(source,opt));
 source.joints[1]={1,0,10,BOLT,2,50,50};assert(!file.encode(source,opt));
 panels();
 reject({0,1,1,WELD,2,0,0});
 reject({0,1,1,FASTENER_COUNT,2,20,20});
 reject({0,1,1,HINGE,0,50,80});reject({0,1,1,HINGE,4,50,80});
 reject({0,1,1,HINGE,1,101,80});reject({0,1,1,HINGE,1,50,101});
 reject({0,2,1,HINGE,1,50,80}); // Valid endpoints, no shared face.
 reject({0,3,1,HINGE,1,50,80});
 reject({1,1,1,HINGE,1,50,80});
 reject({0,1,std::numeric_limits<float>::quiet_NaN(),HINGE,1,50,80});
 assert(file.encode(source,opt));
 ((byte*)&file.data)[file.jointOffset(1)+15]^=1;assert(!file.verify(file.size()));
 assert(file.encode(source,opt));file.data.nodes=1;
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.encode(source,opt));
 int bad=2;
 memcpy((byte*)&file.data+file.transformOffset(source.n),&bad,sizeof(bad));
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
}

static void cubes(){
 opt.defaults();source.make(3);source.add(0,0,0);source.add(1,0,0);
 source.jointCount=1;source.joints[0]={0,1,80,BOLT,1,25,75};
 assert(file.encode(source,opt)&&file.data.version==18);
 file.unpack(loaded,opt);assert(loaded.joints[0].kind==BOLT&&!opt.realisticCubes);
 // Plain cubes can use the node solver only without a manual fastener.
 file.data.nodes=1;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 opt.nodes=true;assert(!file.encode(source,opt));
 source.jointCount=0;assert(file.encode(source,opt)&&file.data.version==9);
}

static void resume(){
 panels();opt.duration=1;opt.flex=1;opt.gravity=0;
 // Baking splits the glue layer across beam sections, but the centre
 // bolt stays a single connection. Restore both and the hinge pair.
 for(int i=0;i<2;i++){
  Paint p=palette[2].paint;
  p.form=CUBOID;p.span={2.4f,.3f,.3f};p.member.kind=BEAM;p.member.align(1);
  p.shift.y=-.3f*i;
  source.add(-6,float(i),2);source.set(3+i,p);
 }
 source.joints[source.jointCount++]={3,4,500,GLUE,2,50,50};
 source.joints[source.jointCount++]={3,4,50,BOLT,2,50,50};
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(source,opt)&&sim.step());
 int expanded=sim.mesh.firstJoint;
 assert(sim.mesh.originalJoints==5&&expanded>5);
 assert(save.save(sim,file,source,opt)&&file.data.version==18);
 sim.stop();
 Recovery boot={};assert(boot.inspect(true)&&boot.restore(sim,file,loaded,opt));
 assert(loaded.jointCount==5&&sim.mesh.firstJoint==expanded&&sim.mesh.originalJoints==5);
 assert(!memcmp(loaded.joints,source.joints,5*sizeof(Connection)));
 assert(sim.step());sim.stop();boot.discard();
}

int main(){
 sim.detect();compatibility();roundTrip();layered();malformed();cubes();resume();
 puts("SBX18 fasteners, legacy 12-byte links, layer and point validation, mixed restart PASS");
}
