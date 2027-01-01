#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/recovery.hpp"
#include <cassert>

static Simulation sim;
static MapFile file;
static Scene source,loaded;
static Options options;

static void cubes(){
 options.defaults();options.duration=1;
 assert(!options.realisticCubes);
 source.make(3);
 source.add(0,0,0);source.add(0,1,0);source.add(0,2,0);
 source.set(1,palette[3].paint);source.fromDensity(1);
}

static void maps(){
 cubes();
 assert(file.encode(source,options)&&file.data.version==9);
 options.realisticCubes=1;
 file.unpack(loaded,options);
 assert(!options.realisticCubes);
 options.realisticCubes=1;
 assert(file.encode(source,options)&&file.data.version==17);
 assert(file.cubeFlag()==1&&!file.flexFlag());
 const u32 length=file.size();
 assert(length==file.transformOffset(source.n)+sizeof(int));
 assert(!file.verify(length-sizeof(int))&&!file.verify(length+1));
 byte* flag=(byte*)&file.data+file.transformOffset(source.n);
 *flag=0;assert(!file.verify(length));
 file.data.checksum=file.checksum();assert(!file.verify(length));
 *flag=2;file.data.checksum=file.checksum();assert(!file.verify(length));
 *flag=1;file.data.nodes=1;file.data.checksum=file.checksum();assert(!file.verify(length));
 options.nodes=true;assert(!file.encode(source,options)&&!sim.begin(source,options));
 options.nodes=false;options.realisticCubes=-1;
 assert(!file.encode(source,options)&&!sim.begin(source,options));
 options.realisticCubes=2;
 assert(!file.encode(source,options)&&!sim.begin(source,options));
}

static void mixed(){
 cubes();
 source.add(-4,3,2);
 Paint p=palette[3].paint;
 p.form=CUBOID;p.span={2.4f,.3f,.3f};
 p.member.kind=BEAM;p.member.align(1);
 p.orientation=storedRotation(axisTurn({0,1,0},.15f));
 source.set(3,p);source.name[3]={"Балка"};
 source.add(2,0,0);source.add(2,1,0);
 source.form[4]=source.form[5]=CUBOID;source.span[4]=source.span[5]={.3f,pitch,.3f};
 source.joints[source.jointCount++]={4,5,125};
 options.realisticCubes=1;options.flex=1;
 file.quick(97);assert(!file.exists());
 assert(file.encode(source,options)&&file.data.version==17);
 assert(file.write()&&file.read()&&!remove("SimBox-Map-97.sbx"));
 options.defaults();file.unpack(loaded,options);
 assert(options.realisticCubes&&options.flex&&!options.nodes);
 assert(loaded.n==source.n&&loaded.jointCount==1&&loaded.joints[0].limit==125);
 assert(!strcmp(loaded.objectTitle(3),"Балка"));
 for(int i=0;i<source.n;i++)assert(samePaint(source.paint(i),loaded.paint(i)));
 options.realisticCubes=0;
 assert(file.encode(source,options)&&file.data.version==16);
 options.realisticCubes=1;file.unpack(loaded,options);
 assert(!options.realisticCubes&&options.flex);
}

static void resume(){
 cubes();options.realisticCubes=1;options.flex=1;
 source.add(-4,6,2);
 Paint p=palette[3].paint;p.form=CUBOID;p.span={2.4f,.3f,.3f};
 p.member.kind=BEAM;p.member.align(1);source.set(3,p);
 Recovery save={};save.inspect(true);save.discard();
 assert(sim.begin(source,options)&&sim.structure.count==2&&sim.step());
 // Isolate restart behavior from which load first yields the beam.
 assert(sim.scene.jointCount>0);
 sim.connections.plastic[0]={0,.003f,0};
 auto& g=sim.structure;
 g.sever(1,sim.scene);
 assert(g.broken==1&&g.joints[1].broken);
 int tick=sim.tick;
 assert(save.save(sim,file,source,options)&&file.data.version==17);
 options.realisticCubes=0;
 assert(!save.save(sim,file,source,options));
 sim.stop();sim.connections.plastic[0]={};
 Recovery boot={};assert(boot.inspect(true)&&boot.restore(sim,file,loaded,options));
 assert(options.realisticCubes&&sim.opt.realisticCubes&&options.flex&&sim.tick==tick);
 assert(sim.connections.plastic[0].y==.003f);
 assert(g.broken==1&&g.joints[1].broken);
 assert(g.neighbor[1][2]==-1&&g.neighbor[2][3]==-1);
 assert(g.neighbor[0][2]==1&&g.neighbor[1][3]==0);
 assert(sim.step());sim.stop();boot.discard();
}

int main(){
 sim.detect();maps();mixed();resume();
 puts("SBX17 cube model, mixed maps, compatibility, invalid flags and checkpoint PASS");
}
