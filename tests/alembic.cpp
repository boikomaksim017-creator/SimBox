#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/alembic.hpp"
#include <cassert>

static Simulation sim;
static abc::Export writer;
static Pose poses[MAX_N];
static NodeShape cells[MAX_N];
static void load(double t){
 assert(sim.cache.sample(t,sim.opt.rate,poses,cells));
 if(sim.opt.fine())assert(sim.lattice.debris.sample(t,sim.opt.rate));
}
static void save(const char* dest){
 assert(writer.start(sim));
 while(writer.index<writer.total){
  double time=writer.time();
  load(time);
  assert(writer.append(sim,poses,cells));
 }
 assert(!writer.out.out.f);
 FILE* f=fopen(writer.out.name,"rb");assert(f);
 byte header[16];assert(fread(header,1,16,f)==16&&!memcmp(header,"Ogawa\xff\0\1",8));
 u64 root;memcpy(&root,header+8,8);
 assert(root>16&&root+56==writer.out.offset);
 assert(!fseek(f,long(root),SEEK_SET));u64 items=0;
 assert(fread(&items,8,1,f)==1&&items==6);
 fclose(f);remove(dest);assert(!rename(writer.out.name,dest));
}
static void rigid(){
 sim.opt.defaults();sim.opt.duration=1;sim.opt.rate=2;
 sim.scene.make(3);sim.scene.dims.edge=2*blockSide;
 sim.scene.add(0,0,0);sim.n=sim.scene.n;
 assert(sim.cache.init(sim.opt,sim.n,nullptr));
 assert(!writer.start(sim));
 for(int i=0;i<3;i++){
  Pose p={{float(i+1),2,3},i==1?Q{0,.70710678f,0,.70710678f}:Q{0,0,0,1}};
  assert(sim.cache.put(&p,{}));
 }
 // Never overwrite another export or remove it on cancellation.
 FILE* kept=fopen("SimBox-Replay-001.abc","wb");assert(kept);
 fputs("prior",kept);fclose(kept);
 assert(writer.start(sim)&&!strcmp(writer.out.name,"SimBox-Replay-002.abc"));
 load(0);assert(writer.append(sim,poses,cells));writer.cancel();
 assert(!fopen("SimBox-Replay-002.abc","rb"));
 kept=fopen("SimBox-Replay-001.abc","rb");assert(kept&&fgetc(kept)=='p');
 fclose(kept);remove("SimBox-Replay-001.abc");
 save("rigid.abc");assert(writer.total==3);
 sim.scene.form[0]=CUBOID;sim.scene.span[0]={2.25f,.25f,.6f};
 save("cuboid.abc");assert(writer.total==3);
 sim.scene.member[0]={TUBE,3,2,.04f};
 save("tube.abc");assert(writer.total==3);
 sim.stop();
}
static void broken(bool fine){
 sim.opt.defaults();sim.opt.duration=1;sim.opt.rate=2;sim.opt.disk=true;
 sim.opt.nodes=true;sim.opt.detail.depth=fine?1:0;sim.opt.detail.scan=0;
 sim.scene.make(3);sim.scene.add(0,0,0);sim.n=sim.scene.n;
 auto& d=sim.lattice.debris;d.init(sim.scene,sim.opt,false);
 assert(sim.cache.init(sim.opt,sim.n,nullptr));
 NodeShape shape={};Pose pose={{1,2,3},{0,0,0,1}};
 for(int j=0;j<8;j++)shape.p[j]=pose.p+NodeShape::corner(j);
 shape.p[7].y+=.12f;
 assert(sim.cache.put(&pose,{},&shape));
 shape.broken=NodeShape::rubble;
 sim.cache.release[0]={.25,shape};
 assert(sim.cache.put(&pose,{},&shape)&&sim.cache.put(&pose,{},&shape));
 if(fine){
  // A fragment born at 0.25 s splits AGAIN before the 0.5 s sample.
  assert(d.track.write(0));int hz=sim.opt.clockHz();assert(hz%8==0);
  d.used=3;
  for(int j=0;j<3;j++){
   auto& f=d.parts[j];f={};f.half={.12f,.09f,.07f};f.owner=0;
   f.pose={{float(2+j),2,3},{0,0,0,1}};
   f.beginLife(j?3*hz/8:hz/4);
  }
  d.parts[0].pose.p.x=2.5f;d.parts[0].retireAt(3*hz/8);
  assert(d.save());
  d.parts[1].pose.p.x=5;d.parts[1].pose.q={0,0,1,0};
  assert(d.save());
 }
 save(fine?"shards.abc":"coarse.abc");
 assert(writer.total==(fine?7:5));
 load(.5);assert(cells[0].broken&NodeShape::rubble);
 if(fine)assert(d.track.visible==2&&d.track.view[0].id==1);
 sim.stop();
}
static void multiple(){
 sim.opt.defaults();sim.opt.duration=1;sim.opt.rate=1;sim.scene.make(3);
 for(int j=0;j<=abc::batch;j++){
  sim.scene.add(0,0,0);
  poses[j]={{float(j),1,0},{0,0,0,1}};
 }
 sim.n=sim.scene.n;assert(sim.cache.init(sim.opt,sim.n,nullptr));
 assert(sim.cache.put(poses,{}));
 poses[abc::batch].p.y+=1;assert(sim.cache.put(poses,{}));
 save("groups.abc");assert(writer.groups==2);
 sim.stop();
}
int main(){
 rigid();broken(true);broken(false);multiple();
 puts("Alembic: rigid motion, metric scale, disk, subframe replacement, coarse pieces, two batches and cancellation PASS");
}
