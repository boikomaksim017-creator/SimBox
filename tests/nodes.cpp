#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include <cassert>
static Simulation world;
static Scene s;
static Options o;
static NodeShape cells[MAX_N];
static Pose poses[MAX_N];
static void sample(double t){
 assert(world.cache.sample(t,o.rate,poses,cells));
 for(int i=0;i<s.n;i++){
  assert(len(poses[i].p-cells[i].center())<.0001f);
  for(auto p:cells[i].p)assert(std::isfinite(p.x+p.y+p.z)&&p.y>=.003f);
 }
}
static void run(){
 assert(world.begin(s,o));
 while(world.busy)assert(world.step());
 assert(world.cache.frames==o.frames());
}
static void drop(int quality,bool disk){
 o.defaults();o.nodes=true;o.duration=2;o.quality=quality;o.disk=disk;
 s.make(3);for(int i=0;i<8;i++){s.add(i*2-7,8,0);s.set(i,palette[i].paint);}
 assert(o.bytes(8)==(128ull+sizeof(Probe))*8*121);
 run();sample(1.5);
 printf("Node drop quality %d: rubber %.4f, brick %.4f, glass %x, disk %d\n",quality,poses[5].p.y,poses[1].p.y,cells[4].broken,int(disk));
 fflush(stdout);
 assert(poses[5].p.y>poses[1].p.y+1&&cells[4].broken&NodeShape::rubble);
 assert(!cells[5].broken);
 auto saved=cells[5];sample(.125);assert(!cells[4].broken);
 sample(1.5);assert(!memcmp(&saved,&cells[5],sizeof(saved)));
}
int main(){
 world.detect();o.defaults();o.nodes=true;o.gravity=0;o.duration=1;
 // The test injects a velocity directly after initialization, with no reset.
 o.detail.scan=0;
 s.make(3);for(int i=0;i<8;i++){s.add(i*3-10,2,0);s.set(i,palette[i].paint);}
 assert(world.begin(s,o));
 for(int i=0;i<s.n;i++){
  auto& b=world.lattice.state[i];float mass=0;int edge=0,face=0,body=0,k=0;
  for(int x=0;x<8;x++){
   mass+=1/b.inv[x];
   for(int y=x+1;y<8;y++,k++){
    const auto& beam=b.link[k];
    assert(ab(beam.rest-len(NodeShape::corner(x)-NodeShape::corner(y)))<1.e-6f);
    if(beam.rest<.61f)edge++;else if(beam.rest<.9f)face++;else body++;
   }
   b.v[x].x=x&1?10:-10;
  }
  assert(ab(mass-s.kg[i])<.001f&&edge==12&&face==12&&body==4&&k==28);
 }
 assert(world.step());sample(1./60);
 auto& steel=world.lattice.state[3];auto& rubber=world.lattice.state[5];
 printf("Node stretch: steel rest %.6f m, rubber %.6f m, glass damage %x\n",steel.link[0].rest,rubber.link[0].rest,cells[4].broken);fflush(stdout);
 assert(steel.link[0].rest>blockSide&&rubber.link[0].rest==blockSide);
 assert(ab(len(cells[5].p[0]-cells[5].p[1])-blockSide)>.001f);
 assert(cells[4].broken&&!cells[3].broken);
 for(int i=0;i<3;i++)drop(i,i==1);
 // A preloaded corner can tear while the three other paths still carry load.
 o.defaults();o.nodes=true;o.duration=1;o.gravity=0;
 s.make(3);s.add(0,2,0);s.add(1,2,0);assert(world.begin(s,o));
 auto& g=world.structure;auto& seam=world.lattice.seams[0];assert(g.count==1);
 seam.joint[0].damage=1;assert(world.step());assert(!g.broken&&g.joints[0].damage==.25f);
 for(auto& c:seam.joint)c.damage=1;
 assert(world.step()&&g.broken==1&&world.owner[0]!=world.owner[1]);
 s.make(0);s.demo();o.gravity=9.81f;o.threads=2;run();sample(1);
 printf("Node wall: %d nodes, %d internal links, %d / %d ruptured faces\n",s.n*8,s.n*28,g.broken,g.count);
 assert(g.count==1180&&g.broken>0&&g.broken<g.count);
 int lost=g.broken;V p=poses[200].p;
 o.threads=1;run();sample(1);assert(lost==g.broken&&len(p-poses[200].p)<1.e-6f);
 // Compress a complete shared face, leaving its four connections intact.
 s.make(3);s.add(0,2,0);s.add(1,2,0);o.gravity=0;
 assert(world.begin(s,o));auto& lattice=world.lattice;
 for(V& p:lattice.shape[1].p)p.x-=.03f;
 assert(lattice.shape[0].p[1].x>lattice.shape[1].p[0].x);
 for(int i=0;i<2;i++)for(int k=0;k<8;k++)lattice.state[i].old[k]=lattice.shape[i].p[k];
 V center=lattice.shape[0].center()+lattice.shape[1].center();
 lattice.contacts();
 assert(!g.broken&&lattice.shape[0].p[1].x<=lattice.shape[1].p[0].x+.0001f);
 assert(len(lattice.shape[0].center()+lattice.shape[1].center()-center)<.0001f);
 s.make(0);o.duration=60;o.ramMB=16;assert(!world.begin(s,o));
 o.duration=1;o.quality=3;assert(!world.begin(s,o));
 world.stop();
}
