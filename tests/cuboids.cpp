#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static MapEditor m;
static Scene s,loaded;
static MapFile file;
static Options opt;
static Simulation w;
static bool closeTo(float x,float y){return ab(x-y)<.0001f*maxv(1.f,ab(y));}
static bool place(Cell c,int tool=BRUSH){
 m.cancel();m.tool=tool;m.preview(s,c,c);return m.apply(s);
}
static Paint bar(V span,int material=3){
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span;
 p.kg=paintVolume(p,s.dims.edge)*densities[material];return p;
}

int main(){
 m.defaults();opt.defaults();s.make(3);m.reset(s);
 s.dims.edge=blockSide*.5f;
 m.brush=bar({4.37f,.37f,.82f});
 assert(place({-4,2,0})&&s.n==1&&m.at({3,2,1})==0);
 assert(closeTo(s.density(0),7850)&&closeTo(s.kg[0],7850*4.37f*.37f*.82f/8));
 m.meters={1.31f,.22f,.33f};m.resizeBar(s,true);
 assert(closeTo(m.brush.kg,7850*1.31f*.22f*.33f));
 float fixed=m.brush.kg;m.meters.y=.54f;m.resizeBar(s,false);assert(m.brush.kg==fixed);
 m.brush=palette[0].paint;
 assert(!place({3,2,1})&&s.n==1);
 assert(place({4,2,0})&&s.n==2);
 m.brush=bar({6,.2f,.4f});
 assert(!place({-4,2,0})&&s.n==2);
 m.replace=true;
 assert(!place({-4,2,0})&&m.blocked&&s.n==2);
 m.replace=false;
 assert(!place({33,2,0})&&m.overflow&&s.n==2);
 assert(!place({-13,2,0})&&m.blocked&&s.n==2);
 m.select({3,2,1},{3,2,1});assert(m.selectionCount(s)==1);
 assert(!m.translate(s,{1,0,0})&&m.copy(s)&&m.copied==1);
 m.turns=1;assert(place({10,2,0},STAMP)&&s.n==3);
 assert(closeTo(s.span[2].x,.82f)&&closeTo(s.span[2].z,4.37f));
 assert(m.translate(s,{-1,0,0})&&m.at({-5,2,0})>=0&&m.at({3,2,0})<0);
 assert(!place({2,2,1},ERASE)&&s.n==3);
 bool byDensity=true;
 m.switchWorkspace(s,true,byDensity);
 assert(place({2,2,1},ERASE)&&s.n==2&&m.at({-5,2,0})<0);
 assert(m.undo(s,false,opt)&&s.n==3&&m.at({-5,2,0})==m.at({2,2,1}));
 m.brush=palette[2].paint;m.brush.kg=650*volume(BLOCK,s.dims.edge);
 assert(place({2,2,1},COAT));
 int id=m.at({-5,2,0});
 assert(id>=0&&s.form[id]==CUBOID&&closeTo(s.density(id),650));
 file.quick(98);
 assert(file.encode(s,opt)&&file.data.version==11&&file.write()&&file.read());
 file.unpack(loaded,opt);assert(loaded.n==s.n);
 for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i))&&len(s.center(i)-loaded.center(i))<.0001f);
 assert(!file.verify(file.size()-1));
 V bad={-1,2,3};memcpy((byte*)&file.data+file.spanOffset(id),&bad,sizeof(bad));
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.read());file.data.blocks[m.at({4,2,0})].cell={2,2,1};
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(!remove("SimBox-Map-98.sbx"));

 // A long falling bar is caught by two supports far outside the original
 // one-cell broad phase. A hit near the end must miss just above the top.
 s.make(3);m.reset(s);m.brush=palette[0].paint;
 assert(place({-5,0,0})&&place({5,0,0}));
 m.brush=bar({6.59f,.24f,.41f},2);assert(place({-5,3,0}));
 w.detect();opt.duration=2;opt.nodes=true;assert(!w.begin(s,opt));opt.nodes=false;
 assert(w.begin(s,opt));assert(w.n==3&&!w.body[2].pinned&&w.structure.count==0);
 V p=s.center(2);
 assert(w.sweepBall(p+V{3,.08f,2},{0,0,-4},.01f,.025f).id==2);
 assert(w.sweepBall(p+V{3,.16f,2},{0,0,-4},.01f,.025f).id<0);
 Particle b=w.body[2];b.omega=ax(1,0,0);
 assert(closeTo(inverseTurn(&b,b.omega).x,12.f/(.24f*.24f+.41f*.41f)));
 assert(closeTo(ProbeTrack::rigidEnergy(b),.5f*b.kg*(.24f*.24f+.41f*.41f)/12.f));
 assert(closeTo(ProbeTrack::area(s,2),6.59f*.41f));
 orient(b,{0,.70710678f,0,.70710678f});
 assert(closeTo(reach(&b,ax(0,0,1)),6.59f*.5f));
 Axis normal;float depth;
 assert(solidContact(&b,w.body,ax(0,.39f,3),&normal,&depth,0)&&normal.y>.99f);
 assert(!solidContact(&b,w.body,ax(.6f,0,3),&normal,&depth,0));
 while(w.busy)assert(w.step());
 assert(ab(w.now[2].p.y-(.596f+.12f))<.02f);
 w.stop();
 puts("Cuboid sizes, occupancy, mixed map, inertia, CCD and two supports PASS");
}
