#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>
#include <initializer_list>

static MapEditor m;
static Scene s,loaded;
static MapFile file;
static Options opt;
static Simulation w;
static bool nearValue(float a,float b){return ab(a-b)<.0001f*maxv(1.f,ab(b));}
static bool place(Cell c,int tool=BRUSH){
 m.cancel();m.tool=tool;m.preview(s,c,c);return m.apply(s);
}
int main(){
 m.defaults();opt.defaults();s.make(3);m.reset(s);
 const float h=1.f,b=.6f,t=.05f,l=3.f;
 for(int k=BEAM;k<=TUBE;k++){
  m.chooseMember(s,k);Paint& p=m.brush;
  assert(m.framing()&&p.member.kind==k&&p.member.valid(p.span));
  assert(p.surface.kind==(k==BEAM?2:k<=SLAB?0:3));
  if(k<=SLAB){
   assert(nearValue(p.kg,densities[p.surface.kind]*p.span.x*p.span.y*p.span.z));
   continue;
  }
  m.meters={l,h,b};m.wallMM=t*1000;m.resizeBar(s,true);
  Profile g=p.profile();
  float area=k==TUBE?b*h-(b-2*t)*(h-2*t):
             k==TEE||k==ANGLE?(b+h-t)*t:2*b*t+(h-2*t)*t;
  assert(nearValue(g.volume,l*area)&&nearValue(p.kg,7850*g.volume));
  V first={},diag,off;
  for(int j=0;j<g.count;j++){
   V a=g.boxes[j].half;first+=g.boxes[j].center*(8*a.x*a.y*a.z);
  }
  assert(len(first)<.00001f);
  g.tensor(diag,off);assert(diag.x>0&&diag.y>0&&diag.z>0);
  assert(k==ANGLE?ab(off.z)>.001f:len(off)<.00001f);
  if(k==CHANNEL||k==ANGLE)assert(g.centroid.z<0);
  if(k==TEE)assert(g.centroid.y>0);
  Member old=p.member;float kg=p.kg;
  for(int turn=0;turn<4;turn++){
   float prev=paintVolume(p,s.dims.edge);m.orientMember(1,true);m.resizeBar(s,true,prev);
   assert(nearValue(p.kg,kg)&&p.member.valid(p.span));
  }
  assert(old==p.member&&len(p.span-V{l,h,b})<.00001f);
  m.wallMM=0;m.resizeBar(s,false);assert(p.member.wall==.0005f&&nearValue(p.kg,kg));
  m.wallMM=1000;m.resizeBar(s,false);assert(p.member.wall==p.member.maxWall(p.span));
 }
 m.chooseMember(s,CHANNEL);assert(place({-4,2,0}));
 m.select({-4,2,0},{-4,2,0});assert(m.copy(s)&&m.copied==1);
 m.turns=1;assert(place({6,2,0},STAMP)&&s.n==2);
 Member rotated=s.member[0];rotated.yaw();
 assert(s.member[1]==rotated&&rotated.axis()==3&&nearValue(s.density(1),7850));
 assert(file.encode(s,opt)&&file.data.version==12);
 file.unpack(loaded,opt);assert(loaded.n==s.n);
 for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i)));
 for(Member bad:{Member{CHANNEL,3,2,0},Member{TUBE,1,2,10},Member{ANGLE,1,-1,.01f}}){
  memcpy((byte*)&file.data+file.memberOffset(1),&bad,sizeof(bad));
  file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 }
 s.make(3);m.reset(s);m.chooseMember(s,TUBE);m.brush.member.align(3);
 m.meters={1.2f,1.2f,3.6f};m.wallMM=80;m.resizeBar(s,false);
 m.brush.kg=7850*paintVolume(m.brush,s.dims.edge);
 assert(place({-1,2,-3}));w.detect();opt.duration=1;opt.nodes=false;
 assert(w.begin(s,opt));V c=s.center(0);
 assert(w.sweepBall(c+V{0,0,3},{0,0,-6},.01f,.03f).id==-1);
 assert(w.sweepBall(c+V{.56f,0,3},{0,0,-6},.01f,.03f).id==0);
 Particle cube={};orient(cube,{0,0,0,1});Axis n;float depth;
 assert(!solidContact(w.body,&cube,ax(0,0,0),&n,&depth,0));
 assert(solidContact(w.body,&cube,ax(.3f,0,0),&n,&depth,0));
 // At a parallel beam/column interface neither body should receive
 // an artificial torque about the axis of the smaller support.
 Particle beam={},column={};beam.form=column.form=CUBOID;
 orient(beam,{0,0,0,1});orient(column,{0,0,0,1});
 beam.radii=ax(3.9f,.3f,.26f);column.radii=ax(.25f,1.5f,.25f);
 loadProfile(beam,Profile::build({I_BEAM,3,2,.056f},{7.8f,.6f,.52f}));
 Axis arm,delta=ax(3,1.79f,0);
 assert(memberContact(&beam,&column,delta,&n,&depth,0,&arm));
 assert(nearValue(arm.x,-3)&&nearValue(arm.z,0)&&n.y>.99f);
 assert(memberContact(&column,&beam,mul3(delta,-1),&n,&depth,0,&arm));
 assert(nearValue(arm.x,0)&&nearValue(arm.z,0)&&n.y<-.99f);
 while(w.busy)assert(w.step());
 assert(ab(w.now[0].p.y-.604f)<.01f);w.stop();
 puts("Member sections, inertia, rotation, stamps, SBX12, bore CCD and contacts PASS");
}
