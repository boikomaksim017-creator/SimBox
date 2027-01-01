#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/world_segments.hpp"
#include <cassert>

static Scene s;
static MemberMesh mesh;

static int put(int kind,int axis,V span,V center){
 Paint p=palette[kind>=I_BEAM?3:2].paint;
 p.form=CUBOID;p.span=span;p.kg=273.5f;
 p.member.kind=kind;
 if(kind){
  p.member.align(axis);
  p.member.u=-p.member.u;
  if(p.member.profile())p.member.wall=.019f;
 }
 p.shift={.173f,.257f,-.187f};
 int i=s.n++;
 s.set(i,p);s.home[i]=center-solidCenter({},p);
 return i;
}

static void inertia(Paint p,V& diag,V& off){
 if(p.member.profile()){p.profile().tensor(diag,off);return;}
 V a=p.span;
 diag=V{a.y*a.y+a.z*a.z,a.x*a.x+a.z*a.z,a.x*a.x+a.y*a.y}*(1.f/12);
 off={};
}
static void checkMember(int kind,int axis,float edge){
 s.make(3);s.dims.edge=edge;
 // Rotate the long axis (or plate normal) and reverse one section axis.
 Member member={};member.align(axis);
 V span=directionOf(axis)*(kind==SLAB?.14f:3.6f)
       +directionOf(member.u)*(kind==SLAB?3.f:.28f)
       +directionOf(member.v)*(kind==SLAB?3.6f:.36f);
 V center={-8.6f,6.12f,12.7f};
 put(kind,axis,span,center);
 s.recipes.count=1;s.recipe[0]=1;
 s.recipes.items[0]={"Test",s.surface[0],735.f,0x806443};
 Paint p=s.paint(0);
 int n=kind==SLAB?20:6;
 assert(mesh.estimate(s)==n&&mesh.expand(s));
 assert(mesh.originalN==1&&!mesh.firstJoint&&s.n==n&&s.dims.edge==edge);
 assert(s.recipes.valid()&&s.recipes.has(1)&&s.referenceDensity(n-1)==735.f);
 assert(s.jointCount==(kind==SLAB?31:5));
 V first={},diag={},off={};float kg=0,volume=0;
 for(int i=0;i<n;i++){
  Paint child=s.paint(i);
  assert(mesh.source[i]==0&&child.validSpan()&&p.member==child.member);
  assert(child.recipe==p.recipe&&child.surface.kind==p.surface.kind&&child.surface.hardness==p.surface.hardness);
  if(kind==SLAB)assert(component(child.span,axis)==.14f);
  else{
   assert(component(child.span,member.u)==.28f&&component(child.span,member.v)==.36f);
   assert(child.profile().count==p.profile().count);
  }
  V d=s.center(i)-center,a,b;
  inertia(child,a,b);
  float w=child.kg/p.kg;
  first+=d*w;
  diag+=(a+V{d.y*d.y+d.z*d.z,d.x*d.x+d.z*d.z,d.x*d.x+d.y*d.y})*w;
  off+=(b-V{d.x*d.y,d.x*d.z,d.y*d.z})*w;
  volume+=paintVolume(child,edge);kg+=child.kg;
  for(int j=0;j<i;j++)assert(!solidsOverlap(s,i,j));
 }
 V a,b;inertia(p,a,b);
 assert(ab(kg-p.kg)<.0002f&&ab(volume/paintVolume(p,edge)-1)<.00001f);
 assert(len(first)<.00001f&&len(diag-a)<.00001f&&len(off-b)<.00001f);
 int links[4]={};
 for(int k=0;k<s.jointCount;k++){
  auto j=s.joints[k];V point;
  assert(jointContact(s,j.a,j.b,point));
  int along=mesh.axis[k];assert(along>=1&&along<=3);
  assert(len(s.center(j.b)-s.center(j.a)-directionOf(along)*component(s.span[j.a],along))<.00001f);
  ++links[along];
 }
 if(kind==SLAB)assert(!links[axis]&&links[member.u]==15&&links[member.v]==16);
 else assert(links[axis]==5);
}

static void welds(){
 s.make(3);
 int beam=put(BEAM,1,{6,.3f,.4f},{0,1.85f,0});
 int slab=put(SLAB,2,{3,.2f,3},{1,2.1f,0});
 int pillar=put(COLUMN,2,{.2f,3,.2f},{2.32f,3.7f,-1.34f});
 int wood=put(PLAIN,0,{.4f,.12f,.4f},{0,2.26f,1});
 int cube=s.n;s.add(0,0,0);
 s.home[cube]={-2.6f,2+blockSide/2,0};
 Paint plank=s.paint(wood),block=s.paint(cube);V pos=s.home[wood];
 s.events[0]={{.1f,.2f,.3f},{},45,3,.5f};s.count=1;
 s.joints[0]={cube,beam,11};
 s.joints[1]={beam,slab,12};
 s.joints[2]={slab,pillar,13};
 s.joints[3]={wood,slab,14};
 s.jointCount=4;
 V at[4];
 for(int k=0;k<4;k++)assert(jointContact(s,s.joints[k].a,s.joints[k].b,at[k]));
 // Bad last endpoint must leave previously remapped links and all solids intact.
 s.joints[3].a=cube;
 assert(!mesh.expand(s)&&s.n==5&&s.jointCount==4&&s.joints[2].a==slab&&s.joints[2].b==pillar);
 s.joints[3].a=wood;
 assert(mesh.expand(s)&&mesh.originalN==5&&mesh.firstJoint==4);
 assert(s.n==33&&s.jointCount==41&&s.events[0].power==45&&s.count==1);
 assert(samePaint(plank,s.paint(wood))&&samePaint(block,s.paint(cube))&&len(s.home[wood]-pos)==0);
 for(int k=0;k<4;k++){
  Connection j=s.joints[k];V c;
  assert(mesh.axis[k]==0&&j.limit==11+k&&jointContact(s,j.a,j.b,c));
  assert(len(c-at[k])<.3f);
 }
 assert(s.joints[0].a==cube&&s.joints[0].b==beam);
 assert(mesh.source[s.joints[2].a]==slab&&s.joints[2].a!=slab&&s.joints[2].b==pillar);
 assert(s.joints[3].a==wood&&mesh.source[s.joints[3].b]==slab);
}

static void tube(){
 s.make(3);
 put(TUBE,1,{3.6f,.6f,.6f},{0,2,0});
 put(PLAIN,0,{.2f,.12f,.12f},{1.9f,2,0});
 s.joints[0]={1,0,25};s.jointCount=1;
 assert(!mesh.expand(s)); // the opening has no material
 s.home[1].y+=.27f;
 assert(mesh.expand(s)&&s.joints[0].a==1&&s.joints[0].b==6);
 V at;
 assert(jointContact(s,1,6,at)&&at.y>2.28f);
}

static void limits(){
 s.make(3);
 put(BEAM,1,{.02f,.1f,.1f},{0,1,0});
 put(SLAB,2,{.01f,.14f,.011f},{1,1,0});
 put(BEAM,1,{1.2f,.12f,.12f},{3,1,0});
 assert(mesh.estimate(s)==6&&mesh.expand(s)&&s.n==6&&s.jointCount==3);
 for(int i=0;i<s.n;i++)assert(s.paint(i).validSpan());
 s.make(3);
 put(SLAB,2,{8,.2f,8},{0,1,0});
 Paint slab=s.paint(0);
 s.jointCount=MAX_CONNECTIONS-59;
 assert(mesh.estimate(s)==-1&&!mesh.expand(s)&&s.n==1&&s.jointCount==MAX_CONNECTIONS-59);
 assert(samePaint(s.paint(0),slab));
 s.jointCount=0;
 s.n=MAX_N-34;
 for(int i=1;i<s.n;i++)s.set(i,palette[0].paint);
 assert(mesh.estimate(s)==-1&&!mesh.expand(s)&&s.n==MAX_N-34&&samePaint(s.paint(0),slab));
 --s.n;
 assert(mesh.estimate(s)==MAX_N&&mesh.expand(s)&&s.n==MAX_N&&s.jointCount==60);
 assert(mesh.source[MAX_N-1]==0);
}

int main(){
 for(int kind=BEAM;kind<=TUBE;kind++)for(int a=1;a<=3;a++){
  checkMember(kind,a,blockSide);checkMember(kind,a,1.23f);
 }
 welds();tube();limits();
}
