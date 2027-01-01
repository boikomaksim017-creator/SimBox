#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <initializer_list>
#include "../src/world_segments.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static MemberMesh mesh;
static bool near(V a,V b){return len(a-b)<.00003f;}
static int box(V center,V span,int kind=PLAIN,Q q={}){
 int i=s.n++;
 Paint p=palette[2].paint;p.form=CUBOID;p.span=span;p.orientation=q;
 p.member.kind=kind;
 if(kind)p.member.align(kind==SLAB?2:1);
 if(p.member.profile())p.member.wall=.03f;
 s.set(i,p);s.home[i]=center-solidCenter({},p);
 return i;
}
static void cubes(){
 s.make(3);s.add(0,0,0);s.add(1,0,0);
 Connection c={0,1,16,HINGE,2,0,75};JointSite a,b;
 assert(jointSite(s,c,a)&&ab(a.area-blockSide*blockSide)<.00001f);
 assert(near(a.normal,{1,0,0})&&near(a.u,{0,0,1})&&near(a.v,{0,1,0}));
 assert(near(a.point,{.3f,.3f+blockSide*.25f,-blockSide*.5f}));
 c.u=100;assert(jointSite(s,c,b)&&ab(b.point.z-a.point.z-blockSide)<.00001f);
 int pairs=0;m.sweep.pairs(s,[&](int,int){++pairs;return true;});assert(pairs==1);
 s.shift[1].x=.003f;assert(!jointSite(s,c,b));
 s.shift[1]={blockSide-pitch,0,.2f};assert(jointSite(s,c,b));
 assert(ab(b.area-blockSide*(blockSide-.2f))<.00001f);
 s.shift[1].z=blockSide;assert(!jointSite(s,c,b));
 s.shift[1].z=0;c.u=101;assert(!jointSite(s,c,b));
 c.u=50;c.a=1;assert(!jointSite(s,c,b));
}
static void clipped(){
 s.make(3);
 box({0,0,0},{1,.2f,1});
 Q twist=axisTurn({0,1,0},.78539816f);
 box({0,.2f,0},{1,.2f,1},PLAIN,twist);
 Connection c={0,1,10,BOLT,2,100,100};JointSite a;
 assert(jointSite(s,c,a)&&ab(a.area-.8284271f)<.00001f);
 assert(near(a.point,{.3535534f,.1f,.3535534f}));
 assert(near(a.normal,{0,1,0}));
 JointSite inner;Connection other=c;other.u=other.v=99;
 assert(jointSite(s,other,inner)&&len(inner.point-a.point)>.005f);
 Q q=axisTurn(unit(V{1,2,3}),.53f);
 for(int i=0;i<2;i++){
  V p=rotate(q,s.center(i));s.orientation[i]=spin(q,s.rotation(i));
  s.home[i]=p-solidCenter({},s.paint(i));
 }
 JointSite b;assert(jointSite(s,c,b));
 assert(near(rotate(q,a.point),b.point)&&near(rotate(q,a.normal),b.normal));
 s.make(3);box({0,1,0},{1,.5f,.5f},TUBE);box({.6f,1,0},{.2f,.5f,.5f});
 c.u=c.v=50;assert(jointSite(s,c,a));
 assert(ab(a.area-(.25f-.44f*.44f))<.00001f);
 assert(ab(a.point.y-1)>.22f||ab(a.point.z)>.22f);
 assert(jointSite(s,{0,1,100},b)&&near(b.point,{.5f,1,0})); // legacy centroid
 s.span[1]={.2f,.1f,.1f};s.home[1]=V{.6f,1,0}-solidCenter({},s.paint(1));assert(!jointSite(s,c,a));
}
static void subdivision(){
 for(int kind:{MORTAR,GLUE,MONOLITH,BOLT}){
  s.make(3);box({0,1,0},{2.4f,.3f,.3f},BEAM);box({.18f,1.3f,0},{2.4f,.3f,.3f},BEAM);
  Connection c={0,1,120,byte(kind),2,92,37};
  s.joints[s.jointCount++]=c;
  JointSite a;assert(jointSite(s,c,a));
  assert(mesh.expand(s)&&mesh.originalJoints==1&&s.n==8);
  assert(mesh.firstJoint==(kind==BOLT?1:7));
  float total=0,area=0;
  for(int k=0;k<mesh.firstJoint;k++){
   auto child=s.joints[k];JointSite b;assert(mesh.site(s,k,b));
   assert(child.kind==kind&&child.axis==2);
   if(kind==BOLT){
    assert(child.a==mesh.id(0,3)&&child.b==mesh.id(1,3));
    assert(near(b.point,a.point)&&ab(child.limit-120)<.0001f);
   }else{
    assert(ab(child.limit-120*b.area/a.area)<.001f);
    total+=child.limit;area+=b.area;
   }
  }
  if(kind!=BOLT)assert(ab(total-120)<.001f&&ab(area-a.area)<.00001f);
 }
}
static void edit(){
 s.make(3);m.defaults();m.reset(s);m.tool=SELECT;
 m.put(s,{0,0,0},palette[0].paint);m.put(s,{1,0,0},palette[2].paint);
 s.joints[s.jointCount++]={0,1,25,SCREW,1,20,75};
 m.selectAll(s);assert(m.copy(s)&&m.copiedJoints==1);
 m.turns=1;m.tool=STAMP;m.preview(s,{5,0,5},{5,0,5});assert(m.apply(s));
 assert(s.n==4&&s.jointCount==2);
 Connection c=s.joints[1];assert(c.kind==SCREW&&c.axis==3&&c.u==80&&c.v==75&&c.limit==25);
 m.tool=SELECT;m.selectMatching(s,[](int i){return i<2;});
 assert(m.editSelected(s,true)&&s.n==2&&s.jointCount==1);
 c=s.joints[0];assert(c.a==0&&c.b==1&&c.kind==SCREW&&c.u==80&&c.v==75);
 m.selectAll(s);assert(!m.rotateSelection(s)&&s.jointCount==1);
 c=s.joints[0];assert(c.axis==1&&c.u==80&&c.v==75);
 s.shift[0].y+=.6f;pruneJoints(s);assert(!s.jointCount);
}
static void mixedEdit(){
 s.make(3);m.defaults();m.reset(s);m.tool=SELECT;
 m.put(s,{0,0,0},palette[0].paint);m.put(s,{1,0,0},palette[2].paint);
 m.selectAll(s);
 Connection bolt={0,1,25,BOLT,2,50,50},glue={0,1,4,GLUE,2,50,50};
 assert(!m.editFastener(s,bolt,-1)&&!m.editFastener(s,glue,-1));
 assert(!m.editFastener(s,{0,1,15,WELD_SEAM,2,15,85},-1));
 int cursor=m.history.cursor;
 assert(m.editFastener(s,{1,0,8,NAIL,2,50,50},-1)); // duplicate point
 assert(m.editFastener(s,{1,0,7,MORTAR,2,0,0},0));  // second layer
 assert(m.editFastener(s,{0,1,8},1));               // exclusive joint
 assert(s.jointCount==3&&m.history.cursor==cursor);
 assert(!m.editFastener(s,{0,1,50,MONOLITH,2,50,50},1));
 assert(s.joints[0].limit==25&&s.joints[1].kind==MONOLITH&&s.joints[2].limit==15);
 assert(m.copy(s)&&m.copiedJoints==3);
 m.tool=STAMP;m.turns=1;m.preview(s,{5,0,5},{5,0,5});assert(m.apply(s));
 assert(s.jointCount==6&&s.joints[3].kind==BOLT&&s.joints[4].kind==MONOLITH&&
        s.joints[5].kind==WELD_SEAM&&s.joints[5].u==85&&s.joints[5].v==85);
}
int main(){
 cubes();clipped();subdivision();edit();mixedEdit();
 puts("Fasteners: lattice, clipped and hollow patches, edge anchors, distributed seams and edits PASS");
}
