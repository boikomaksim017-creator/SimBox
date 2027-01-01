#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>

static Scene s,loaded;
static MapEditor m;
static Options opt;
static MapFile file;
static bool near(V a,V b){return len(a-b)<.00001f;}
static V pivot(int i){return envelope(s.home[i],s.paint(i)).center;}
static void reset(){
 opt.defaults();s.make(3);m.defaults();m.reset(s);m.history.clear();
 m.tool=SELECT;m.construction=true;m.dirty=false;
}
static void put(V center,V span,int kind=PLAIN,Q q={0,0,0,1}){
 Paint p=palette[0].paint;p.form=CUBOID;p.span=span;p.orientation=storedRotation(q);
 p.member.kind=kind;
 if(kind)p.member.align(kind==SLAB?3:kind==COLUMN?2:1);
 if(p.member.profile())p.member.wall=.025f;
 Cell cell;
 assert(m.freePosition(s,center,p,cell)&&m.colliding(s,cell,p)<0);
 m.append(s,cell,p);s.fromDensity(s.n-1);
}
static void pick(int id,bool shift=false){
 m.beginScreen(s,shift);m.screenClick(s,id);m.dragging=false;
}
static void panels(float gap){
 // Two wall panels between posts on the ground. Crossing a footprint
 // boundary (3.000 m = 5 cells) must not move either outside edge.
 reset();
 float y=m.floorPlane+1.2f;
 put({-1.5f,y,0},{3,2.4f,.18f},SLAB);
 put({1.5f+gap,y,0},{3,2.4f,.18f},SLAB);
 put({-3.15f,y,0},{.3f,2.4f,.3f},COLUMN);
 put({3.15f+gap,y,0},{.3f,2.4f,.3f},COLUMN);
 s.name[0]={"Левая плита"};s.name[1]={"Правая плита"};
 s.name[2]={"Левая стойка"};s.name[3]={"Правая стойка"};
 s.joints[s.jointCount++]={0,2,25,BOLT,2,20,75};
 s.joints[s.jointCount++]={1,3,40,MORTAR,2,50,50};
}
static void example(){
 panels(.0027f);
 V hit;
 assert(!jointContact(s,0,1,hit)&&jointContact(s,0,2,hit)&&jointContact(s,1,3,hit));
 assert(file.encode(s,opt)&&file.data.version==18);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Gap.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
}
static void wall(int first,float gap){
 panels(gap);
 int second=1-first;float sign=first?-1.f:1.f;
 s.kg[first]=371.f; // Hand-entered mass, unrelated to palette density.
 float density=s.density(first);
 V fixed=pivot(first)-V{sign*1.5f,0,0},target=pivot(second);
 Paint old=s.paint(first),other=s.paint(second);
 JointSite a,b;assert(jointSite(s,s.joints[0],a)&&jointSite(s,s.joints[1],b));
 pick(first);pick(second,true);
 auto plan=m.extendPreview(s);
 assert(!plan.error&&plan.first==first&&plan.second==second&&ab(plan.gap-gap)<.000005f);
 assert(!m.history.cursor&&!m.dirty&&samePaint(old,s.paint(first))&&samePaint(other,s.paint(second)));
 assert(!m.extendToFace(s)&&m.history.cursor==1&&m.dirty);
 assert(near(s.span[first],{3+gap,2.4f,.18f}));
 assert(near(pivot(first)-V{sign*s.span[first].x*.5f,0,0},fixed));
 assert(near(pivot(first)+V{sign*s.span[first].x*.5f,0,0},target-V{sign*1.5f,0,0}));
 assert(samePaint(other,s.paint(second))&&near(target,pivot(second))&&!solidsOverlap(s,first,second));
 assert(ab(s.density(first)-density)<.001f&&ab(s.kg[first]-old.kg*(1+gap/3))<.001f);
 assert(s.jointCount==2&&s.joints[0].kind==BOLT&&s.joints[1].kind==MORTAR);
 JointSite site;assert(jointSite(s,s.joints[0],site)&&near(site.point,a.point));
 assert(jointSite(s,s.joints[1],site)&&near(site.point,b.point));
 assert(m.extendToFace(s)&&m.history.cursor==1); // No repeat growth once flush.
 assert(m.undo(s,false,opt)&&samePaint(old,s.paint(first))&&samePaint(other,s.paint(second)));
 assert(m.selectionCount(s)==2&&m.reference==second+1);
 assert(m.undo(s,true,opt)&&near(s.span[first],{3+gap,2.4f,.18f}));
 assert(!m.editFastener(s,{first,second,50,GLUE,2,50,50},-1));
 file.quick(91);assert(!file.exists()&&file.encode(s,opt)&&file.write()&&file.read());
 assert(!remove("SimBox-Map-91.sbx"));file.unpack(loaded,opt);
 assert(loaded.jointCount==3&&loaded.joints[2].kind==GLUE&&jointSite(loaded,loaded.joints[2],site));
 assert(samePaint(loaded.paint(first),s.paint(first))&&near(loaded.center(second),target));
}
static void inclined(){
 // The target overlaps only part of the end face. Test all six local
 // directions and a non-default metric scale, with no lateral snapping.
 Q q=axisTurn(unit(V{1,2,-3}),.53f);
 for(int axis=-3;axis<=3;axis++)if(axis){
  reset();s.dims.edge=1;
  V start={1,5,0},span={1.2f,.6f,.4f};
  V n=rotate(q,directionOf(axis)),side=rotate(q,directionOf(axisIndex(axis)%3+1));
  float gap=.0027f/s.dims.unit();
  put(start,span,PLAIN,q);
  V target=start+n*(component(span,axis)+gap)+side*.12f;
  put(target,span,PLAIN,q);
  pick(0);pick(1,true);
  auto plan=m.extendPreview(s);
  assert(!plan.error&&ab(plan.gap-gap)<.000005f&&!m.extendToFace(s));
  assert(near(s.span[0],span+directionOf(axisIndex(axis))*gap));
  assert(near(pivot(0),start+n*(.5f*gap))&&near(pivot(1),target));
  assert(near(rotate(s.rotation(0),directionOf(axis)),n));
  V p;assert(jointContact(s,0,1,p)&&!solidsOverlap(s,0,1));
 }
}
static void profiles(){
 reset();
 put({0,2,0},{1.2f,.4f,.3f},CHANNEL);
 put({.76f,2,0},{.3f,.6f,.4f},COLUMN);
 pick(0);pick(1,true);
 assert(!m.extendToFace(s)&&near(s.span[0],{1.21f,.4f,.3f}));
 assert(near(pivot(0),{.005f,2,0})&&s.member[0].wall==.025f);
 V p;assert(jointContact(s,0,1,p));
 // Nothing to glue to inside a tube's bore.
 reset();put({0,2,0},{1,.5f,.5f},TUBE);put({.61f,2,0},{.2f,.1f,.1f});
 pick(0);pick(1,true);
 assert(m.extendToFace(s)&&!m.history.cursor&&!m.dirty);
}
static void rejected(){
 // No inferred order for a marquee or a group selection.
 panels(.0027f);
 m.beginScreen(s,false);m.screenDrag(s,[](int i){return i<2;});m.dragging=false;
 assert(m.selectionCount(s)==2&&m.extendToFace(s)&&!m.history.cursor&&!m.dirty);
 // A rotated local Y dimension can hit the size limit inside the map.
 reset();
 Q q=axisTurn({0,0,1},-1.57079633f);
 put({0,2,0},{.4f,64*pitch,.4f},COLUMN,q);
 put({32*pitch+.2f,2,0},{.2f,.4f,.4f});
 pick(0);pick(1,true);
 Paint limit=s.paint(0),end=s.paint(1);
 assert(m.extendToFace(s)&&samePaint(limit,s.paint(0))&&samePaint(end,s.paint(1)));
 assert(near(pivot(0),{0,2,0})&&near(pivot(1),{32*pitch+.2f,2,0})&&!m.history.cursor&&!m.dirty);
 // No rotation or translation to compensate for an angled end face.
 reset();put({0,2,0},{1,.4f,.4f});put({1.12f,2,0},{1,.4f,.4f},BEAM,axisTurn({0,0,1},.2f));
 pick(0);pick(1,true);
 Paint flat=s.paint(0),skew=s.paint(1);
 assert(m.extendToFace(s)&&samePaint(flat,s.paint(0))&&samePaint(skew,s.paint(1)));
 assert(near(pivot(0),{0,2,0})&&near(pivot(1),{1.12f,2,0})&&!m.history.cursor&&!m.dirty);
 reset();put({0,2,0},{1,.4f,.4f},BEAM);put({1.08f,2,0},{1,.4f,.4f},BEAM);
 put({.54f,2,0},{.03f,.12f,.1f});
 Paint a=s.paint(0),b=s.paint(1),c=s.paint(2);
 pick(0);assert(m.extendToFace(s));
 pick(1,true);assert(m.extendToFace(s)); // A third part blocks this extension.
 pick(2,true);assert(m.extendToFace(s));
 assert(!m.history.cursor&&!m.dirty&&samePaint(s.paint(0),a)&&samePaint(s.paint(1),b)&&samePaint(s.paint(2),c));
 reset();put({0,2,0},{1,.5f,.5f});put({1.01f,2.5f,0},{1,.5f,.5f});
 pick(0);pick(1,true);
 assert(m.extendToFace(s)&&!m.history.cursor&&!m.dirty); // Edge contact only.
}
int main(){
 example();wall(0,.0027f);wall(1,.0027f);wall(0,.00025f);wall(1,.00025f);
 inclined();profiles();rejected();
 puts("Extend: ordered picks, sub-mm gaps, tilted stock, profiles, fixed ends, mass, glue, reload and rollback PASS");
}
