#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options options;
static V contact;

static void place(Cell c,Paint p){
 m.tool=BRUSH;m.brush=p;
 m.preview(s,c,c);assert(!m.blocked&&!m.overflow&&m.apply(s));m.cancel();
}
static void attach(int id,Cell c,int axis,int side,V point){
 Paint ink=m.brush;int n=s.n;
 assert(m.snapToFace(s,id,axis,side,point,c,ink));
 place(c,ink);
 assert(jointContact(s,id,n,contact)&&!solidsOverlap(s,id,n));
}
static void build(float edge){
 s.make(3);s.dims.edge=edge;m.reset(s);
 m.chooseMember(s,SLAB);
 place({-3,0,-2},m.brush);
 auto top=envelope(s.home[0],s.paint(0));
 V corner=top.center+top.half;
 m.chooseMember(s,COLUMN);
 attach(0,{0,1,0},1,1,corner);
 auto ref=envelope(s.home[1],s.paint(1));
 assert(ab(ref.center.y-ref.half.y-corner.y)<1.e-5f);
 assert(ab(ref.center.x+ref.half.x-corner.x)<1.e-5f);
 assert(ab(ref.center.z+ref.half.z-corner.z)<1.e-5f);
 m.chooseMember(s,I_BEAM);
 attach(1,{0,8,0},1,1,ref.center+V{0,ref.half.y,0});
 assert(ab(s.center(2).x-ref.center.x)<1.e-5f);
 m.selectAll(s);m.limitKN=100;
 assert(m.connectSelected(s)==2&&s.jointCount==2);
 int undo=m.history.cursor;
 assert(m.connectSelected(s)==2&&m.history.cursor==undo);
 m.limitKN=42;
 assert(m.connectSelected(s)==2&&s.jointCount==2&&s.joints[0].limit==42);
 assert(m.undo(s,false,options)&&s.joints[1].limit==100);
 m.selectMatching(s,[](int i){return i<=1;});
 assert(m.connectSelected(s,true)==1&&s.jointCount==1&&s.joints[0].a==1);
 assert(m.undo(s,false,options)&&s.jointCount==2);
 m.selectMatching(s,[](int i){return i>0;});
 assert(!m.fineMove(s,{0,-.01f,0})&&s.jointCount==2);
 assert(m.fineMove(s,{0,.01f,0})&&s.jointCount==1);
}
int main(){
 options.defaults();m.defaults();
 build(blockSide);build(1);
 s.make(3);m.reset(s);
 m.chooseMember(s,SLAB);place({-3,0,-2},m.brush);
 m.chooseMember(s,COLUMN);place({-1,1,0},m.brush);
 m.selectAll(s);
 assert(!jointContact(s,0,1,contact)&&m.connectSelected(s)==0);
 assert(m.closeGap(s)&&jointContact(s,0,1,contact));
 assert(m.connectSelected(s)==1);
 assert(!m.closeGap(s));
 // Two thin panels meet at the edge of a slab. Their logical cells
 // reserve substantially more space than the real wall thickness.
 s.make(3);m.reset(s);
 m.chooseMember(s,SLAB);place({-3,0,-2},m.brush);
 auto floor=envelope(s.home[0],s.paint(0));
 m.orientMember(1,false);m.resizeBar(s,true);
 m.meters={.18f,2.4f,2.4f};m.resizeBar(s,true);
 attach(0,{-4,0,0},0,-1,floor.center-floor.half);
 m.chooseMember(s,SLAB);m.orientMember(3,false);
 m.meters={3.6f,2.4f,.18f};m.resizeBar(s,true);
 attach(0,{0,0,-3},2,-1,floor.center-floor.half);
 m.selectAll(s);assert(m.connectSelected(s)==2);
 assert(!jointContact(s,1,2,contact));
 // A tube opening has no face at its centre.
 s.make(3);m.reset(s);
 m.chooseMember(s,TUBE);place({0,0,0},m.brush);
 m.chooseMember(s,BEAM);m.meters={.4f,.05f,.05f};m.resizeBar(s,true);
 Cell c={-1,0,0};Paint ink=m.brush;
 assert(!m.snapToFace(s,0,0,-1,{-.3f,.304f,0},c,ink));
 puts("Face alignment, profile openings, precise nudges, joint editing and undo PASS");
}
