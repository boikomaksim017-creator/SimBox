#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>

static Scene s,loaded;
static MapEditor m;
static MapFile file;
static Options options;
static Paint bar(V span,V shift={}){
 Paint p=palette[2].paint;p.form=CUBOID;p.span=span;p.shift=shift;return p;
}
static bool near(V a,V b){return len(a-b)<.00001f;}
static void reset(int phase=0){
 s.make(3);s.phase=phase;m.reset(s);m.history.clear();m.dirty=false;m.tool=SELECT;
}
static void turn(){
 assert(!m.rotateSelection(s));
 for(int i=0;i<s.n;i++)assert(m.ownerAt(gridCell(s.home[i],s.phase))==i);
}
int main(){
 m.defaults();options.defaults();
 for(int phase=0;phase<4;phase++){
  reset(phase);
  assert(m.rotateSelection(s)&&!m.dirty);
  for(int z=3;z<5;z++)for(int x=5;x<7;x++)m.append(s,{x,1,z},palette[0].paint);
  m.select({5,1,3},{6,1,4});
  turn();
  assert(m.at({6,1,3})==0&&m.at({6,1,4})==1&&m.at({5,1,3})==2&&m.at({5,1,4})==3);
  assert(!s.freeForms()&&m.selectionCount(s)==4&&m.history.cursor==1);
  options.nodes=true;assert(file.encode(s,options));options.nodes=false;
  turn();turn();turn();
  assert(m.at({5,1,3})==0&&!s.freeForms());
 }

 // Half-cell pivot in one direction. The exact centre is preserved and
 // after the next turn the two cubes are back on the lattice.
 reset();m.append(s,{0,0,0},palette[0].paint);m.append(s,{1,0,0},palette[0].paint);
 m.selectAll(s);turn();
 assert(s.shifted(0)&&s.shifted(1)&&near(s.center(1)-s.center(0),{0,0,pitch}));
 assert(near((s.center(0)+s.center(1))*.5f,{pitch*.5f,pitch*.5f,0}));
 turn();assert(!s.freeForms()&&m.at({1,0,0})==0);

 // The physical pivot is the middle of the envelope, not the centre
 // of mass or the midpoint of the rounded storage reservations.
 reset();Paint angle=bar({1.8f,.42f,.34f},{.071f,.043f,-.127f});
 angle.member={ANGLE,3,2,.03f};
 m.append(s,{0,1,0},angle);s.name[0]={"Уголок"};
 V pivot=envelope(s.home[0],angle).center,com=s.center(0);
 m.selectAll(s);turn();
 assert(s.member[0].u==-1&&s.member[0].v==2&&s.member[0].axis()==3);
 assert(near(envelope(s.home[0],s.paint(0)).center,pivot));
 assert(near(s.center(0),{pivot.x-(com.z-pivot.z),com.y,pivot.z+com.x-pivot.x}));
 assert(file.encode(s,options)&&file.data.version==15);
 file.unpack(loaded,options);assert(near(loaded.center(0),s.center(0))&&loaded.name[0].length()==12);
 turn();turn();turn();assert(near(s.center(0),com));

 // Two very thin parts compete for the same post-rotation anchor. Their
 // faces must remain touching regardless of the free address chosen.
 reset();Paint plate=bar({1.8f,.07f,.4f});
 m.append(s,{-1,0,0},plate);
 plate.shift.y=.07f-pitch;m.append(s,{-1,1,0},plate);
 m.selectAll(s);assert(m.connectSelected(s)==1);
 turn();assert(s.jointCount==1&&near(s.center(1)-s.center(0),{0,.07f,0}));
 assert(file.encode(s,options));

 // Internal contacts survive. The third, unselected neighbour loses
 // contact when the pair turns away from it.
 reset();Paint beam=bar({pitch,.23f,.27f});
 m.append(s,{-1,0,0},beam);m.append(s,{1,0,0},beam);m.append(s,{0,0,0},beam);
 m.selectAll(s);assert(m.connectSelected(s)==2);
 m.selectMatching(s,[](int i){return i!=1;});m.reference=3;
 turn();assert(m.reference==3&&m.selected(s,0)&&!m.selected(s,1)&&m.selected(s,2));
 assert(s.jointCount==1&&s.joints[0].a==0&&s.joints[0].b==2);
 assert(file.encode(s,options));
 assert(m.undo(s,false,options)&&s.jointCount==2&&m.at({-1,0,0})==0);
 assert(m.reference==3&&m.selectionCount(s)==2&&m.selected(s,0)&&m.selected(s,2));
 assert(m.undo(s,true,options)&&s.jointCount==1);
 assert(m.reference==3&&m.selectionCount(s)==2&&m.selected(s,0)&&m.selected(s,2));

 // A collision or a map edge cannot change the scene, selection or history.
 reset();m.append(s,{-1,0,0},bar({1.8f,.2f,.2f}));
 m.append(s,{0,0,1},palette[1].paint);
 m.selectMatching(s,[](int i){return i==0;});
 assert(m.rotateSelection(s)&&m.obstruction==1&&m.blocked);
 assert(!m.history.cursor&&!m.dirty&&m.selected(s,0)&&s.span[0].x==1.8f&&m.at({-1,0,0})==0);
 reset();m.append(s,{-1,0,39},bar({1.8f,.2f,.2f}));m.selectAll(s);
 assert(m.rotateSelection(s)&&!m.history.cursor&&!m.dirty&&s.span[0].x==1.8f);
 reset();Paint desk=palette[2].paint;desk.part=DESK;
 Paint prism=palette[0].paint;prism.form=PRISM;
 m.append(s,{0,0,0},desk);m.append(s,{2,0,0},prism);m.selectAll(s);turn();
 assert(s.form[1]==PRISM_X&&s.part[0]==rotatedPart(DESK,1));
 puts("Selection yaw, grid swaps, profile centroid, connections, collision rollback and SBX15 PASS");
}
