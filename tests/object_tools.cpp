#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options options;
static void reset(){
 s.make(3);s.dims.edge=1;
 m.reset(s);m.history.clear();m.dirty=false;m.tool=SELECT;
}
static void put(int kind,V bottom,V size){
 Paint p=palette[0].paint;
 p.form=CUBOID;p.span=size*(1/s.dims.unit());
 p.member.kind=kind;p.member.align(kind==COLUMN||kind==SLAB?2:1);
 if(p.member.profile())p.member.wall=.012f/s.dims.unit();
 V center=bottom*(1/s.dims.unit());center.y+=p.span.y*.5f+(pitch-blockSide)*.5f;
 Cell anchor;
 assert(m.freePosition(s,center,p,anchor)&&m.colliding(s,anchor,p)<0);
 m.append(s,anchor,p);
}
static bool near(float a,float b){return ab(a-b)<.00001f;}
static float level(int i,int mode){
 auto b=envelope(s.home[i],s.paint(i));
 return b.center.y+b.half.y*mode;
}
static void inspect(){
 reset();put(COLUMN,{0,0,0},{.4f,3,.4f});
 put(SLAB,{0,3,0},{4,.2f,3});
 s.joints[s.jointCount++]={0,1,100};
 m.beginObject(s,0);
 auto& d=m.itemEdit;
 assert(d.open&&near(d.location.y,0)&&near(d.size.y,3));
 assert(!m.inspectObject(s)&&d.links==1&&!d.lost);
 // Extending into the floor is rejected without disturbing either object.
 d.size.y+=.001f;
 assert(m.applyObject(s)&&d.collision==1&&d.open);
 assert(!m.dirty&&!m.history.cursor&&s.jointCount==1&&near(level(0,1),level(1,-1)));
 d.size.y=2.5f;d.location.x=-.072f;
 d.rename(1040);d.rename(1071);d.rename(8);d.rename('1');
 assert(d.name.valid()&&d.name.length()==3);
 assert(!m.inspectObject(s)&&d.lost==1&&s.jointCount==1);
 assert(!m.applyObject(s)&&!d.open&&m.dirty&&s.jointCount==0);
 assert(m.selectionCount(s)==1&&m.selected(s,0)&&s.name[0].length()==3);
 assert(near(m.objectPosition(s,0).x,-.072f)&&near(s.kg[0],40));
 assert(m.undo(s,false,options)&&s.jointCount==1&&!s.name[0].value[0]);
 assert(m.undo(s,true,options)&&s.jointCount==0&&s.name[0].length()==3);
 m.beginObject(s,0);d.name={};
 for(int i=0;i<60;i++)d.rename(1040);
 assert(d.name.valid()&&d.name.length()==46);
 d.rename('X');d.rename('Y');assert(d.name.valid()&&d.name.length()==47);
 d.replaceText=true;d.rename(8);assert(!d.name.length());
 d.location.z=1000;assert(m.applyObject(s)&&s.name[0].length()==3);
 d.open=false;
}
static void profile(){
 reset();put(CHANNEL,{.3f,.81f,-1.2f},{3,.4f,.24f});
 m.beginObject(s,0);
 auto& d=m.itemEdit;
 float kg=d.mass;
 V pos=d.location;
 d.lockMass=true;d.orient(0,true);
 d.wallMM=500;assert(m.applyObject(s));
 d.wallMM=10;d.size.x=4;
 assert(!m.applyObject(s)&&near(s.kg[0],kg)&&near(s.span[0].y*s.dims.unit(),.24f));
 assert(len(pos-m.objectPosition(s,0))<.00001f);
 m.beginObject(s,0);d.setMaterial(s,3);d.ink.surface.hardness=4.5f;
 assert(!m.applyObject(s)&&s.surface[0].kind==3&&s.surface[0].hardness==4.5f);
 assert(ab(s.density(0)-densities[3])<.01f);
}
static void forms(){
 for(int form=BLOCK;form<CUBOID;form++){
  reset();Paint p=palette[1].paint;p.form=form;m.put(s,{1,2,-1},p);
  m.beginObject(s,0);assert(!m.applyObject(s)&&!m.dirty&&!s.shifted(0));
  m.beginObject(s,0);auto& d=m.itemEdit;
  d.rename('A');d.ink.surface.friction=.17f;
  assert(!m.applyObject(s)&&!s.shifted(0)&&s.surface[0].friction==.17f);
  m.beginObject(s,0);d.location.y=0;d.location.z=1.27f;
  assert(!m.applyObject(s)&&near(m.objectPosition(s,0).z,1.27f)&&near(m.objectPosition(s,0).y,0));
 }
}
static void align(){
 reset();put(COLUMN,{-1,.5f,0},{.3f,2,.3f});
 put(COLUMN,{1,1,0},{.3f,3,.3f});
 m.selectAll(s);
 for(int mode=-1;mode<=1;mode++){
  float before=level(1,mode);assert(m.alignY(s,mode));
  assert(near(level(0,mode),before)&&level(1,mode)==before&&!m.alignY(s,mode));
 }
 assert(m.alignY(s,-1,0)&&near(level(0,-1),level(1,-1)));
 assert(m.undo(s,false,options)&&!near(level(0,-1),level(1,-1)));
 // Neither a selected pair nor a third, unselected obstacle may intersect.
 reset();put(SLAB,{0,0,0},{1,.2f,1});put(SLAB,{0,1,0},{1,.2f,1});
 m.selectAll(s);assert(!m.alignY(s,1)&&!m.history.cursor&&near(m.objectPosition(s,0).y,0));
 put(SLAB,{2,1,0},{1,.2f,1});
 m.selectMatching(s,[](int i){return i!=1;});
 assert(!m.alignY(s,0)&&!m.history.cursor&&near(m.objectPosition(s,0).y,0));
}
int main(){
 m.defaults();options.defaults();
 inspect();profile();forms();align();
 puts("Object inspector: dimensions, offsets, UTF-8 name, material, undo and height alignment PASS");
}
