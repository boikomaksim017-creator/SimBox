#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static MapEditor m;
static Scene s;
static Options options;
static void reset(){
 s.make(3);m.defaults();m.reset(s);m.history.clear();m.tool=SELECT;m.strict=false;
 m.brush=palette[2].paint;
}
static void row(){
 reset();
 for(int x=0;x<6;x++)m.append(s,{x,0,0},palette[0].paint);
 s.surface[4].bond=.2f;
 m.selectMatching(s,[](int i){return i!=2;});
 assert(!m.brushSelection(s,FILL,2)&&!m.brushSelection(s,ERASE,2));
 assert(!m.brushSelection(s,COAT,-2)&&!m.brushSelection(s,COAT,6));
 assert(!m.history.cursor);
 // The gap in the set cannot carry the fill, even though its material matches.
 assert(m.brushSelection(s,FILL,0));
 for(int i=0;i<6;i++)assert(s.surface[i].kind==(i<2?2:0));
 m.cancel();m.strict=true;
 assert(m.brushSelection(s,FILL,3));
 assert(s.surface[3].kind==2&&s.surface[4].kind==0&&s.surface[5].kind==0);
 m.cancel();assert(!m.brushSelection(s,FILL,0)&&m.history.cursor==2);
 assert(m.brushSelection(s,COAT,4)&&m.brushSelection(s,COAT,5));
 assert(m.history.cursor==3&&s.surface[2].kind==0);
 assert(m.undo(s,false,options)&&m.selectionCount(s)==5&&!m.selected(s,2));
 assert(s.surface[4].kind==0&&s.surface[5].kind==0);
 assert(m.undo(s,true,options)&&m.selectionCount(s)==5&&s.surface[5].kind==2);
 assert(m.brushSelection(s,ERASE,1)&&m.selectionCount(s)==4&&s.n==5);
 assert(m.selected(s,1)&&!m.selected(s,2));
 m.cancel();assert(m.brushSelection(s,ERASE)&&!m.selection.active&&s.n==1);
 assert(s.surface[0].kind==0&&m.at({2,0,0})==0);
 assert(m.undo(s,false,options)&&s.n==5&&m.selectionCount(s)==4);
}
static void shifted(){
 reset();
 Paint p=palette[1].paint;p.shift={.13f,0,0};
 m.append(s,{0,0,0},p);m.append(s,{1,0,0},p);
 // Touch the second cube across different anchor cells. A fourth cube
 // touching just one corner must stay outside the connected component.
 p.shift.x+=pitch+blockSide-5*pitch;
 m.append(s,{5,0,0},p);
 p.shift.x+=blockSide;p.shift.z=blockSide-pitch;
 m.append(s,{5,0,1},p);
 m.selectAll(s);
 assert(m.brushSelection(s,FILL,0));
 for(int i=0;i<4;i++)assert(s.surface[i].kind==(i==3?1:2));
}
static void components(){
 reset();
 Paint p=palette[1].paint;p.form=CUBOID;p.span={2.2f,.15f,.48f};
 p.member.kind=SLAB;p.member.align(2);
 for(int i=0;i<3;i++){
  // The anchors are far apart. The first pair touch, the third has a gap.
  Cell c={i*4,0,0};
  V center={.15f,.3f+.15f*i+(i==2?.08f:0),.13f};
  p.shift={};p.shift=center-envelope(position(c,s.phase),p).center;
  m.append(s,c,p);
 }
 s.name[0]={"Floor"};s.joints[s.jointCount++]={0,1,100};
 Paint ball=palette[1].paint;ball.form=SPHERE;
 m.append(s,{20,0,0},ball);
 m.selectAll(s);m.brush.form=PRISM_X;
 float rho=m.brush.kg/paintVolume(m.brush,s.dims.edge);V start=s.center(0);
 assert(m.brushSelection(s,FILL,1)&&s.surface[0].kind==2&&s.surface[1].kind==2);
 assert(s.surface[2].kind==1&&s.surface[3].kind==1&&s.jointCount==1);
 assert(len(s.center(0)-start)<fitTolerance&&s.name[0].length()==5);
 assert(s.member[0].kind==SLAB&&ab(s.density(0)-rho)<.001f);
 m.cancel();assert(m.brushSelection(s,COAT)&&m.selectionCount(s)==4);
 assert(s.form[3]==SPHERE&&s.surface[3].kind==2&&ab(s.density(3)-rho)<.001f);
 m.cancel();assert(m.brushSelection(s,ERASE,0)&&s.jointCount==0&&s.form[0]==SPHERE);
 assert(m.undo(s,false,options)&&s.n==4&&m.selectionCount(s)==4&&s.jointCount==1);
}
int main(){
 options.defaults();row();shifted();components();
 puts("Selection paint, restricted fill, eraser, preserved geometry and stroke undo PASS");
}
