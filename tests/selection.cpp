#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static MapEditor m;
static Scene s;
static Options options;

static Paint bar(V span,V shift={}){
 Paint p=palette[2].paint;p.form=CUBOID;p.span=span;p.shift=shift;
 return p;
}
static ScreenMarquee view(float x0,float x1,float y0,float y1,V eye={0,.6f,6}){
 return {eye,{1,0,0},{0,1,0},{0,0,-1},x0,x1,y0,y1};
}
static void drag(const ScreenMarquee& area){
 m.screenDrag(s,[&](int i){return area.hits(s,i);});
}
static void click(int id,bool adding){
 m.beginScreen(s,adding);m.screenClick(s,id);m.dragging=false;
}
static bool place(Cell c,int tool){
 m.cancel();m.tool=tool;m.preview(s,c,c);return m.apply(s);
}
static void checkJoints(int count){
 assert(s.jointCount==count);
 for(int k=0;k<count;k++){
  auto j=s.joints[k];V point;
  assert(j.a>=0&&j.a<s.n&&j.b>=0&&j.b<s.n&&jointContact(s,j.a,j.b,point));
 }
}

int main(){
 m.defaults();options.defaults();s.make(3);m.reset(s);m.tool=SELECT;
 assert(m.screenMode);
 // Non-contiguous IDs. The board is just 8 cm thick. The cube on it and a
 // neighbouring cube/beam assembly must remain independent under edits.
 m.put(s,{-2,0,0},bar({2.4f,.08f,.54f},{.3f,.52f,0}));
 m.put(s,{4,1,0},palette[0].paint);
 m.put(s,{0,1,0},palette[3].paint);
 m.put(s,{4,0,0},bar({.54f,.6f,.54f}));
 m.put(s,{-2,0,-1},bar({2.4f,.12f,.24f}));
 s.joints[s.jointCount++]={0,2,75};
 s.joints[s.jointCount++]={3,1,50};
 checkJoints(2);

 // The marquee crosses both faces without enclosing a corner of either.
 auto pair=view(.018f,-.018f,.02f,-.004f);
 auto gap=view(-.018f,.018f,-.065f,-.04f);
 auto behind=view(-1,1,-1,1,{0,.6f,-6});
 assert(pair.hits(s,0)&&pair.hits(s,2)&&!pair.hits(s,4));
 auto stroke=view(0,0,-.004f,.02f);
 assert(stroke.hits(s,0)&&stroke.hits(s,2));
 assert(!behind.hits(s,0)&&!gap.hits(s,0)&&!gap.hits(s,4));
 click(2,false);assert(m.selectionCount(s)==1&&m.selected(s,2));
 click(0,true);assert(m.selectionCount(s)==2);
 click(2,true);assert(m.selectionCount(s)==1&&m.selected(s,0));
 click(-1,true);assert(m.selectionCount(s)==1);
 click(-1,false);assert(!m.selection.active);
 click(4,false);
 m.beginScreen(s,true);m.screenClick(s,0);drag(pair);
 assert(m.selectionCount(s)==3&&m.selected(s,4));
 drag(gap);assert(m.selectionCount(s)==1&&m.selected(s,4));
 drag(pair);m.cancel();assert(m.selectionCount(s)==1&&m.selected(s,4));
 m.slice=true;m.level=0;m.beginScreen(s,false);drag(pair);m.dragging=false;
 assert(m.selectionCount(s)==1&&m.selected(s,0));
 m.selectAll(s);assert(m.selectionCount(s)==3);
 m.slice=false;m.beginScreen(s,false);drag(pair);m.dragging=false;
 assert(m.selectionCount(s)==2&&m.selected(s,0)&&m.selected(s,2));

 assert(m.translate(s,{0,0,1})&&m.at({0,1,1})==2);
 assert(m.selectionCount(s)==2&&m.selected(s,0)&&m.selected(s,2));
 checkJoints(2);
 assert(m.copy(s)&&m.copied==2&&m.copiedJoints==1);
 m.turns=1;assert(place({6,0,3},STAMP));
 assert(s.n==7&&ab(s.shift[5].z-.3f)<.00001f);
 checkJoints(3);assert(s.joints[2].a==5&&s.joints[2].b==6&&s.joints[2].limit==75);
 // A group delete is one action. It preserves and renumbers both other pairs.
 assert(m.editSelected(s,true)&&s.n==5&&!m.selectionCount(s));
 checkJoints(2);assert(s.joints[0].limit==50&&s.joints[1].limit==75);
 assert(m.undo(s,false,options)&&s.n==7);checkJoints(3);
 assert(m.undo(s,true,options)&&s.n==5);checkJoints(2);
 assert(m.undo(s,false,options)&&s.n==7);checkJoints(3);
 m.selectMatching(s,[](int i){return i==2;});
 assert(m.translate(s,{3,0,0}));checkJoints(2);
 assert(m.undo(s,false,options));checkJoints(3);
 m.selectMatching(s,[](int i){return i==0||i==2;});
 m.brush=palette[0].paint;assert(m.editSelected(s,false));
 assert(ab(s.shift[0].y-.52f)<.00001f);checkJoints(3);
 m.brush.form=SPHERE;assert(m.editSelected(s,false));checkJoints(2);

 // A shifted bar can occupy a physically different cell. Neither a brush,
 // a translated cube nor a rotated/copied shape may penetrate it.
 s.make(3);m.reset(s);
 m.put(s,{0,0,0},bar({.54f,.3f,.54f},{pitch,0,0}));
 m.put(s,{2,0,0},palette[0].paint);
 m.brush=palette[0].paint;m.normal=1;
 assert(!place({1,0,0},BRUSH)&&m.blocked&&s.n==2);
 click(1,false);assert(!m.translate(s,{-1,0,0})&&m.at({2,0,0})==1);
 click(0,false);assert(m.copy(s)&&!m.copiedJoints);
 assert(!place({1,0,0},STAMP)&&m.blocked);
 assert(!place({39,0,0},STAMP));
 m.selectAll(s);assert(m.translate(s,{-1,0,0}));
 assert(s.n==2&&m.at({-1,0,0})==0&&m.at({1,0,0})==1);

 // Projected empty space in a hollow section is not selectable.
 s.make(3);m.reset(s);
 Paint tube=bar({.54f,.6f,1.8f});tube.member={TUBE,1,2,.04f};
 m.put(s,{0,0,-1},tube);
 assert(!view(-.005f,.005f,-.005f,.005f,s.center(0)+V{0,0,6}).hits(s,0));
 assert(view(-.005f,.005f,.046f,.050f,s.center(0)+V{0,0,6}).hits(s,0));
 puts("Screen marquee, thin board, hollow profile, Shift, group undo, links and rotated stamp PASS");
}
