#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static MapEditor m;
static Scene s;
static Options options;
static Q q;
static V origin={2.2f,4.7f,-3.4f};
static void reset(int tool){
 s.make(3);m.defaults();m.reset(s);m.history.clear();
 m.construction=true;m.tool=tool;m.strict=false;
 m.brush=palette[2].paint;m.brush.form=CUBOID;m.brush.span={2.1f,.15f,.7f};
 m.brush.kg=650.f*paintVolume(m.brush,s.dims.edge);
 q=spin(axisTurn({0,1,0},.17f),axisTurn({0,0,1},.33f));
}
static int put(V center,V span,int kind=PLAIN,int material=0){
 Paint p=palette[material].paint;p.form=CUBOID;p.span=span;p.orientation=storedRotation(q);
 if(kind){p.member.kind=kind;p.member.align(kind==TUBE?3:2);}
 if(kind==TUBE)p.member.wall=.06f;
 p.kg=2400.f*paintVolume(p,s.dims.edge);
 Cell c={-25+s.n*6,2,7};
 p.shift=origin+rotate(q,center)-envelope(position(c,s.phase),p).center;
 m.append(s,c,p);return s.n-1;
}
static void stroke(){
 reset(COAT);
 int a=put({},{1,.1f,1},SLAB),b=put({0,.15f,0},{1,.2f,1});
 m.append(s,{2,0,1},palette[0].paint);
 s.name[b]={"Test"};s.joints[s.jointCount++]={a,b,50};
 Paint before=s.paint(b);
 assert(!m.stepPartBrush(s,-1,false,false)&&!m.partCount);
 assert(!m.stepPartBrush(s,a,false,false)&&m.partCount==1&&m.partTarget(a)&&!m.partTarget(b));
 assert(m.stepPartBrush(s,a,true,true)==1);
 assert(!m.stepPartBrush(s,2,false,true)&&s.surface[2].kind==0);
 assert(m.stepPartBrush(s,b,false,true)==1);
 assert(!m.stepPartBrush(s,b,false,false));
 assert(s.surface[a].kind==2&&s.surface[b].kind==2&&m.history.cursor==1&&!m.selection.active);
 assert(ab(s.density(a)-650.f)<.001f&&ab(s.density(b)-650.f)<.001f);
 assert(s.jointCount==1&&s.member[a].kind==SLAB&&s.name[b].length()==4);
 assert(!m.stepPartBrush(s,b,true,false)&&m.history.cursor==1);
 assert(m.undo(s,false,options)&&s.surface[a].kind==0&&samePaint(before,s.paint(b)));
 m.tool=ERASE;
 assert(!m.stepPartBrush(s,2,true,false)&&s.n==3);
 assert(m.stepPartBrush(s,a,true,true)==1&&s.n==2&&!s.jointCount);
 assert(!m.stepPartBrush(s,b,false,true)&&!m.stepPartBrush(s,b,false,false)&&s.n==2);
 assert(m.undo(s,false,options)&&s.n==3&&s.jointCount==1);
}
static void fill(){
 reset(FILL);
 int a=put({},{1,.2f,1},SLAB),b=put({0,.2f,0},{1,.2f,1});
 int edge=put({1,.4f,0},{1,.2f,1}),gap=put({0,.42f,0},{1,.2f,1});
 int other=put({-1,0,0},{1,.2f,1},SLAB,3);
 m.append(s,{0,0,0},palette[0].paint);
 s.surface[b].hardness=3;
 assert(m.previewPart(s,a)&&m.partCount==2&&m.partTarget(b));
 assert(!m.partTarget(edge)&&!m.partTarget(gap)&&!m.partTarget(other)&&!m.partTarget(5));
 assert(!m.history.cursor);
 m.strict=true;assert(m.previewPart(s,a)&&m.partCount==1);
 m.strict=false;assert(m.previewPart(s,a)&&m.partCount==2);
 // A click must validate current geometry even after a cached preview.
 s.shift[b]+=rotate(q,{0,.01f,0});
 assert(m.stepPartBrush(s,a,true,false)==1&&s.surface[b].kind==0);
 assert(m.undo(s,false,options));
 s.shift[b]+=rotate(q,{0,-.01f,0});
 assert(m.stepPartBrush(s,b,true,false)==2&&s.surface[a].kind==2&&s.surface[b].kind==2);
 assert(s.surface[edge].kind==0&&s.surface[gap].kind==0&&s.surface[other].kind==3&&s.surface[5].kind==0);
 assert(m.undo(s,false,options)&&s.surface[a].kind==0&&s.surface[b].kind==0);
}
static void cavity(){
 reset(FILL);
 int t=put({},{1.2f,1.2f,2.4f},TUBE);
 int insert=put({},{.2f,.2f,2.4f});
 assert(m.stepPartBrush(s,t,true,false)==1&&s.member[t].kind==TUBE&&s.surface[insert].kind==0);
 assert(m.undo(s,false,options));
 m.construction=false;assert(!m.stepPartBrush(s,t,true,false)&&s.surface[t].kind==0);
}
static void gridProtection(){
 // Same material on all three cells. Grid paint must skip the middle
 // part, and the flood must not treat it as a bridge to the other cube.
 s.make(3);m.defaults();m.reset(s);m.history.clear();
 Paint p=palette[0].paint;
 m.append(s,{0,0,0},p);m.append(s,{2,0,0},p);
 p.form=CUBOID;p.span={.3f,.3f,.3f};
 m.append(s,{1,0,0},p);
 m.tool=FILL;m.fillMode=VOLUME_FILL;m.normal=1;
 m.preview(s,{},{});
 assert(m.changes(s)==1&&m.amount==1&&m.at(m.plan[0])==0);
 m.radius=1;
 for(int k=COAT;k<=ERASE;k++){
  m.tool=k;m.preview(s,{},{});
  assert(m.changes(s)==1);
  for(int j=0;j<m.amount;j++)assert(m.at(m.plan[j])!=2);
 }
 assert(m.apply(s)&&s.n==2&&s.form[m.at({1,0,0})]==CUBOID);
 assert(m.undo(s,false,options)&&s.n==3);
}
int main(){
 options.defaults();stroke();fill();cavity();gridProtection();
 puts("Part-only paint, one undo per stroke, single erasure, angled fill, gap and hollow section PASS");
}
