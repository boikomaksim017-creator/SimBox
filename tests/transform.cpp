#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options opt;
static constexpr int turn=MapEditor::TURN_TOOL,sizeTool=MapEditor::SIZE_TOOL;
static bool near(V a,V b){return len(a-b)<.00001f;}
static bool closeTo(float a,float b){return ab(a-b)<.00001f*maxv(ab(b),1.f);}
static V pivot(int i){return envelope(s.home[i],s.paint(i)).center;}
static Paint beam(V size){
 Paint p=palette[2].paint;p.form=CUBOID;p.span=size;return p;
}
static void reset(){
 s.make(3);m.reset(s);m.history.clear();m.dirty=false;m.tool=SELECT;
}
static void rotateXYZ(){
 reset();
 assert(!m.beginTransform(s,turn,1));
 Paint p=beam({1.6f,.37f,.29f});
 p.member={ANGLE,3,2,.021f};p.shift={.037f,-.2f,.11f};
 m.append(s,{0,5,0},p);m.selectAll(s);m.reference=1;
 V mid=pivot(0),com=s.center(0),axis={1,0,0};
 const float angles[]={.379f,-1.03f,2.273f};
 for(int i=1;i<=3;i++){
  Paint before=s.paint(0);
  assert(m.beginTransform(s,turn,i));
  assert(m.previewTransform(s,-.07f)&&m.showTransform());
  assert(m.previewTransform(s,angles[i-1])&&samePaint(before,s.paint(0)));
  assert(m.finishTransform(s)&&m.history.cursor==i&&!m.transform.active);
  Q q=axisTurn(directionOf(i),angles[i-1]);
  axis=rotate(q,axis);com=mid+rotate(q,com-mid);
  assert(near(rotate(s.rotation(0),{1,0,0}),axis));
  assert(near(s.center(0),com)&&near(pivot(0),mid)&&s.kg[0]==p.kg);
 }
 Paint after=s.paint(0);
 for(int i=0;i<3;i++)assert(m.undo(s,false,opt));
 assert(samePaint(p,s.paint(0))&&m.selected(s,0)&&m.reference==1);
 for(int i=0;i<3;i++)assert(m.undo(s,true,opt));
 assert(samePaint(after,s.paint(0)));
}
static void handles(){
 // Each handle follows the rotated local axis and fixes the opposite face.
 for(int i=-3;i<=3;i++)if(i){
  reset();Paint p=beam({1.39f,.39f,.34f});
  p.orientation=storedRotation(axisTurn(unit({1,3,-2}),.814f));
  m.append(s,{1,5,0},p);m.selectAll(s);
  float rho=s.density(0),k=i<0?.65f:1.55f;
  V dir=rotate(p.rotation(),directionOf(i));
  V fixed=pivot(0)-dir*(component(p.span,i)*.5f);
  assert(m.beginTransform(s,sizeTool,i)&&!m.transform.uniform);
  assert(m.previewTransform(s,1.3f)&&m.previewTransform(s,k)&&m.finishTransform(s));
  assert(near(s.span[0],p.span+directionOf(axisIndex(i))*(component(p.span,i)*(k-1))));
  assert(near(pivot(0)-dir*(component(s.span[0],i)*.5f),fixed));
  assert(closeTo(s.density(0),rho)&&closeTo(s.kg[0],p.kg*k));
  assert(m.undo(s,false,opt)&&samePaint(p,s.paint(0)));
 }
 reset();m.append(s,{0,0,0},palette[0].paint);m.selectAll(s);
 assert(m.beginTransform(s,sizeTool,2)&&m.previewTransform(s,2)&&m.finishTransform(s));
 assert(s.form[0]==CUBOID&&near(s.span[0],V{1,2,1}*blockSide));
 assert(closeTo(s.center(0).y-blockSide,m.floorPlane));
 assert(m.undo(s,false,opt)&&s.form[0]==BLOCK);
 reset();Paint resized=palette[2].paint;resized.diameter=.42f;
 m.append(s,{1,5,0},resized);m.selectAll(s);
 assert(m.beginTransform(s,sizeTool,2)&&m.previewTransform(s,2)&&m.finishTransform(s));
 assert(s.form[0]==CUBOID&&s.diameter[0]==0&&near(s.span[0],{.42f,.84f,.42f}));
}
static void implicitSelection(){
 // Select just the last cell of a beam, then shrink it past that cell.
 reset();Paint p=beam({pitch*3,.2f,.2f});
 m.append(s,{0,4,0},p);m.append(s,{4,4,0},palette[1].paint);
 m.select({2,4,0},{2,4,0});m.reference=1;
 assert(!m.explicitSet&&m.selected(s,0)&&m.beginTransform(s,sizeTool,1));
 assert(m.previewTransform(s,.25f)&&m.finishTransform(s));
 assert(m.selected(s,0)&&!m.selected(s,1)&&m.reference==1&&m.at({2,4,0})<0);
 assert(m.undo(s,false,opt)&&m.at({2,4,0})==0&&m.selected(s,0)&&m.reference==1);
 assert(m.undo(s,true,opt)&&m.selected(s,0)&&m.selectionCount(s)==1&&m.reference==1);
}
static void groups(){
 reset();Paint p=beam({pitch,.23f,.27f});
 for(int i=-1;i<=1;i++)m.append(s,{i,5,0},p);
 m.selectAll(s);assert(m.connectSelected(s)==2);
 m.selectMatching(s,[](int i){return i!=2;});m.reference=2;
 V mid=(pivot(0)+pivot(1))*.5f,offset=pivot(1)-mid,other=pivot(2);
 assert(m.beginTransform(s,turn,2)&&m.previewTransform(s,1.23f)&&m.finishTransform(s));
 V delta=rotate(axisTurn({0,1,0},1.23f),offset);
 assert(near(pivot(0),mid-delta)&&near(pivot(1),mid+delta)&&near(other,pivot(2)));
 assert(s.jointCount==1&&m.selectionCount(s)==2&&!m.selected(s,2));
 assert(m.beginTransform(s,sizeTool,-1)&&!m.transform.uniform);
 assert(m.previewTransform(s,1.25f)&&m.finishTransform(s));
 assert(near(pivot(1)-pivot(0),delta*2.5f)&&s.jointCount==1);
 assert(m.undo(s,false,opt)&&m.undo(s,false,opt));
 assert(s.jointCount==2&&m.selectionCount(s)==2&&m.reference==2);
 // A mixed basis locks proportional scaling to avoid shearing the group.
 s.orientation[2]=storedRotation(axisTurn({1,0,0},.52f));m.selectAll(s);
 assert(m.beginTransform(s,sizeTool,3)&&m.transform.uniform);
 assert(m.previewTransform(s,1.2f)&&m.finishTransform(s));
 assert(near(s.span[0],p.span*1.2f)&&near(pivot(2)-pivot(0),{pitch*2.4f,0,0}));
}
static void proportional(){
 const int forms[]={SPHERE,PRISM,PRISM_X};
 for(int form:forms){
  reset();Paint p=palette[0].paint;p.form=form;
  m.append(s,{0,5,0},p);m.selectAll(s);
  V center=pivot(0);
  assert(m.beginTransform(s,sizeTool,-1)&&m.transform.uniform);
  assert(m.previewTransform(s,1.5f)&&m.finishTransform(s));
  assert(s.form[0]==form&&closeTo(s.side(0),blockSide*1.5f));
  assert(near(pivot(0),center-V{blockSide*.25f,0,0}));
  assert(closeTo(s.kg[0],p.kg*3.375f));
 }
 reset();Paint p=beam({2,.4f,.3f});p.member={I_BEAM,3,2,.02f};
 m.append(s,{0,5,0},p);m.selectAll(s);
 assert(m.beginTransform(s,sizeTool,1)&&m.previewTransform(s,2,true));
 assert(m.previewTransform(s,2,false)&&near(m.history.temp.span[0],{4,.4f,.3f}));
 assert(m.previewTransform(s,2,true)&&m.finishTransform(s));
 assert(near(s.span[0],p.span*2)&&closeTo(s.member[0].wall,.04f)&&closeTo(s.kg[0],p.kg*8));
 assert(m.beginTransform(s,sizeTool,3,true)&&m.transform.uniform);
 assert(m.previewTransform(s,.5f)&&m.finishTransform(s));
 assert(near(s.span[0],p.span)&&closeTo(s.member[0].wall,.02f)&&closeTo(s.kg[0],p.kg));
 // A directional drag cannot squeeze a flange below the wall thickness.
 assert(m.beginTransform(s,sizeTool,3)&&!m.previewTransform(s,.1f));
 assert(m.blocked&&!m.finishTransform(s)&&near(s.span[0],p.span));
}
static void rollback(){
 reset();Paint p=beam({1.8f,.2f,.2f});
 m.append(s,{-1,0,0},p);m.append(s,{0,0,1},palette[1].paint);
 m.selectMatching(s,[](int i){return i==0;});
 assert(m.beginTransform(s,turn,2)&&!m.previewTransform(s,1.34f));
 assert(m.blocked&&m.obstruction==1&&!m.finishTransform(s));
 assert(m.beginTransform(s,sizeTool,3)&&!m.previewTransform(s,4));
 assert(m.blocked&&m.obstruction==1&&m.previewTransform(s,1.4f)&&!m.blocked);
 m.cancel();assert(!m.finishTransform(s)&&!m.showTransform());
 assert(m.beginTransform(s,sizeTool,2)&&!m.previewTransform(s,-1));
 assert(m.previewTransform(s,1.5f)&&m.previewTransform(s,1)&&!m.finishTransform(s));
 assert(!m.history.cursor&&!m.dirty&&samePaint(p,s.paint(0))&&m.selected(s,0));
 assert(m.beginTransform(s,turn,3)&&m.previewTransform(s,.631f)&&m.transform.lift>0);
 assert(m.finishTransform(s));
 auto b=fitBounds(s.home[0],s.paint(0));assert(closeTo(b.center.y-b.half.y,m.floorPlane));
 reset();m.append(s,{39,0,0},palette[0].paint);m.selectAll(s);
 assert(m.beginTransform(s,sizeTool,1)&&!m.previewTransform(s,2)&&!m.finishTransform(s));
 assert(!m.history.cursor&&!m.dirty&&s.form[0]==BLOCK);
}
int main(){
 m.defaults();opt.defaults();
 rotateXYZ();handles();implicitSelection();groups();proportional();rollback();
 puts("XYZ rotation, signed handles, groups, proportions, mass, contacts and rollback PASS");
}
