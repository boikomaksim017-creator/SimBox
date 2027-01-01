#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options options;

static void reset(){
 s.make(3);m.defaults();m.history.clear();m.reset(s);m.tool=SELECT;
}

static void install(){
 reset();
 m.put(s,{0,0,0},palette[0].paint);
 m.put(s,{4,0,0},palette[2].paint);
 Connection rope={0,1,16,ROPE};
 assert(m.editFastener(s,rope,-1));
 m.selectMatching(s,[](int i){return i==1;});
 assert(m.editFastener(s,rope,-1));
 m.selectAll(s);
 assert(m.editFastener(s,{0,0,16,ROPE},-1));
 assert(m.editFastener(s,{0,2,16,ROPE},-1));
 assert(m.editFastener(s,{0,1,0,ROPE},-1));
 assert(m.editFastener(s,{0,1,16,ROPE,101,0,0},-1));
 assert(m.editFastener(s,{0,1,16,ROPE,0,7,0},-1));
 assert(m.editFastener(s,{0,1,16,BOLT,2,50,50},-1));
 assert(!s.jointCount&&!m.history.cursor);
 assert(!m.editFastener(s,rope,-1)&&s.jointCount==1);
 assert(s.joints[0].u==1&&s.joints[0].v==2&&s.joints[0].axis==0);
 V a,b;
 assert(tetherEnds(s,s.joints[0],a,b)&&ab(len(b-a)-(4*pitch-blockSide))<.00001f);
 // Auto and an explicit choice of the same two faces are one fastening.
 // Reversing the pair, changing the link type or slack cannot duplicate it.
 assert(m.editFastener(s,{1,0,12,STEEL_CABLE,20,2,1},-1));
 assert(m.editFastener(s,{0,1,18,BUNGEE,15,0,2},-1));
 assert(m.editFastener(s,rope,0)&&m.history.cursor==1);
 Connection top={1,0,7,BUNGEE,100,3,3};
 assert(!m.editFastener(s,top,-1)&&s.jointCount==2);
 assert(m.editFastener(s,top,0)&&m.history.cursor==2);
 Connection cable={0,1,24,STEEL_CABLE,25,1,2};
 assert(!m.editFastener(s,cable,0));
 assert(s.joints[0].kind==STEEL_CABLE&&s.joints[0].axis==25&&s.joints[1].axis==100);
 m.limitKN=42;
 assert(m.connectSelected(s)==2&&s.joints[0].limit==42&&s.joints[1].limit==42);
 assert(s.joints[0].u==1&&s.joints[0].v==2&&s.joints[0].axis==25);
 assert(!m.editFastener(s,cable,0,true)&&s.jointCount==1&&s.joints[0].kind==BUNGEE);
 assert(m.undo(s,false,options)&&s.jointCount==2&&m.selectionCount(s)==2);
 assert(m.undo(s,true,options)&&s.jointCount==1);
 assert(m.connectSelected(s,true)==1&&!s.jointCount);
}

static void movement(){
 reset();
 Paint beam=palette[2].paint;beam.form=CUBOID;beam.span={1.2f,.25f,.2f};
 beam.member.kind=BEAM;beam.member.align(1);
 m.put(s,{-4,2,0},palette[0].paint);m.put(s,{2,2,0},beam);
 m.selectAll(s);
 Connection link={0,1,19,STEEL_CABLE,35,0,0};
 assert(!m.editFastener(s,link,-1));
 m.selectMatching(s,[](int i){return i==1;});
 // Vertical separation now exceeds horizontal separation. The original
 // X anchors must not jump to the top and bottom faces.
 assert(m.fineMove(s,{0,5.f,0})&&s.jointCount==1);
 assert(s.joints[0].u==1&&s.joints[0].v==2);
 assert(!m.rotateSelection(s)&&s.jointCount==1);
 assert(s.joints[0].u==1&&s.joints[0].v==6&&s.joints[0].axis==35);
 m.selectAll(s);
 assert(m.copy(s)&&m.copiedJoints==1);
 m.tool=STAMP;m.turns=1;m.preview(s,{10,2,10},{10,2,10});assert(m.apply(s));
 assert(s.n==4&&s.jointCount==2);
 auto c=s.joints[1];
 assert(c.kind==STEEL_CABLE&&c.a==2&&c.b==3&&c.u==5&&c.v==1&&c.axis==35);
 s.form[2]=SPHERE;pruneJoints(s);
 assert(s.jointCount==1&&s.joints[0].a==0&&s.joints[0].b==1);
}

int main(){
 options.defaults();install();movement();
 puts("Tether editor: spaced anchors, duplicates, edit, undo, removal, movement and stamps PASS");
}
