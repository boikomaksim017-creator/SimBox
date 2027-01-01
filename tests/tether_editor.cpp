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

static void manual(){
 reset();
 m.put(s,{0,0,0},palette[0].paint);
 m.put(s,{4,0,0},palette[2].paint);m.selectAll(s);
 Connection c={0,1,16,ROPE,0,3,4};
 c.pointA=TetherPoint::at(0,10000);c.pointB=TetherPoint::at(8300,2000);
 assert(!m.editFastener(s,c,-1));
 Connection reverse={1,0,20,BUNGEE,15,4,3};
 reverse.pointA=c.pointB;reverse.pointB=c.pointA;
 assert(m.editFastener(s,reverse,-1));
 reverse.v=2;reverse.pointB=TetherPoint::at(10000,10000); // The same corner on the adjacent face.
 assert(m.editFastener(s,reverse,-1));
 reverse.pointB=TetherPoint::at(5000,7000);
 assert(!m.editFastener(s,reverse,-1));
 c.pointA=TetherPoint::at(1800,7600);
 assert(!m.editFastener(s,c,0));
 assert(m.undo(s,false,options)&&s.joints[0].pointA.u()==0);
 assert(m.undo(s,true,options)&&s.joints[0].pointA==c.pointA);
 assert(m.copy(s)&&m.copiedJoints==2);
 m.tool=STAMP;m.turns=1;m.preview(s,{10,2,10},{10,2,10});assert(m.apply(s));
 assert(s.joints[2].pointA==TetherPoint::at(2400,1800));
 assert(s.joints[2].pointB==TetherPoint::at(8000,8300));
 Paint p=palette[2].paint;p.form=CUBOID;p.span={2.5f,.5f,.35f};
 p.member={BEAM,3,2,0};p.mitre={{0,.2f,0},{0,-.8f,.3f}};
 p.orientation=axisTurn({0,0,1},.6f);
 for(int shape=0;shape<3;shape++){
  if(shape){p.mitre={};p.member={shape==1?TUBE:CHANNEL,3,2,.04f};}
  int count=shape?p.profile().count:1;
  for(int part=0;part<count;part++)for(byte side=1;side<=6;side++){
   Paint q=p;auto t=TetherPoint::at(1375,9620,part);byte face=side;
   V v=tetherLocal(p,side,t);
   assert(tetherPick(p,side,part,v)==t);
   V world=rotate(p.rotation(),v);
   for(int k=0;k<4;k++){
    q.yaw();yawTether(face,t,1);world={-world.z,world.y,world.x};
    assert(len(rotate(q.rotation(),tetherLocal(q,face,t))-world)<.00001f);
   }
   assert(face==side&&t==TetherPoint::at(1375,9620,part));
  }
 }
 puts("Manual anchors: edges, undo, stamps, mitres, rotated profiles PASS");
}

int main(){
 options.defaults();install();movement();manual();
 puts("Tether editor: spaced anchors, duplicates, edit, undo, removal, movement and stamps PASS");
}
