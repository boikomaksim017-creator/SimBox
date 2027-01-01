#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/editor.hpp"
#include <cassert>

static Scene s;
static MapEditor m;
static Options options;
static bool draw(int tool,Cell c){
 m.cancel();m.tool=tool;m.preview(s,c,c);return m.apply(s);
}
static Paint plate(float y){
 Paint p=palette[2].paint;
 p.form=CUBOID;p.span={.48f,.1f,.48f};p.shift.y=y;
 return p;
}

int main(){
 m.defaults();options.defaults();s.make(3);m.reset(s);m.normal=1;
 // A sphere can fit in a corner where the brush's cube would clash.
 Paint sphere=palette[1].paint;sphere.form=SPHERE;
 m.append(s,{0,0,0},sphere);
 sphere.shift={-.10f,0,-.10f};
 m.append(s,{1,0,1},sphere);
 assert(!solidsOverlap(s,0,1));
 m.brush=palette[0].paint;
 assert(!draw(COAT,{0,0,0})&&m.blocked&&m.obstruction==1);
 assert(!draw(FILL,{0,0,0})&&m.blocked);
 m.selectAll(s);
 assert(!m.editSelected(s,false)&&m.history.cursor==0);
 assert(s.form[0]==SPHERE&&s.form[1]==SPHERE);
 // Check the final group, even when either change alone is safe.
 s.shift[1]={-.08f,0,-.08f};
 assert(!m.editSelected(s,false)&&s.form[0]==SPHERE&&s.form[1]==SPHERE);
 m.selectMatching(s,[](int i){return i==0;});
 assert(m.editSelected(s,false)&&s.form[0]==BLOCK&&!solidsOverlap(s,0,1));
 assert(!draw(COAT,{1,0,1})&&m.blocked);
 assert(m.undo(s,false,options)&&s.form[0]==SPHERE);

 // Two named plates touch face-to-face, sharing a rounded logical cell.
 // Pasting must keep their contact, connection and names even when both
 // preferred addresses are already in use below them.
 s.make(3);m.reset(s);
 m.append(s,{0,0,0},plate(.1f));
 m.append(s,{0,1,0},plate(.2f-pitch));
 s.name[0]={"A"};s.name[1]={"B"};s.joints[s.jointCount++]={0,1,25};
 m.selectAll(s);assert(m.copy(s)&&m.copiedJoints==1);
 m.append(s,{5,0,0},plate(0));
 m.append(s,{5,1,0},plate(.3f-pitch));
 assert(draw(STAMP,{5,0,0})&&s.n==6&&s.jointCount==2);
 assert(s.name[4].value[0]=='A'&&s.name[5].value[0]=='B');
 assert(s.joints[1].a==4&&s.joints[1].b==5);
 V point;assert(jointContact(s,2,4,point)&&jointContact(s,4,5,point)&&jointContact(s,5,3,point));
 for(int i=0;i<s.n;i++){
  assert(m.ownerAt(gridCell(s.home[i],s.phase))==i);
  for(int j=0;j<i;j++)assert(!solidsOverlap(s,i,j));
 }
 int cursor=m.history.cursor;
 assert(!draw(STAMP,{5,0,0})&&m.blocked&&m.history.cursor==cursor&&s.n==6);
 assert(m.undo(s,false,options)&&s.n==4&&s.jointCount==1);
 // Moving a rotated stamp by 3.5 mm does not round to the next cell.
 m.turns=1;m.normal=1;m.faceSide=1;
 V cursorPos={-1.6f,m.floorPlane,.1f};
 m.preview(s,{},{},&cursorPos);assert(!m.blocked&&!m.overflow&&m.amount==2);
 V first=solidCenter(position(m.plan[0],s.phase),m.inks[0]);
 cursorPos.x+=.0035f;
 m.preview(s,{},{},&cursorPos);assert(m.apply(s));
 assert(ab(s.center(4).x-first.x-.0035f)<.00001f);
 assert(jointContact(s,4,5,point)&&s.jointCount==2&&!solidsOverlap(s,4,5));
 puts("Atomic paint, fill, selected shape changes and free stamp geometry PASS");
}
