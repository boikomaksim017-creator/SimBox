#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/base.hpp"
#include <cassert>

static Scene scene;
static V origin={3.27f,5.14f,-4.73f};
static Paint box(V span,Q q){
 Paint p=palette[3].paint;p.form=CUBOID;p.span=span;p.orientation=storedRotation(q);
 return p;
}
static V at(Paint p,V center){return center-envelope({},p).center;}
static bool near(V a,V b){return len(a-b)<.00002f;}
static void tangent(Paint a,Paint b,V offset,V axis){
 for(int i=-1;i<=1;i++){
  V x=at(a,origin),y=at(b,origin+offset+axis*(i*.001f));
  assert(solidsOverlap(x,a,y,b)==(i<0));
  assert(solidsOverlap(y,b,x,a)==(i<0));
 }
}
static void joints(Q q){
 Paint a=box({4,.2f,2},q),b=box({1,.4f,.5f},q);
 V x=at(a,origin),hit;
 auto place=[&](V off){return at(b,origin+rotate(q,off));};
 V y=place({2,.3f,0});
 // Half the second face hangs over the edge. The weld lies at the
 // centroid of the remaining half, even when both pieces are tilted.
 assert(faceCentroid(x,a,y,b,hit)&&near(hit,origin+rotate(q,{1.75f,.1f,0})));
 assert(faceCentroid(y,b,x,a,hit)&&near(hit,origin+rotate(q,{1.75f,.1f,0})));
 assert(!faceCentroid(x,a,place({2.5f,.3f,0}),b,hit));
 assert(!faceCentroid(x,a,place({0,.303f,0}),b,hit));
 b.orientation=storedRotation(spin(q,axisTurn({0,1,0},.52f)));
 y=place({.25f,.3f,.03f});
 assert(faceCentroid(x,a,y,b,hit)&&near(hit,origin+rotate(q,{.25f,.1f,.03f})));
 tangent(a,b,rotate(q,{.25f,.3f,.03f}),rotate(q,{0,1,0}));
 // Coincident square faces at 45 degrees have an octagonal intersection.
 a=box({2,.2f,2},q);
 b=box({2,.2f,2},spin(q,axisTurn({0,1,0},.7853982f)));
 assert(faceCentroid(at(a,origin),a,place({0,.2f,0}),b,hit));
 assert(near(hit,origin+rotate(q,{0,.1f,0})));
}
static void sections(Q q){
 Paint tube=box({1.2f,1.2f,2.4f},q);
 tube.member={TUBE,1,2,.06f};
 Paint insert=box({.2f,.2f,2.6f},q);
 V x=at(tube,origin),y=at(insert,origin),hit;
 assert(!solidsOverlap(x,tube,y,insert)&&!faceCentroid(x,tube,y,insert,hit));
 V normal=rotate(q,{1,0,0});
 tangent(tube,insert,normal*.44f,normal*(-1.f));
 Paint sphere=palette[3].paint;sphere.form=SPHERE;sphere.diameter=.2f;
 tangent(tube,sphere,normal*.44f,normal*(-1.f));

 Paint cap=box({2,2,.2f},q);
 for(int kind=I_BEAM;kind<=TUBE;kind++){
  tube.member.kind=kind;
  V offset=rotate(q,{0,0,1.3f});
  y=at(cap,origin+offset);
  assert(!solidsOverlap(x,tube,y,cap)&&faceCentroid(x,tube,y,cap,hit));
  assert(near(hit,solidCenter(x,tube)+rotate(q,{0,0,1.2f})));
 }
}
static void primitives(Q q){
 Paint ball=palette[0].paint;ball.form=SPHERE;ball.diameter=.42f;
 Paint cube=box({1,.4f,.8f},q);
 V diagonal=unit({1,1,1});
 tangent(cube,ball,rotate(q,V{.5f,.2f,.4f}+diagonal*.21f),rotate(q,diagonal));
 for(int form=PRISM;form<=PRISM_X;form++){
  Paint p=palette[0].paint;p.form=form;p.diameter=1.f;p.orientation=storedRotation(q);
  V base=form==PRISM?V{.25f,0,0}:V{0,0,.25f};
  V n=unit(base*8.f+V{0,1,0});
  tangent(p,ball,rotate(q,base+n*.21f),rotate(q,n));
  tangent(p,p,rotate(q,base*3.f+V{0,.5f,0}),rotate(q,n));
  tangent(p,box({1,1,1},q),rotate(q,base*3.f+V{0,.5f,0}),rotate(q,n));
 }
}
static void skew(){
 Paint a=box({6,.22f,.12f},axisTurn({1,0,0},.55f));
 Paint b=box({6,.1f,.25f},axisTurn(unit({1,2,3}),1.25f));
 V n=unit(cross(rotate(a.rotation(),{1,0,0}),rotate(b.rotation(),{1,0,0})));
 // The long edges supply the only separating axis.
 auto radius=[&](Paint p){
  V d=rotate(unturn(p.rotation()),n);
  return dot(V{ab(d.x),ab(d.y),ab(d.z)},p.span)*.5f;
 };
 tangent(a,b,n*(radius(a)+radius(b)),n);
}
int main(){
 scene.make(3);
 for(int i=1;i<=120;i++){
  Q q=axisTurn(unit({.32f,1,-.53f}),.051f*i);
  joints(q);sections(q);primitives(q);
 }
 skew();
 // The downward apex touches the ground but the bounding stock does not fit.
 Paint p=palette[2].paint;p.form=PRISM;p.diameter=1;
 p.orientation=axisTurn({0,0,1},2.35619449f);
 V home={0,.35355339f,0};
 assert(envelope(home,p).half.y>home.y);
 assert(fitsMap(scene,home,p)&&!fitsMap(scene,home-V{0,.001f,0},p));
 puts("Rotated SAT contacts, clipped welds, tilted profiles, prisms and map edges PASS");
}
