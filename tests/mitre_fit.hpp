#pragma once
#include "../src/world_loads.hpp"

// A 45-degree diagonal between a vertical post and a horizontal seat.
// Keep the two support planes fixed while changing their footprints.
static void mitreFitTests(){
 auto box=[](V span){
  Paint p=palette[2].paint;p.form=CUBOID;p.span=span;return p;
 };
 auto near=[](V a,V b){return len(a-b)<.00002f;};
 V origin={3.23f,4.2f,-1.47f};
 float l=2*root(2.f),h=.28f,w=.2f;
 Paint beam=box({l,h,w});beam.member.kind=BEAM;beam.member.align(1);
 beam.orientation=axisTurn({0,0,1},.7853981634f);
 beam.mitre={{0,1,0},{0,-1,0}};
 assert(beam.validSpan());
 V a=origin-beam.stock({}),d={1,1,0};
 Paint post=box({.4f,1,.4f}),seat=box({.8f,.4f,.4f});
 V low=origin-d,high=origin+d;
 V b=low-V{.2f,0,0}-post.stock({}),c=high+V{0,.2f,0}-seat.stock({});
 auto limits=fitBounds(a,beam);
 assert(ab((limits.center-limits.half).x-low.x)<fitTolerance);
 assert(ab((limits.center+limits.half).y-high.y)<fitTolerance);
 assert(near(envelope(a,beam).center,origin));
 V v;JointSite site;
 Connection bolt={0,1,80,BOLT,2,50,50};
 assert(!solidsOverlap(a,beam,b,post)&&!solidsOverlap(c,seat,a,beam));
 assert(faceCentroid(a,beam,b,post,v)&&near(v,low));
 assert(fastenerSite(a,beam,c,seat,bolt,site));
 float area=h*w*root(2.f);
 assert(near(site.normal,{0,1,0})&&near(site.point,high)&&ab(site.area-area)<.00001f);
 assert(fastenerSite(b,post,a,beam,bolt,site));
 assert(near(site.normal,{1,0,0})&&near(site.point,low)&&ab(site.area-area)<.00001f);
 assert(!faceCentroid(a,beam,c+V{0,.003f,0},seat,v));
 assert(solidsOverlap(a,beam,b+V{.001f,0,0},post)&&solidsOverlap(c-V{0,.001f,0},seat,a,beam));
 // Truncate the patch to half, then to a line. A split child must
 // clamp the original bolt to the nearest point of the smaller patch.
 V half=c+V{.4f,0,0};
 assert(fastenerSite(a,beam,half,seat,bolt,site));
 assert(ab(site.area-.5f*area)<.00001f&&near(site.point,high+V{h*root(2.f)*.25f,0,0}));
 V target=high+V{-.1f,.1f,.05f};
 assert(fastenerSite(a,beam,half,seat,bolt,site,&target)&&near(site.point,high+V{0,0,.05f}));
 assert(!faceCentroid(a,beam,half+V{h*root(2.f)*.5f,0,0},seat,v));
 // The broad face is a trapezoid. Its centroid follows the actual
 // section, not the rectangular stock bounding box.
 Paint side=box({4,4,.2f});
 V y=origin+V{0,0,w}-side.stock({});
 assert(fastenerSite(a,beam,y,side,bolt,site));
 assert(ab(site.area-l*h)<.00001f&&near(site.point,solidCenter(a,beam)+V{0,0,w*.5f}));
 auto hull=MitreHull::box(beam,{origin,beam.span*.5f});
 float dist=20;
 assert(hull.ray(high+V{0,2,0},{0,-1,0},dist,v)&&near(v,{0,1,0})&&ab(dist-2)<fitTolerance);
 assert(!hull.ray(low-V{3,0,0},{1,0,0},dist,v)&&ab(dist-2)<fitTolerance);
 Paint ball=palette[0].paint;ball.form=SPHERE;ball.diameter=.1f;
 assert(!solidsOverlap(high+V{0,.05f,0},ball,a,beam));
 assert(solidsOverlap(a,beam,high+V{0,.049f,0},ball));
 V edge=high+V{0,0,w*.5f};
 assert(!hull.sphere(edge+V{0,.03f,.04f},.05f));
 assert(hull.sphere(edge+V{0,.03f,.04f},.051f,&v,&dist));
 assert(near(v,{0,.6f,.8f})&&ab(dist-.001f)<fitTolerance);
 for(int form=PRISM;form<=PRISM_X;form++){
  Paint prism=ball;prism.form=form;
  assert(!solidsOverlap(a,beam,high+V{0,.05f,0},prism));
  assert(solidsOverlap(high+V{0,.049f,0},prism,a,beam));
 }
 // The same mated faces and off-centre bolt after arbitrary rotation.
 bolt.u=15;bolt.v=77;
 assert(fastenerSite(a,beam,c,seat,bolt,site));
 for(int k=1;k<=30;k++){
  Q q=axisTurn(unit(V{1,.4f,-.5f}),k*.13f);
  Paint x=beam,z=seat;x.orientation=spin(q,x.rotation());z.orientation=q;
  V m=origin-x.stock({}),n=origin+rotate(q,d+V{0,.2f,0})-z.stock({});
  JointSite part;
  assert(!solidsOverlap(m,x,n,z)&&fastenerSite(m,x,n,z,bolt,part));
  assert(near(part.point,origin+rotate(q,site.point-origin))&&ab(part.area-area)<.00001f);
 }
 // The load inspector uses the very same clipped face as the bolt.
 auto stock=[](Paint p,V home){
  LoadPath::Stock st;Profile g={};g.count=1;g.boxes[0].half=p.span*.5f;
  st.build(g,{solidCenter(home,p),p.rotation()},p);return st;
 };
 auto support=stock(beam,a),load=stock(seat,half);
 int hits=0;
 load.patches(support,[&](const FacePatch& patch){
  hits++;assert(ab(patch.area-.5f*area)<fitTolerance&&near(patch.center,high+V{h*root(2.f)*.25f,0,0}));
 });
 assert(hits==1);
 support.patches(stock(post,b),[&](const FacePatch&){hits++;});
 assert(hits==1); // The vertical post requires a real fastener.
 load=stock(seat,half+V{0,.05f,0});
 load.patches(support,[&](const FacePatch&){hits++;});
 assert(hits==1);
 float drop=1;
 load.patches(support,[&](const FacePatch&){hits++;},&drop);
 assert(hits==2&&ab(drop-.05f)<fitTolerance);
 beam.mitre.lo=beam.mitre.hi;
 support=stock(beam,a);
 support.floor(low.y,[&](const FacePatch& patch){
  hits++;assert(near(patch.center,low)&&ab(patch.area-area)<fitTolerance);
 });
 assert(hits==3);
 beam.mitre.lo={};
 support=stock(beam,a);
 support.floor(support.hull(0).bounds().center.y-support.hull(0).bounds().half.y,[&](const FacePatch& patch){
  hits++;assert(patch.count==2&&patch.area==0&&ab(len(patch.p[1]-patch.p[0])-w)<fitTolerance);
 });
 assert(hits==4);
}
