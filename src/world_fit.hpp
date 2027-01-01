#pragma once

// The editor lattice indexes objects. Fit and weld tests use the actual solids
// in solver coordinates, including the empty parts of a rolled section.
constexpr float fitTolerance=.00001f; // roundoff near coplanar faces
#include "world_oriented.hpp"
#include "world_mitre_fit.hpp"

// Keep the pivot at the stock centre, including for asymmetric sections.
// For a sphere the world extents do not depend on rotation.
inline ProfileBox envelope(V anchor,Paint p){
 if(p.mitre.any())return MitreHull::box(p,{p.stock(anchor),p.span*.5f}).bounds(true);
 V center=anchor+p.shift,h=V{1,1,1}*(p.side()*.5f);
 if(p.form==CUBOID){
  center=solidCenter(anchor,p)-rotate(p.rotation(),p.profile().centroid);
  h=p.span*.5f;
 }
 if(p.turned()&&p.form!=SPHERE)h=fitExtents(p.rotation(),h);
 return {center,h};
}
inline Profile occupiedBoxes(V anchor,Paint p){
 Profile parts=orientedBoxes(anchor,p);
 if(p.mitre.any()){
  parts.boxes[0]=MitreHull::box(p,parts.boxes[0]).bounds();return parts;
 }
 if(p.turned()&&p.form!=SPHERE)for(int i=0;i<parts.count;i++){
  V& h=parts.boxes[i].half;h=fitExtents(p.rotation(),h);
 }
 return parts;
}
// Use the exact support of the material at the map boundary. A rotated
// prism or an L-section may have an empty corner beyond the wall.
inline ProfileBox fitBounds(V anchor,Paint p){
 if(p.mitre.any())return MitreHull::box(p,{p.stock(anchor),p.span*.5f}).bounds();
 if(!p.turned())return envelope(anchor,p);
 if(prismForm(p.form)){
  FitBasis basis(p.rotation(),p.form);
  V h=V{1,1,1}*(p.side()*.5f),lo={},hi={};
  for(int axis=1;axis<=3;axis++){
   V n=directionOf(axis);
   hi+=n*basis.reach(h,n);lo+=n*(-basis.reach(h,n*(-1)));
  }
  return {anchor+p.shift+(hi+lo)*.5f,(hi-lo)*.5f};
 }
 if(!p.member.profile())return envelope(anchor,p);
 auto pieces=occupiedBoxes(anchor,p);
 V low={},high={};
 for(int i=0;i<pieces.count;i++){
  auto box=pieces.boxes[i];V a=box.center-box.half,b=box.center+box.half;
  low=i?V{minv(low.x,a.x),minv(low.y,a.y),minv(low.z,a.z)}:a;
  high=i?V{maxv(high.x,b.x),maxv(high.y,b.y),maxv(high.z,b.z)}:b;
 }
 return {(low+high)*.5f,(high-low)*.5f};
}
inline bool fitsMap(const Scene& s,V anchor,Paint p){
 auto box=fitBounds(anchor,p);
 V low=position({-40,0,-40},s.phase)-V{1,1,1}*(pitch*.5f);
 V high=low+V{80,64,80}*pitch;
 V a=box.center-box.half-low,b=high-(box.center+box.half);
 return a.x>=-.00001f&&a.y>=-.00001f&&a.z>=-.00001f&&
        b.x>=-.00001f&&b.y>=-.00001f&&b.z>=-.00001f;
}
inline bool fitsMap(const Scene& s,int i){return fitsMap(s,s.home[i],s.paint(i));}
inline bool boxesOverlap(ProfileBox a,ProfileBox b){
 V d=a.center-b.center,h=a.half+b.half;
 return ab(d.x)<h.x-fitTolerance&&ab(d.y)<h.y-fitTolerance&&ab(d.z)<h.z-fitTolerance;
}
inline bool sphereOverlap(ProfileBox sphere,ProfileBox b,int form){
 V d=sphere.center-b.center;
 float r=sphere.half.x-fitTolerance;
 if(form==SPHERE)r+=b.half.x;
 else if(prismForm(form)){
  // Nearest point on the triangular cross-section and extrusion axis.
  // In the positive half-plane the edge runs from (0,h) to (h,-h).
  float x=ab(form==PRISM?d.x:d.z),y=d.y,z=ab(form==PRISM?d.z:d.x);
  float h=b.half.y;
  if(y< -h){x=maxv(0.f,x-h);y+=h;}
  else if(2*x+y>h){
   float t=clamp((x+2*(h-y))*.2f,0.f,h);
   x-=t;y-=h-2*t;
  }else x=y=0;
  d={x,y,maxv(0.f,z-h)};
 }else d={maxv(0.f,ab(d.x)-b.half.x),maxv(0.f,ab(d.y)-b.half.y),maxv(0.f,ab(d.z)-b.half.z)};
 return dot(d,d)<r*r;
}
inline bool solidsOverlap(V a,Paint pa,V b,Paint pb){
 auto ea=envelope(a,pa),eb=envelope(b,pb);
 if(!boxesOverlap(ea,eb))return false;
 bool cut=pa.mitre.any()||pb.mitre.any();
 bool angled=cut||pa.turned()||pb.turned()||prismForm(pa.form)||prismForm(pb.form);
 if(!angled&&!pa.member.profile()&&!pb.member.profile()){
  if(pa.form==SPHERE)return sphereOverlap(ea,eb,pb.form);
  if(pb.form==SPHERE)return sphereOverlap(eb,ea,pa.form);
  return true;
 }
 Profile x=orientedBoxes(a,pa),y=orientedBoxes(b,pb);
 FitBasis u(pa.rotation(),pa.form),v(pb.rotation(),pb.form);
 for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++){
  auto p=x.boxes[i],q=y.boxes[j];
  if(cut){
   if(pa.form==SPHERE)return MitreHull::box(pb,q).sphere(p.center,p.half.x);
   if(pb.form==SPHERE)return MitreHull::box(pa,p).sphere(q.center,q.half.x);
   if(MitreHull::box(pa,p).overlap(MitreHull::box(pb,q)))return true;
   continue;
  }
  if(pa.form==SPHERE){
   p.center=rotate(unturn(pb.rotation()),p.center-q.center);
   q.center={};if(sphereOverlap(p,q,pb.form))return true;
  }else if(pb.form==SPHERE){
   q.center=rotate(unturn(pa.rotation()),q.center-p.center);
   p.center={};if(sphereOverlap(q,p,pa.form))return true;
  }else if(angled?orientedOverlap(p,u,q,v):boxesOverlap(p,q))return true;
 }
 return false;
}
inline bool solidsOverlap(const Scene& s,int a,int b){
 return solidsOverlap(s.home[a],s.paint(a),s.home[b],s.paint(b));
}
inline bool faceCentroid(V a,Paint pa,V b,Paint pb,V& point){
 if((pa.form!=CUBOID&&pb.form!=CUBOID)||pa.part||pb.part||
    (pa.form!=CUBOID&&pa.form!=BLOCK)||(pb.form!=CUBOID&&pb.form!=BLOCK))return false;
 if(pa.mitre.any()||pb.mitre.any()){
  JointSite site;if(!mitreSite(a,pa,b,pb,{},site,nullptr))return false;
  point=site.point;return true;
 }
 Profile x=orientedBoxes(a,pa),y=orientedBoxes(b,pb);
 FitBasis frameA(pa.rotation(),pa.form),frameB(pb.rotation(),pb.form);
 V sum={};float area=0;
 for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++){
  const auto& u=x.boxes[i];const auto& v=y.boxes[j];
  if(pa.turned()||pb.turned()){
   V center={};float w=orientedContact(u,frameA,v,frameB,center);
   sum+=center*w;area+=w;continue;
  }
  V l=u.center-u.half,r=u.center+u.half,p=v.center-v.half,q=v.center+v.half;
  V lo={maxv(l.x,p.x),maxv(l.y,p.y),maxv(l.z,p.z)};
  V hi={minv(r.x,q.x),minv(r.y,q.y),minv(r.z,q.z)};
  V t=hi-lo;
  if(t.x<-.001f||t.y<-.001f||t.z<-.001f)continue;
  // Exactly one common plane. Point and line contacts cannot be joined.
  if((t.x<=.00001f)+(t.y<=.00001f)+(t.z<=.00001f)!=1)continue;
  float w=t.x<=.00001f?t.y*t.z:t.y<=.00001f?t.x*t.z:t.x*t.y;
  sum+=(lo+hi)*(.5f*w);area+=w;
 }
 if(area<=0)return false;
 point=sum*(1.f/area);return true;
}
inline bool jointContact(const Scene& s,int a,int b,V& point){
 return faceCentroid(s.home[a],s.paint(a),s.home[b],s.paint(b),point);
}
// 0 selects the face pointing towards the opposite stock. Explicit
// selectors are +X, -X, +Y, -Y, +Z, -Z in local material coordinates.
inline int tetherFace(Paint p,V towards,int face){
 if(face)return face;
 V d=rotate(unturn(p.rotation()),towards);
 int k=1;
 for(int j=2;j<=3;j++)if(ab(component(d,j))>ab(component(d,k)))k=j;
 return 2*k-(component(d,k)>=0);
}
inline byte yawTetherFace(byte face,int turns){
 if(!face)return 0;
 int axis=(face+1)/2*(face%2?1:-1);
 for(int k=0;k<turns;k++)axis=yawAxis(axis);
 return byte(2*axisIndex(axis)-(axis>0));
}
// Coordinates follow the two remaining local axes in X,Y,Z order.
inline int tetherU(int face){return face<=2?2:1;}
inline int tetherV(int face){return face<=4?3:2;}
inline void yawTether(byte& face,TetherPoint& point,int turns){
 for(int i=0;i<turns;i++){
  if(point.manual()){
   int u=point.u(),v=point.v(),p=point.part();
   point=face<=4?TetherPoint::at(10000-v,u,p):TetherPoint::at(v,u,p);
  }
  face=yawTetherFace(face,1);
 }
}
inline ProfileBox tetherBox(Paint p,int part){
 if(p.member.profile()){
  auto g=p.profile();auto b=g.boxes[part];b.center+=g.centroid;return b;
 }
 float h=p.side()*.5f;
 return {{},p.form==BLOCK?V{h,h,h}:p.span*.5f};
}
// A mitred end is a plane whose longitudinal position varies over
// the section. Parameterise even the side faces between both cut ends.
inline void tetherCut(Paint p,V& center,V& half,V local){
 if(!p.mitre.any())return;
 V axis=directionOf(p.member.axis());
 float lo=dot(p.mitre.lo,local),hi=dot(p.mitre.hi,local);
 center+=axis*((lo+hi)*.5f);half+=axis*((hi-lo)*.5f);
}
inline TetherPoint tetherPick(Paint p,int face,int part,V local){
 auto box=tetherBox(p,part);
 tetherCut(p,box.center,box.half,local);
 auto coord=[&](int axis){
  float t=component(local-box.center,axis)/component(box.half,axis);
  return rounded(clamp(5000.f*(1+t),0.f,10000.f));
 };
 return TetherPoint::at(coord(tetherU(face)),coord(tetherV(face)),part);
}
inline V tetherLocal(Paint p,int pick,TetherPoint location){
 int axis=(pick+1)/2;float sign=pick%2?1.f:-1.f;
 if(location.manual()){
  auto b=tetherBox(p,location.part());
  int u=tetherU(pick),v=tetherV(pick);
  auto map=[&](){
   return b.center+directionOf(axis)*(sign*component(b.half,axis))+
    directionOf(u)*((location.u()-5000)*.0002f*component(b.half,u))+
    directionOf(v)*((location.v()-5000)*.0002f*component(b.half,v));
  };
  if(p.mitre.any())tetherCut(p,b.center,b.half,map());
  return map();
 }
 V point=directionOf(axis)*(sign*.5f*p.side());
 if(p.member.profile()){
  // Use the nearest exposed flange or web instead of the hollow centre.
  Profile g=p.profile();float best=-1.e20f,offset=1.e20f;
  for(int t=0;t<g.count;t++){
   auto b=g.boxes[t];
   V q=b.center;
   for(int j=1;j<=3;j++){
    float h=component(b.half,j);
    q+=directionOf(j)*(j==axis?sign*h:clamp(-component(b.center,j),-h,h));
   }
   float x=sign*component(q,axis),r=dot(q,q);
   if(x>best+fitTolerance||(ab(x-best)<=fitTolerance&&r<offset)){point=q;best=x;offset=r;}
  }
 }else if(p.form==CUBOID){
  point={};
  for(int i=0;i<8;i++)if(bool(i&(1<<(axis-1)))==(sign>0))point+=p.corner(i)*.25f;
 }
 return point;
}
inline bool tetherEnds(V a,Paint pa,V b,Paint pb,Connection c,V& x,V& y){
 if(!tetherJoint(c.kind)||!c.validFastener()||pa.part||pb.part||
    (pa.form!=BLOCK&&pa.form!=CUBOID)||(pb.form!=BLOCK&&pb.form!=CUBOID))return false;
 V ca=pa.stock(a),cb=pb.stock(b);
 auto valid=[](Paint p,TetherPoint t){return t.part()<(p.member.profile()?p.profile().count:1);};
 if(!valid(pa,c.pointA)||!valid(pb,c.pointB))return false;
 x=ca+rotate(pa.rotation(),tetherLocal(pa,tetherFace(pa,cb-ca,c.u),c.pointA));
 y=cb+rotate(pb.rotation(),tetherLocal(pb,tetherFace(pb,ca-cb,c.v),c.pointB));
 return len(y-x)>fitTolerance;
}
inline bool tetherEnds(const Scene& s,Connection c,V& x,V& y){
 return c.a>=0&&c.a<s.n&&c.b>=0&&c.b<s.n&&c.a!=c.b&&
  tetherEnds(s.home[c.a],s.paint(c.a),s.home[c.b],s.paint(c.b),c,x,y);
}
// Canonicalise both ends in local coordinates. Shared edges and the
// automatic centre alias the same physical site, independent of order.
struct TetherSite {
 struct End {
  int x,y,z;
  bool operator==(const End&)const=default;
  u32 hash()const{return hash32(x)^hash32(31u*y)^hash32(101u*z);}
 };
 End a,b;
 bool operator==(const TetherSite&)const=default;
 u32 hash()const{return hash32(a.hash())^b.hash();}
};
inline TetherSite tetherSiteKey(const Scene& s,Connection c){
 Paint pa=s.paint(c.a),pb=s.paint(c.b);
 V d=pb.stock(s.home[c.b])-pa.stock(s.home[c.a]);
 auto end=[](Paint p,V toward,int face,TetherPoint point){
  V v=tetherLocal(p,tetherFace(p,toward,face),point);
  auto coord=[&](int a){
   float span=p.form==BLOCK?p.side():component(p.span,a);
   return rounded(component(v,a)*100000.f/span);
  };
  return TetherSite::End{coord(1),coord(2),coord(3)};
 };
 auto a=end(pa,d,c.u,c.pointA),b=end(pb,d*(-1.f),c.v,c.pointB);
 return c.a<c.b?TetherSite{a,b}:TetherSite{b,a};
}
// A fastener must land on material. Work on the actual rectangles of
// each flange/web, so a tube's bore never becomes a fastening surface.
// During subdivision target selects the closest point of a child patch.
inline bool fastenerSite(V a,Paint pa,V b,Paint pb,Connection c,JointSite& site,const V* target=nullptr){
 if(pa.part||pb.part||(pa.form!=CUBOID&&pa.form!=BLOCK)||(pb.form!=CUBOID&&pb.form!=BLOCK))return false;
 if(tetherJoint(c.kind)){
  V x,y;
  if(!tetherEnds(a,pa,b,pb,c,x,y))return false;
  site={(x+y)*.5f,{},{},unit(y-x),0};return true;
 }
 if(pa.mitre.any()||pb.mitre.any())return mitreSite(a,pa,b,pb,c,site,target);
 Profile x=orientedBoxes(a,pa),y=orientedBoxes(b,pb);
 FitBasis fa(pa.rotation(),pa.form),fb(pb.rotation(),pb.form);
 float maxGap=.001f;
 if(pa.form==BLOCK&&pb.form==BLOCK&&!pa.diameter&&!pb.diameter){
  // Standard cubes reserve 600 mm cells around 592 mm solids. Accept
  // that precise face-neighbour spacing even after a rigid group move.
  V d=fa.local(y.boxes[0].center-x.boxes[0].center);
  for(int i=1;i<=3;i++)
   if(len(d-directionOf(i)*component(d,i))<fitTolerance&&ab(ab(component(d,i))-pitch)<fitTolerance)
    maxGap=pitch-blockSide+fitTolerance;
 }
 float total=0,best=-1;
 for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++){
  V center;JointSite part;
  float area=orientedContact(x.boxes[i],fa,y.boxes[j],fb,center,&part,c,target,maxGap);
  if(!area)continue;
  total+=area;
  float metric=target?dot(part.point-*target,part.point-*target):area;
  if(best<0||(target?metric<best:metric>best+fitTolerance*best)){
   best=metric;site=part;
  }
 }
 if(total<=0)return false;
 site.area=total;
 return true;
}
inline bool jointSite(const Scene& s,Connection c,JointSite& site){
 if(c.a<0||c.a>=s.n||c.b<0||c.b>=s.n||c.a==c.b||!c.validFastener())return false;
 if(!fastenerSite(s.home[c.a],s.paint(c.a),s.home[c.b],s.paint(c.b),c,site))return false;
 if(c.kind==WELD)return jointContact(s,c.a,c.b,site.point);
 return true;
}
// Paint::yaw permutes the stock axes instead of storing an additional
// quaternion. Rotate the hinge axis and patch percentages with the stock.
inline void yawFastener(const Scene& s,Connection& c,int turns){
 if(!turns||c.kind==WELD)return;
 if(tetherJoint(c.kind)){
  yawTether(c.u,c.pointA,turns);yawTether(c.v,c.pointB,turns);return;
 }
 JointSite site;
 if(!jointSite(s,c,site))return;
 V n=rotate(unturn(s.rotation(c.a)),site.normal);
 int face=ab(n.x)>.5f?1:ab(n.y)>.5f?2:3;
 Paint p=s.paint(c.a);
 if(p.mitre.any()){
  auto h=MitreHull::box(p,{{},p.span*.5f});
  float best=-1;
  for(int i=0;i<6;i++){
   float d=dot(h.normal[i],site.normal);
   if(d>best){best=d;face=i/2+1;}
  }
 }
 for(int k=0;k<turns;k++)face=axisIndex(yawAxis(face));
 for(int k=0;k<turns;k++){
  if(face==1)c.u=100-c.u;
  if(face==2){byte u=c.u;c.u=100-c.v;c.v=u;}
  if(c.kind==HINGE&&yawAxis(c.axis)<0){
   float low=c.stop.low;c.stop.low=-c.stop.high;c.stop.high=-low;
  }
  face=axisIndex(yawAxis(face));c.axis=axisIndex(yawAxis(c.axis));
 }
}
inline void pruneJoints(Scene& s){
 int n=0;JointSite contact;
 for(int k=0;k<s.jointCount;k++){
  auto j=s.joints[k];
  if(jointSite(s,j,contact))s.joints[n++]=j;
 }
 s.jointCount=n;
}

// Candidate pairs for both map validation and joining a selection. The
// logical grid can miss neighbours after a subcell adjustment. Sweep the
// physical envelopes instead, with enough slack for the weld tolerance.
// Keep this workspace off the stack.
struct SolidSweep {
 ProfileBox boxes[MAX_N];
 float start[MAX_N],end[MAX_N];
 int index[MAX_N],work[MAX_N];
 template<class F> bool pairs(const Scene& s,F visit){
  if(s.n<2)return true;
  V low={100,100,100},high={-100,-100,-100},width={};
  for(int i=0;i<s.n;i++){
   boxes[i]=envelope(s.home[i],s.paint(i));
   V c=boxes[i].center;
   low={minv(low.x,c.x),minv(low.y,c.y),minv(low.z,c.z)};
   high={maxv(high.x,c.x),maxv(high.y,c.y),maxv(high.z,c.z)};
   width+=boxes[i].half;
  }
  // Prefer an axis with lots of room between centres relative to size.
  V span=high-low;
  int axis=1;
  for(int a=2;a<=3;a++)
   if(component(span,a)*component(width,axis)>component(span,axis)*component(width,a))axis=a;
  int* sorted=index;int* next=work;
  constexpr float pad=pitch-blockSide+2*fitTolerance;
  for(int i=0;i<s.n;i++){
   float c=component(boxes[i].center,axis),h=component(boxes[i].half,axis);
   start[i]=c-h;end[i]=c+h+pad;sorted[i]=i;
  }
  // A stable merge keeps ties in scene order across both desktop builds.
  for(int step=1;step<s.n;step*=2){
   for(int a=0;a<s.n;a+=2*step){
    int mid=minv(a+step,s.n),last=minv(a+2*step,s.n),p=a,q=mid;
    for(int k=a;k<last;k++)
     next[k]=q==last||(p<mid&&start[sorted[p]]<=start[sorted[q]])?sorted[p++]:sorted[q++];
   }
   int* tmp=sorted;sorted=next;next=tmp;
  }
  for(int p=0;p<s.n;p++){
   int i=sorted[p];
   for(int q=p+1;q<s.n&&start[sorted[q]]<=end[i];q++){
    int j=sorted[q];
    V d=boxes[i].center-boxes[j].center,h=boxes[i].half+boxes[j].half;
    if(ab(d.x)>h.x+pad||ab(d.y)>h.y+pad||ab(d.z)>h.z+pad)continue;
    if(!visit(minv(i,j),maxv(i,j)))return false;
   }
  }
  return true;
 }
};
