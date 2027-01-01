#pragma once

// The editor lattice indexes objects. Fit and weld tests use the actual solids
// in solver coordinates, including the empty parts of a rolled section.
inline ProfileBox envelope(V anchor,Paint p){
 V center=solidCenter(anchor,p);
 if(p.form==CUBOID)return {center-p.profile().centroid,p.span*.5f};
 // A prism's centre of mass is below its geometric bounding centre.
 return {anchor+p.shift,V{1,1,1}*(blockSide*.5f)};
}
inline Profile occupiedBoxes(V anchor,Paint p){
 Profile parts=p.profile();
 if(!parts.count){parts.boxes[0]=envelope(anchor,p);parts.count=1;}
 else{
  V origin=solidCenter(anchor,p);
  for(int i=0;i<parts.count;i++)parts.boxes[i].center+=origin;
 }
 return parts;
}
inline bool fitsMap(const Scene& s,V anchor,Paint p){
 auto box=envelope(anchor,p);
 V low=position({-40,0,-40},s.phase)-V{1,1,1}*(pitch*.5f);
 V high=low+V{80,64,80}*pitch;
 V a=box.center-box.half-low,b=high-(box.center+box.half);
 return a.x>=-.00001f&&a.y>=-.00001f&&a.z>=-.00001f&&
        b.x>=-.00001f&&b.y>=-.00001f&&b.z>=-.00001f;
}
inline bool fitsMap(const Scene& s,int i){return fitsMap(s,s.home[i],s.paint(i));}
inline bool boxesOverlap(ProfileBox a,ProfileBox b){
 V d=a.center-b.center,h=a.half+b.half;
 return ab(d.x)<h.x-.00001f&&ab(d.y)<h.y-.00001f&&ab(d.z)<h.z-.00001f;
}
inline bool solidsOverlap(V a,Paint pa,V b,Paint pb){
 if(!boxesOverlap(envelope(a,pa),envelope(b,pb)))return false;
 if(!pa.member.profile()&&!pb.member.profile())return true;
 Profile x=occupiedBoxes(a,pa),y=occupiedBoxes(b,pb);
 for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++)
  if(boxesOverlap(x.boxes[i],y.boxes[j]))return true;
 return false;
}
inline bool solidsOverlap(const Scene& s,int a,int b){
 return solidsOverlap(s.home[a],s.paint(a),s.home[b],s.paint(b));
}
inline bool faceCentroid(V a,Paint pa,V b,Paint pb,V& point){
 if((pa.form!=CUBOID&&pb.form!=CUBOID)||pa.part||pb.part||
    (pa.form!=CUBOID&&pa.form!=BLOCK)||(pb.form!=CUBOID&&pb.form!=BLOCK))return false;
 Profile x=occupiedBoxes(a,pa),y=occupiedBoxes(b,pb);
 V sum={};float area=0;
 for(int i=0;i<x.count;i++)for(int j=0;j<y.count;j++){
  const auto& u=x.boxes[i];const auto& v=y.boxes[j];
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
inline void pruneJoints(Scene& s){
 int n=0;V contact;
 for(int k=0;k<s.jointCount;k++){
  auto j=s.joints[k];
  if(jointContact(s,j.a,j.b,contact))s.joints[n++]=j;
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
  constexpr float pad=.00101f;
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
