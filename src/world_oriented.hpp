#pragma once

// World-space axes of a box, or of a prism (x across the base, y toward
// the apex, z along the extrusion). The origin is the centre of its stock.
struct FitBasis {
 V x,y,z;
 bool prism;
 FitBasis(Q q,int form):x(rotate(q,directionOf(form==PRISM_X?3:1))),
  y(rotate(q,{0,1,0})),z(rotate(q,directionOf(form==PRISM_X?1:3))),prism(prismForm(form)){}
 V axis(int k)const{return k==0?x:k==1?y:z;}
 V local(V d)const{return {dot(x,d),dot(y,d),dot(z,d)};}
 // The three cross-section vertices in units of half side are (-1,-1),
 // (1,-1) and (0,1). A prism has asymmetric support along tilted axes.
 float reach(V h,V n)const{
  V d=local(n);float dx=ab(d.x)*h.x,dy=d.y*h.y,dz=ab(d.z)*h.z;
  return (prism?maxv(dy,dx-dy):dx+ab(dy))+dz;
 }
 V face(int i)const{
  return !prism?axis(i):i==0?y:i==1?z:x*(i==2?2.f:-2.f)+y;
 }
 V edge(int i)const{
  return !prism?axis(i):i==0?x:i==1?z:x+y*(i==2?2.f:-2.f);
 }
};

inline V fitExtents(Q q,V h){
 auto extent=[](V a){return V{ab(a.x),ab(a.y),ab(a.z)};};
 return extent(rotate(q,{h.x,0,0}))+extent(rotate(q,{0,h.y,0}))+extent(rotate(q,{0,0,h.z}));
}

// World centres, local half-sizes. All sub-boxes use the same orientation.
inline Profile orientedBoxes(V anchor,Paint p){
 Profile parts=p.profile();
 if(parts.count){
  V origin=solidCenter(anchor,p);
  for(int i=0;i<parts.count;i++){
   V& c=parts.boxes[i].center;c=origin+rotate(p.rotation(),c);
  }
 }else{
  V h=p.form==CUBOID?p.span*.5f:V{1,1,1}*(p.side()*.5f);
  parts.boxes[0]={p.form==CUBOID?solidCenter(anchor,p):anchor+p.shift,h};
  parts.count=1;
 }
 return parts;
}

// Separating axes of the two convex pieces. In addition to both sets of
// face normals, skew edges can supply the only separating direction.
inline bool orientedOverlap(ProfileBox a,const FitBasis& u,ProfileBox b,const FitBasis& v){
 V delta=b.center-a.center;
 auto separated=[&](V n){
  float length2=dot(n,n);
  if(length2<1.e-12f)return false;
  float d=dot(delta,n);
  if(d<0){d=-d;n=n*(-1.f);}
  float limit=u.reach(a.half,n)+v.reach(b.half,n*(-1.f));
  return d>=limit-fitTolerance*root(length2);
 };
 int nu=u.prism?4:3,nv=v.prism?4:3;
 for(int i=0;i<nu;i++)if(separated(u.face(i)))return false;
 for(int i=0;i<nv;i++)if(separated(v.face(i)))return false;
 for(int i=0;i<nu;i++)for(int j=0;j<nv;j++)
  if(separated(cross(u.edge(i),v.edge(j))))return false;
 return true;
}

// Intersection of two coplanar rectangles, used by welds and bearing
// surfaces. x and y span A's plane, c and the returned polygon vertices
// are relative to A's centre. r and s are B's two half-edge vectors.
struct FacePatch {
 V p[8];int count;
 V center;float area;
 bool clip(V x,V y,float hx,float hy,V c,V r,V s){
  count=4;center={};area=0;
  p[0]=c-r-s;p[1]=c+r-s;p[2]=c+r+s;p[3]=c-r+s;
  // A convex quad clipped by four planes gains at most four vertices.
  // Four alternating passes write the final polygon back into p.
  V tmp[8];V* src=p;V* dst=tmp;
  for(int k=0;k<4&&count;k++){
   V axis=(k<2?x:y)*(k%2?1.f:-1.f);
   float h=k<2?hx:hy;
   int out=0;
   for(int q=0;q<count;q++){
    V a=src[q],b=src[(q+1)%count];
    float da=h-dot(a,axis),db=h-dot(b,axis);
    bool crossing=(da>0&&db<0)||(da<0&&db>0);
    // At a nearly coincident edge roundoff may break convexity.
    if(out+(da>=0)+crossing>8){count=0;return false;}
    if(da>=0)dst[out++]=a;
    if(crossing)dst[out++]=a+(b-a)*(da/(da-db));
   }
   V* swap=src;src=dst;dst=swap;count=out;
  }
  for(int i=0;i<count;i++)p[i]=x*dot(p[i],x)+y*dot(p[i],y);
  V normal=cross(x,y);float diameter=0;
  for(int k=2;k<count;k++){
   V a=p[k-1]-p[0],b=p[k]-p[0];
   float weight=ab(dot(normal,cross(a,b)))*.5f;
   center+=(p[0]+p[k-1]+p[k])*(weight/3.f);
   area+=weight;
   diameter=maxv(diameter,maxv(dot(a,a),dot(b,b)));
  }
  // Reject point and line contacts including roundoff along long edges.
  if(area<=fitTolerance*root(diameter)){count=0;area=0;center={};return false;}
  center=center*(1.f/area);
  return true;
 }
};

inline float orientedContact(ProfileBox a,const FitBasis& u,ProfileBox b,const FitBasis& v,V& center){
 V delta=b.center-a.center;
 for(int i=0;i<3;i++){
  V normal=u.axis(i);
  float d=dot(delta,normal),ha=component(a.half,i+1);
  for(int j=0;j<3;j++){
   V other=v.axis(j),tilt=cross(normal,other);
   if(dot(tilt,tilt)>1.e-12f)continue;
   float hb=component(b.half,j+1),gap=ab(d)-ha-hb;
   if(gap< -fitTolerance||gap>.001f)continue;
   int t=(i+1)%3,w=(i+2)%3;
   V x=u.axis(t),y=u.axis(w);
   float sign=d<0?-1.f:1.f;
   V c=delta-other*(dot(normal,other)*sign*hb);
   V r=v.axis((j+1)%3)*component(b.half,1+(j+1)%3);
   V s=v.axis((j+2)%3)*component(b.half,1+(j+2)%3);
   FacePatch patch;
   if(!patch.clip(x,y,component(a.half,t+1),component(a.half,w+1),c,r,s))continue;
   center=a.center+patch.center+normal*((ha*sign+d-hb*sign)*.5f);
   return patch.area;
  }
 }
 return 0;
}
