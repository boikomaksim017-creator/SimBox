#pragma once

// One convex piece of a stock shape. Offsets are world-oriented but
// relative to the stock centre: short cut faces retain their precision
// even far from the map origin. A cut end adds two new edge directions.
struct MitreHull {
 V center,vertex[8],normal[6],edges[6];
 int edgeCount;

 static MitreHull box(const Paint& p,ProfileBox b){
  MitreHull h={};h.center=b.center;
  Q q=p.rotation();FitBasis basis(q,p.form);
  int along=p.mitre.any()?p.member.axis():0;
  for(int k=0;k<8;k++){
   V v={k&1?b.half.x:-b.half.x,k&2?b.half.y:-b.half.y,k&4?b.half.z:-b.half.z};
   if(along)v=p.corner(k);
   else if(k&2){
    if(p.form==PRISM)v.x=0;
    if(p.form==PRISM_X)v.z=0;
   }
   h.vertex[k]=rotate(q,v);
  }
  for(int i=1;i<=3;i++){
   V axis=directionOf(i),n=rotate(q,axis);
   h.normal[2*i-2]=n*(-1.f);h.normal[2*i-1]=n;
   if(i==along){
    h.normal[2*i-2]=rotate(q,unit(p.mitre.lo-axis));
    h.normal[2*i-1]=rotate(q,unit(axis-p.mitre.hi));
   }
   if(along&&i!=along){
    V a=directionOf(along);
    h.edges[h.edgeCount++]=rotate(q,unit(axis+a*component(p.mitre.lo,i)));
    h.edges[h.edgeCount++]=rotate(q,unit(axis+a*component(p.mitre.hi,i)));
   }else h.edges[h.edgeCount++]=n;
  }
  if(basis.prism){
   // Collapsed top edge. The redundant +Y plane is a support plane.
   int i=p.form==PRISM?0:4;
   h.normal[i]=unit(basis.face(3));h.normal[i+1]=unit(basis.face(2));
   h.edgeCount=4;
   for(int e=0;e<4;e++)h.edges[e]=unit(basis.edge(e));
  }
  return h;
 }
 // Faces -X,+X,-Y,+Y,-Z,+Z in outward winding order.
 static int first(int i){return (i&1)<<(i/2);}
 void face(int i,V* out)const{
  int k=first(i),u=1<<((i/2+1)%3),v=1<<((i/2+2)%3);
  out[0]=vertex[k];out[2]=vertex[k|u|v];
  out[1]=vertex[k|(i&1?u:v)];out[3]=vertex[k|(i&1?v:u)];
 }
 bool ray(V origin,V dir,float& distance,V& result)const{
  V eye=origin-center,n={};float near=0,far=distance;
  for(int i=0;i<6;i++){
   float speed=dot(normal[i],dir),gap=dot(normal[i],vertex[first(i)]-eye);
   if(ab(speed)<1.e-7f){if(gap<0)return false;continue;}
   float t=gap/speed;
   if(speed>0)far=minv(far,t);
   else if(t>=near){near=t;n=normal[i];}
   if(near>far)return false;
  }
  if(near>=distance)return false;
  distance=near;result=dot(n,n)>0?n:dir*(-1.f);return true;
 }
 ProfileBox bounds(bool symmetric=false)const{
  V lo=vertex[0],hi=lo;
  for(int i=1;i<8;i++){
   V v=vertex[i];
   lo={minv(lo.x,v.x),minv(lo.y,v.y),minv(lo.z,v.z)};
   hi={maxv(hi.x,v.x),maxv(hi.y,v.y),maxv(hi.z,v.z)};
  }
  if(symmetric)return {center,{maxv(hi.x,-lo.x),maxv(hi.y,-lo.y),maxv(hi.z,-lo.z)}};
  return {center+(hi+lo)*.5f,(hi-lo)*.5f};
 }

 // Axis projections need both minima and maxima. The centre of a
 // compound bevel generally isn't midway between its support planes.
 bool overlap(const MitreHull& other,V* outward=nullptr,float* depth=nullptr)const{
  V delta=other.center-center,best={};float least=1.e9f;
  auto separated=[&](V n){
   float l2=dot(n,n);if(l2<1.e-12f)return false;
   n=n*(1.f/root(l2));
   float a=dot(vertex[0],n),b=dot(other.vertex[0],n),lo=a,hi=b;
   for(int k=1;k<8;k++){
    float u=dot(vertex[k],n),v=dot(other.vertex[k],n);
    a=maxv(a,u);lo=minv(lo,u);b=minv(b,v);hi=maxv(hi,v);
   }
   float d=dot(delta,n),plus=(a-b)-d,minus=(hi-lo)+d;
   if(minv(plus,minus)<=fitTolerance)return true;
   if(plus<least){least=plus;best=n;}
   if(minus<least){least=minus;best=n*(-1.f);}
   return false;
  };
  for(int i=0;i<6;i++)if(separated(normal[i])||separated(other.normal[i]))return false;
  for(int i=0;i<edgeCount;i++)for(int j=0;j<other.edgeCount;j++)
   if(separated(cross(edges[i],other.edges[j])))return false;
  if(outward)*outward=best;
  if(depth)*depth=least;
  return true;
 }

 // The closest feature is either a face interior or a finite edge
 // (including its two vertices). Test the cut plane, not an enlarged box.
 bool sphere(V pos,float radius,V* outward=nullptr,float* depth=nullptr)const{
  V p=pos-center;float distance=-1.e9f;int nearest=0;
  for(int i=0;i<6;i++){
   float d=dot(p-vertex[first(i)],normal[i]);
   if(d>=radius-fitTolerance)return false;
   if(d>distance){distance=d;nearest=i;}
  }
  V n=normal[nearest],q=p-n*distance;
  if(distance>0)for(int i=0;i<6;i++)if(dot(q-vertex[first(i)],normal[i])>fitTolerance){
   float best=1.e18f;
   for(int k=0;k<8;k++)for(int mask=1;mask<=4;mask*=2)if(!(k&mask)){
    V a=vertex[k],e=vertex[k|mask]-a;
    float w=dot(e,e);if(w<1.e-16f)continue;
    V v=p-a-e*clamp(dot(p-a,e)/w,0.f,1.f);
    if(dot(v,v)<best){best=dot(v,v);n=v;}
   }
   distance=root(best);if(distance>=radius-fitTolerance)return false;
   n=unit(n);break;
  }
  if(outward)*outward=n;
  if(depth)*depth=radius-distance;
  return true;
 }
};

// A side of a twice-cut beam can be a trapezoid. Clip the two actual
// convex quadrilaterals, retaining FacePatch's sampling for bolts.
inline bool mitrePatch(const MitreHull& a,int i,const MitreHull& b,int j,
                       V& origin,V u,V v,FacePatch& patch){
 V n=a.normal[i],m=b.normal[j],tilt=cross(n,m);
 if(dot(n,m)>=0||dot(tilt,tilt)>4.e-12f)return false;
 V delta=b.center-a.center;
 float ha=dot(a.vertex[a.first(i)],n),hb=dot(b.vertex[b.first(j)],m);
 float gap=(dot(delta,n)-ha)-hb;
 if(gap< -fitTolerance||gap>.001f)return false;
 V offset=n*(ha+.5f*gap);
 origin=a.center+offset;
 V bounds[4],tmp[8];a.face(i,bounds);b.face(j,patch.p);
 for(int k=0;k<4;k++){
  bounds[k]=bounds[k]-offset;
  patch.p[k]+=delta-offset;
 }
 patch.count=4;patch.area=0;patch.center={};
 V* src=patch.p;V* dst=tmp;
 for(int k=0;k<4&&patch.count;k++){
  V p=bounds[k],axis=cross(n,bounds[(k+1)%4]-p);
  int out=0;
  for(int q=0;q<patch.count;q++){
   V x=src[q],y=src[(q+1)%patch.count];
   float dx=dot(x-p,axis),dy=dot(y-p,axis);
   bool crossing=(dx>0&&dy<0)||(dx<0&&dy>0);
   if(out+(dx>=0)+crossing>8)return false;
   if(dx>=0)dst[out++]=x;
   if(crossing)dst[out++]=x+(y-x)*(dx/(dx-dy));
  }
  V* swap=src;src=dst;dst=swap;patch.count=out;
 }
 return patch.finish(u,v);
}

inline bool mitreSite(V a,const Paint& pa,V b,const Paint& pb,Connection link,JointSite& site,const V* target){
 Profile x=orientedBoxes(a,pa),y=orientedBoxes(b,pb);
 FitBasis basis(pa.rotation(),pa.form);
 V sum={};float area=0,best=-1;
 for(int t=0;t<x.count;t++)for(int w=0;w<y.count;w++){
  auto h=MitreHull::box(pa,x.boxes[t]),g=MitreHull::box(pb,y.boxes[w]);
  for(int i=0;i<6;i++){
   // Rotate the stock face's U,V to its new normal without twisting
   // the coordinate grid when the bevel passes through 45 degrees.
   V n=h.normal[i],old=basis.axis(i/2)*(i&1?1.f:-1.f);
   auto turn=[&](V d){return d-(old+n)*(dot(n,d)/(1.f+dot(old,n)));};
   V u=turn(i/2==0?basis.z:basis.x),v=turn(i/2==1?basis.z:basis.y);
   for(int j=0;j<6;j++){
    FacePatch patch;V origin;
    if(!mitrePatch(h,i,g,j,origin,u,v,patch))continue;
    V local=target?*target-origin:V{};
    V point=origin+(pointJoint(link.kind)?patch.sample(u,v,link.u,link.v,target?&local:nullptr):patch.center);
    float metric=target?dot(point-*target,point-*target):patch.area;
    if(best<0||(target?metric<best:metric>best+fitTolerance*best)){
     best=metric;site={point,u,v,n,patch.area};
    }
    sum+=(origin+patch.center)*patch.area;area+=patch.area;
   }
  }
 }
 if(area<=0)return false;
 site.area=area;
 if(link.kind==WELD)site.point=sum*(1.f/area);
 return true;
}
