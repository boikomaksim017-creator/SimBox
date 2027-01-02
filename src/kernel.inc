static const char kernelText[]=R"SIMBOX(
// The same Jacobi pass runs on CPU, OpenCL and CUDA. No shared floating-point writes.
#if defined(__OPENCL_VERSION__) || defined(__OPENCL_C_VERSION__)
// Match -ffp-contract=off on CPU. Small changes in a contact impulse can
// change which face crosses its failure threshold many steps later.
#pragma OPENCL FP_CONTRACT OFF
#define FUNC inline
#define MEM __global
#define KERNEL __kernel
#define INDEX ((int)get_global_id(0))
#elif defined(__CUDACC__)
#define FUNC __device__ __forceinline__
#define MEM
#define KERNEL extern "C" __global__
#define INDEX (int)(blockIdx.x * blockDim.x + threadIdx.x)
#else
#define FUNC inline
#define MEM
#define HOSTCONTACT
#endif
// Scalar members keep the same layout in OpenCL, CUDA and C++.
typedef struct {float x,y,z;} Axis;
typedef struct {
 float x,y,z,vx,vy,vz,hit;
 int live,part,pinned;
 Axis axis[3],omega;
 int struck,form;
 float strike,kg,mu,bounce,normalImpulse;
 Axis radii; // form 4: local half-lengths
 float cellScale;
 // Each solid section is one body. Its disjoint rectangular parts have no separate
 // velocities. Offsets and tensor coefficients are in body coordinates.
 int sections;
 Axis centers[4],sizes[4],diagonal,offDiagonal;
 // One-based neighbours across intact material. These faces transmit
 // bending and shear through the section solver, not a second contact.
 unsigned short adjacent[8];
} Particle;
FUNC int sameSeam(const Particle* a,int j){
 if(!a->adjacent[0])return 0;
 for(int k=0;k<8;k++)if(a->adjacent[k]==j+1)return 1;
 return 0;
}
#define RECT_FORM 4
#define MITRE_FORM 5
#define BUCKETS 16384
FUNC int cellcoord(float x){float v=x*.96f;return (int)v-(v<(int)v);}
FUNC int bodyCell(float x,const Particle* a){return cellcoord(x*(a->cellScale>0.f?a->cellScale:1.f));}
FUNC int bucket(int x,int y,int z){
 return (int)(((unsigned)x*73856093u ^ (unsigned)y*19349663u ^ (unsigned)z*83492791u)&(BUCKETS-1));
}
FUNC Axis ax(float x,float y,float z){Axis a={x,y,z};return a;}
FUNC Axis plus3(Axis a,Axis b){return ax(a.x+b.x,a.y+b.y,a.z+b.z);}
FUNC Axis minus3(Axis a,Axis b){return ax(a.x-b.x,a.y-b.y,a.z-b.z);}
FUNC Axis mul3(Axis a,float k){return ax(a.x*k,a.y*k,a.z*k);}
FUNC float product(Axis a,Axis b){return a.x*b.x+a.y*b.y+a.z*b.z;}
FUNC Axis cross3(Axis a,Axis b){return ax(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
FUNC float mag1(float a){return a<0.f?-a:a;}
FUNC float lesser(float a,float b){return a<b?a:b;}
FUNC float invlen(float s){return 1.f/(float)sqrt(s);}
FUNC float extent3(const Axis* axes,Axis n){
 return .296f*(mag1(product(n,axes[0]))+mag1(product(n,axes[1]))+mag1(product(n,axes[2])));
}
// Minimum translation on the face normals and the nine possible edge normals.
FUNC int separating3(const Axis* a,const Axis* b,Axis d,Axis* normal,float* depth,float skin){
 float best=2.f; Axis n=ax(0,1,0);
 for(int k=0;k<15;k++){
  Axis v;
  if(k<3)v=a[k];
  else if(k<6)v=b[k-3];
  else{
   v=cross3(a[(k-6)/3],b[(k-6)%3]);
   float s=product(v,v);if(s<1.e-6f)continue;
   v=mul3(v,invlen(s));
  }
  float dist=product(v,d);
  float separation=(k<3?.296f:extent3(a,v))+(k>=3&&k<6?.296f:extent3(b,v))-mag1(dist);
  if(separation<=-skin)return 0;
  if(separation<best-(k>=6?.0005f:0.f)){
   best=separation;n=dist<0?mul3(v,-1):v;
  }
 }
 *depth=best;*normal=n;return 1;
}
FUNC int overlap3(const Axis* a,const Axis* b,Axis d,Axis* normal,float* depth){
 return separating3(a,b,d,normal,depth,0.f);
}
// Use a feature centre for face and edge contacts instead of an arbitrary corner.
FUNC Axis feature3(const Axis* axes,Axis direction,Axis target){
 Axis r=ax(0,0,0);
 for(int k=0;k<3;k++){
  float t=product(direction,axes[k]),m=product(target,axes[k]);
  float s=mag1(t)<.035f?(m<-.296f?-.296f:lesser(m,.296f)):(t>0?.296f:-.296f);
  r=plus3(r,mul3(axes[k],s));
 }
 return r;
}
// Free solids use the same local coordinates as the renderer and projectile
// sweep. The origin of a triangular prism is its centroid, 1/3 above base.
// Shared by host and accelerator. Legacy unit particles may have zero radii.
FUNC float primitiveHalf(const Particle* a){return a->radii.x>0.f?a->radii.x:.296f;}
FUNC float boundingRadius(const Particle* a){
 if(a->form==MITRE_FORM)return a->sizes[2].x;
 if(a->form==RECT_FORM)return (float)sqrt(product(a->radii,a->radii));
 if(!a->form)return .52f;
 return primitiveHalf(a)*(a->form==1?1.f:1.76f);
}
FUNC Axis prismAxis(const Particle* a,int k){return a->axis[a->form==3?2-k:k];}
FUNC Axis prismVertex(const Particle* a,int k){
 float h=primitiveHalf(a),x=k==0?-h:k==1?h:0.f,y=k==2?4.f*h/3.f:-2.f*h/3.f;
 return plus3(mul3(prismAxis(a,0),x),mul3(prismAxis(a,1),y));
}
FUNC float boxSize(const Particle* a,int k){
 return a->form==RECT_FORM?(k==0?a->radii.x:k==1?a->radii.y:a->radii.z):.296f;
}
FUNC Axis boxFeature(const Particle* a,Axis direction,Axis target){
 Axis r=ax(0,0,0);
 for(int k=0;k<3;k++){
  float t=product(direction,a->axis[k]),m=product(target,a->axis[k]),h=boxSize(a,k);
  float s=mag1(t)<.035f?(m< -h?-h:lesser(m,h)):(t>0?h:-h);
  r=plus3(r,mul3(a->axis[k],s));
 }
 return r;
}
FUNC int candidate(const Particle* a,const Particle* b,Axis d){
 if(!a->form&&!b->form)return product(d,d)<=1.052f;
 float r=boundingRadius(a)+boundingRadius(b)+.026f;
 return product(d,d)<=r*r;
}
// MITRE_FORM uses the spare profile slots of a solid beam. centers holds the
// two slopes, centroid offset and longitudinal unit vector. sizes holds the
// two transverse unit vectors and the enclosing radius. No host/device ABI
// change. Work in the stock frame for the support of each oblique end.
FUNC Axis worldAxis3(const Particle* a,Axis localVector){
 return plus3(plus3(mul3(a->axis[0],localVector.x),mul3(a->axis[1],localVector.y)),mul3(a->axis[2],localVector.z));
}
FUNC Axis stockDir(const Particle* a,Axis d){
 return ax(product(d,a->axis[0]),product(d,a->axis[1]),product(d,a->axis[2]));
}
FUNC Axis mitreVertex(const Particle* a,int k){
 Axis u=a->centers[3],v=a->sizes[0],w=a->sizes[1];
 Axis p=plus3(mul3(v,(k&2?1.f:-1.f)*product(v,a->radii)),mul3(w,(k&4?1.f:-1.f)*product(w,a->radii)));
 return plus3(p,mul3(u,(k&1?1.f:-1.f)*product(u,a->radii)+product(p,a->centers[k&1])));
}
FUNC float mitreReach(const Particle* a,Axis d){
 Axis u=a->centers[3],v=a->sizes[0],w=a->sizes[1];
 float t=product(u,d);
 Axis m=plus3(d,mul3(a->centers[t>0.f?1:0],t));
 return mag1(t)*product(u,a->radii)+mag1(product(v,m))*product(v,a->radii)
        +mag1(product(w,m))*product(w,a->radii)-product(a->centers[2],d);
}
FUNC Axis mitreNormal(const Particle* a,int k){
 if(k>=2)return mul3(a->sizes[(k>>1)-1],k&1?1.f:-1.f);
 return mul3(minus3(a->centers[3],a->centers[k]),k?1.f:-1.f);
}
FUNC float mitreGap(const Particle* a,Axis p,int k){
 Axis n=mitreNormal(a,k);
 return product(n,p)-product(a->radii,k<2?a->centers[3]:a->sizes[(k>>1)-1]);
}
FUNC int mitreInside(const Particle* a,Axis p,float tol){
 for(int i=0;i<6;i++)if(mitreGap(a,p,i)>tol)return 0;
 return 1;
}
// Orthogonal projection onto a valid face, otherwise onto an edge or
// corner. Used for sphere contacts and radial impulse arms.
FUNC Axis closestMitre(const Particle* a,Axis target){
 Axis p=plus3(stockDir(a,target),a->centers[2]);
 if(mitreInside(a,p,0.f))return target;
 Axis nearest=p;float best=1.e30f;
 for(int k=0;k<6;k++){
  Axis n=mitreNormal(a,k);float gap=mitreGap(a,p,k);
  if(gap<=0.f)continue;
  Axis q=minus3(p,mul3(n,gap/product(n,n)));
  if(mitreInside(a,q,.000002f))return worldAxis3(a,minus3(q,a->centers[2]));
 }
 for(int j=0;j<8;j++)for(int k=1;k<=4;k<<=1)if(!(j&k)){
  Axis v=mitreVertex(a,j),u=minus3(mitreVertex(a,j|k),v);
  if(product(u,u)<1.e-16f)continue; // zero edge at a wedge tip
  float t=product(minus3(p,v),u)/product(u,u);
  Axis q=plus3(v,mul3(u,t<0.f?0.f:lesser(1.f,t))),d=minus3(p,q);
  float sq=product(d,d);if(sq<best){best=sq;nearest=q;}
 }
 return worldAxis3(a,minus3(nearest,a->centers[2]));
}
FUNC Axis mitreFeature(const Particle* a,Axis dir,Axis target){
 Axis d=stockDir(a,dir),p=plus3(stockDir(a,target),a->centers[2]);
 float best=mitreReach(a,d)+product(a->centers[2],d);
 Axis q=plus3(p,mul3(d,best-product(p,d)));
 if(mitreInside(a,q,.000002f))return worldAxis3(a,minus3(q,a->centers[2]));
 Axis sum=ax(0,0,0);int count=0;float highest=-1.e30f;
 for(int k=0;k<8;k++){
  Axis corner=mitreVertex(a,k);float value=product(corner,d);
  if(value>highest+.00001f){highest=value;sum=corner;count=1;}
  else if(value>highest-.00001f){sum=plus3(sum,corner);count++;}
 }
 return worldAxis3(a,minus3(mul3(sum,1.f/count),a->centers[2]));
}
FUNC float reach(const Particle* a,Axis dir){
 if(a->form==MITRE_FORM)return mitreReach(a,stockDir(a,dir));
 if(a->form==RECT_FORM){
  float r=0.f;
  for(int k=0;k<3;k++)r+=boxSize(a,k)*mag1(product(dir,a->axis[k]));
  return r;
 }
 if(!a->form)return extent3(a->axis,dir);
 if(a->form==1)return primitiveHalf(a);
 float m=-1.f;
 for(int k=0;k<3;k++){float q=product(prismVertex(a,k),dir);if(q>m)m=q;}
 return m+primitiveHalf(a)*mag1(product(dir,prismAxis(a,2)));
}
FUNC Axis supportPoint(const Particle* a,Axis dir,Axis target){
 if(a->form==MITRE_FORM)return mitreFeature(a,dir,target);
 if(a->form==RECT_FORM)return boxFeature(a,dir,target);
 if(!a->form)return feature3(a->axis,dir,target);
 float h=primitiveHalf(a);
 if(a->form==1)return mul3(dir,h);
 Axis z=prismAxis(a,2),sum=ax(0,0,0);
 float dz=product(dir,z),count=0.f,best=reach(a,dir)-h*mag1(dz);
 for(int k=0;k<3;k++){
  Axis v=prismVertex(a,k);
  if(product(v,dir)>=best-.0001f){sum=plus3(sum,v);count+=1.f;}
 }
 float tz=product(target,z);
 return plus3(mul3(sum,1.f/count),mul3(z,mag1(dz)<.0001f?(tz< -h?-h:lesser(tz,h)):(dz>0?h:-h)));
}
FUNC Axis shapeAxis(const Particle* a,int k,int edge){
 if(a->form==MITRE_FORM){
  Axis u=a->centers[3];
  if(!edge)return worldAxis3(a,k<2?minus3(u,a->centers[k]):a->sizes[k&1]);
  if(!k)return worldAxis3(a,u);
  Axis t=a->sizes[(k-1)&1];
  return worldAxis3(a,plus3(t,mul3(u,product(t,a->centers[(k-1)>>1]))));
 }
 if(!a->form||a->form==RECT_FORM)return a->axis[k];
 if(k<2)return prismAxis(a,k==0?(edge?0:1):2);
 float sign=k==2?1.f:-1.f;
 return plus3(mul3(prismAxis(a,0),sign*(edge?1.f:2.f)),mul3(prismAxis(a,1),edge?2.f:1.f));
}
FUNC Axis closestPrimitive(const Particle* a,Axis p){
 if(a->form==MITRE_FORM)return closestMitre(a,p);
 if(a->form==RECT_FORM)return boxFeature(a,ax(0,0,0),p);
 if(!a->form)return feature3(a->axis,ax(0,0,0),p);
 Axis z=prismAxis(a,2);float t=product(z,p),h=primitiveHalf(a);
 Axis d=minus3(p,mul3(z,t)),best=d;
 if(product(d,prismAxis(a,1))< -2.f*h/3.f ||
    2.f*mag1(product(d,prismAxis(a,0)))+product(d,prismAxis(a,1))>4.f*h/3.f){
  float value=1.e20f;
  for(int j=0;j<3;j++){
   Axis v=prismVertex(a,j),u=minus3(prismVertex(a,(j+1)%3),v);
   float f=product(minus3(d,v),u)/product(u,u);
   Axis q=plus3(v,mul3(u,f<0.f?0.f:lesser(1.f,f))),delta=minus3(d,q);
   if(product(delta,delta)<value){value=product(delta,delta);best=q;}
  }
 }
 return plus3(best,mul3(z,t< -h?-h:lesser(t,h)));
}
FUNC Axis closestSolid(const Particle* a,Axis p){
 if(!a->sections)return closestPrimitive(a,p);
 Particle part=*a;part.sections=0;
 float best=1.e30f;Axis q=ax(0,0,0);
 for(int i=0;i<a->sections;i++){
  Axis offset=worldAxis3(a,a->centers[i]);part.radii=a->sizes[i];
  Axis v=plus3(offset,closestPrimitive(&part,minus3(p,offset))),d=minus3(p,v);
  float r=product(d,d);if(r<best){best=r;q=v;}
 }
 return q;
}
// In the flat case average the co-planar support points. A hollow
// section resting on two walls must not tip toward an arbitrary one.
FUNC float floorReach(const Particle* a,Axis* at){
 Axis down=ax(0,-1,0),zero=ax(0,0,0);
 if(!a->sections){*at=supportPoint(a,down,zero);return reach(a,down);}
 Particle part=*a;part.sections=0;
 float best=-1.e6f,count=0.f;Axis total=zero;
 for(int k=0;k<a->sections;k++){
  Axis offset=worldAxis3(a,a->centers[k]);part.radii=a->sizes[k];
  float h=reach(&part,down)-offset.y;
  if(h<best-.00001f)continue;
  if(h>best+.00001f){total=zero;count=0.f;}
  if(h>best)best=h;
  total=plus3(total,plus3(offset,supportPoint(&part,down,mul3(offset,-1.f))));count+=1.f;
 }
 *at=mul3(total,1.f/count);ret)SIMBOX"
R"SIMBOX(urn best;
}
FUNC int primitiveContact(const Particle* a,const Particle* b,Axis d,Axis* normal,float* depth,float skin){
 if(!a->form&&!b->form)return separating3(a->axis,b->axis,d,normal,depth,skin);
 if(a->form==1||b->form==1){
  Axis delta=d;
  if(b->form!=1)delta=minus3(d,closestPrimitive(b,d));
  if(a->form!=1)delta=plus3(d,closestPrimitive(a,mul3(d,-1.f)));
  float r=(a->form==1?primitiveHalf(a):0.f)+(b->form==1?primitiveHalf(b):0.f),sq=product(delta,delta);
  if(sq>=(r+skin)*(r+skin))return 0;
  if(sq>1.e-12f){*normal=mul3(delta,invlen(sq));*depth=r-(float)sqrt(sq);return 1;}
  if(a->form==b->form){*normal=ax(0,1,0);*depth=r;return 1;}
 }
 // Facet normals and edge cross-products. Test both translation signs
 // separately because a triangle is not centrally symmetric.
 int na=a->form==MITRE_FORM?5:a->form==1?0:(a->form==2||a->form==3)?4:3;
 int nb=b->form==MITRE_FORM?5:b->form==1?0:(b->form==2||b->form==3)?4:3;
 *depth=1.e6f;
 for(int k=0;k<na+nb+na*nb;k++){
  int pair=k-na-nb;
  Axis v=k<na?shapeAxis(a,k,0):k<na+nb?shapeAxis(b,k-na,0):
   cross3(shapeAxis(a,pair/nb,1),shapeAxis(b,pair%nb,1));
  float sq=product(v,v);if(sq<1.e-7f)continue;
  v=mul3(v,invlen(sq));
  for(int sign=0;sign<2;sign++){
   Axis opposite=mul3(v,-1.f);
   float h=reach(a,opposite)+reach(b,v)-product(v,d);
   if(h<=-skin)return 0;
   if(h<*depth-.000001f){*depth=h;*normal=v;}
   v=opposite;
  }
 }
 return 1;
}
FUNC Axis contactArm(const Particle* a,const Particle* b,Axis d,Axis n,Axis ca,Axis cb){
 // In each tangent direction prefer the centre of mass of the narrower
 // support when it lies within the overlap. Otherwise even a centred
 // beam loads the rim of a column and an open channel tips by itself.
 if(a->form==RECT_FORM&&b->form==RECT_FORM){
  Axis mid=ax(0,0,0);int aligned=1;
  for(int k=0;k<3;k++){
   Axis u=a->axis[k];
   if(mag1(product(u,b->axis[k]))<.99999f){aligned=0;break;}
   float ha=boxSize(a,k),hb=boxSize(b,k),offset=product(d,u);
   float lo=-lesser(ha,hb+offset),hi=lesser(ha,hb-offset);
   float t=ha<hb?-product(ca,u):-offset-product(cb,u);
   if(ha==hb||t<lo||t>hi||mag1(product(n,u))>.5f)t=.5f*(lo+hi);
   mid=plus3(mid,mul3(u,t));
  }
  if(aligned)return mid;
 }
 Axis ra=supportPoint(a,mul3(n,-1),mul3(d,-.5f));
 Axis rb=supportPoint(b,n,mul3(d,.5f));
 // On a wide face clamp the common point to the smaller support
 // too. Averaging the two face centres can put it outside the overlap.
 if((a->form>=RECT_FORM||b->form>=RECT_FORM)&&a->form!=1&&b->form!=1){
  ra=supportPoint(a,mul3(n,-1),minus3(rb,d));
  rb=supportPoint(b,n,plus3(ra,d));
 }
 if(a->form==1)rb=plus3(ra,d);
 else if(b->form==1)ra=minus3(rb,d);
 // Use one point on both bodies to keep angular impulses consistent.
 return mul3(plus3(ra,minus3(rb,d)),.5f);
}
// Use the deepest overlapping pair for the separation plane. A coincident
// pair of coplanar flanges shares one resultant impulse.
FUNC int memberContact(const Particle* a,const Particle* b,Axis d,Axis* normal,float* depth,float skin,Axis* arm){
 if(!a->sections&&!b->sections){
  if(!primitiveContact(a,b,d,normal,depth,skin))return 0;
  if(arm)*arm=contactArm(a,b,d,*normal,ax(0,0,0),ax(0,0,0));
  return 1;
 }
 Particle pa=*a,pb=*b;pa.sections=pb.sections=0;
 int na=a->sections?a->sections:1,nb=b->sections?b->sections:1;
 float best=-1.e6f,count=0.f;Axis sum=ax(0,0,0),n=sum;
 for(int i=0;i<na;i++){
  Axis ca=ax(0,0,0);
  if(a->sections){ca=worldAxis3(a,a->centers[i]);pa.radii=a->sizes[i];}
  for(int j=0;j<nb;j++){
   Axis cb=ax(0,0,0);
   if(b->sections){cb=worldAxis3(b,b->centers[j]);pb.radii=b->sizes[j];}
   Axis delta=plus3(d,minus3(ca,cb)),q;float h;
   if(!primitiveContact(&pa,&pb,delta,&q,&h,skin)||h<best-.000001f)continue;
   if(h>best+.000001f){best=h;n=q;count=0.f;sum=ax(0,0,0);}
   if(product(q,n)<.9999f)continue;
   if(arm)sum=plus3(sum,plus3(ca,contactArm(&pa,&pb,delta,n,ca,cb)));
   count+=1.f;
  }
 }
 if(count==0.f)return 0;
 *depth=best;*normal=n;
 if(arm)*arm=mul3(sum,1.f/count);
 return 1;
}
FUNC int solidContact(const Particle* a,const Particle* b,Axis d,Axis* normal,float* depth,float skin){
 return memberContact(a,b,d,normal,depth,skin,0);
}
// Inverse principal inertia times mass, transformed to world coordinates.
FUNC Axis inverseTurn(const Particle* a,Axis v){
 if(a->sections||a->form==MITRE_FORM){
  Axis p=a->diagonal,q=a->offDiagonal;
  Axis x=ax(p.x,q.x,q.y),y=ax(q.x,p.y,q.z),z=ax(q.y,q.z,p.z);
  Axis rhs=ax(product(v,a->axis[0]),product(v,a->axis[1]),product(v,a->axis[2]));
  Axis u=cross3(y,z);
  Axis solution=ax(product(u,rhs),product(cross3(z,x),rhs),product(cross3(x,y),rhs));
  return worldAxis3(a,mul3(solution,1.f/product(x,u)));
 }
 if(a->form==RECT_FORM){
  Axis sum=ax(0,0,0);
  for(int k=0;k<3;k++){
   float u=boxSize(a,(k+1)%3),w=boxSize(a,(k+2)%3);
   sum=plus3(sum,mul3(a->axis[k],3.f*product(v,a->axis[k])/(u*u+w*w)));
  }
  return sum;
 }
 if(!a->form)return mul3(v,17.12f);
 float h=primitiveHalf(a);
 if(a->form==1)return mul3(v,h==.296f?28.5336f:2.5f/(h*h));
 Axis x=prismAxis(a,0),y=prismAxis(a,1),z=prismAxis(a,2);
 return mul3(plus3(plus3(mul3(x,7.2f*product(v,x)),mul3(y,8.f*product(v,y))),
  mul3(z,(72.f/7.f)*product(v,z))),1.f/(4.f*h*h));
}
FUNC float spinMass(const Particle* a,Axis v){
 return a->form?product(v,inverseTurn(a,v)):17.12f*product(v,v);
}
FUNC void contact(int i,MEM const Particle* state,MEM Particle* out,MEM const int* grid,
                  float bounce,float friction,float dt){
 Particle a=state[i];
 // Bonded neighbours, including pairs in the same moving assembly, can
 // still collide. Only foundation constraints have zero inverse mass.
 if(a.pinned){out[i]=a;return;}
 int ix=bodyCell(a.x,&a),iy=bodyCell(a.y,&a),iz=bodyCell(a.z,&a);
 Axis dp=ax(0,0,0),dv=dp,dw=dp,v=ax(a.vx,a.vy,a.vz);
 float normalSum=0;int touches=0;
 for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++){
  for(int j=grid[bucket(x,y,z)];j!=-1;j=grid[BUCKETS+j]){
   if(j==i||sameSeam(&a,j))continue;
   Particle b=state[j];
   Axis d=ax(a.x-b.x,a.y-b.y,a.z-b.z);
   if(!candidate(&a,&b,d))continue;
   if(bodyCell(b.x,&b)!=x||bodyCell(b.y,&b)!=y||bodyCell(b.z,&b)!=z)continue;
   Axis n,ra;float depth;
   if(!memberContact(&a,&b,d,&n,&depth,0.f,&ra))continue;
   float share=!b.pinned?b.kg/(a.kg+b.kg):1.f;
   dp=plus3(dp,mul3(n,.75f*share*depth));
   Axis rb=plus3(ra,d);
   Axis va=plus3(v,cross3(a.omega,ra));
   Axis vb=plus3(ax(b.vx,b.vy,b.vz),cross3(b.omega,rb));
   Axis rel=minus3(va,vb);float vn=product(rel,n);
   if(vn<0){
    Axis ar=cross3(ra,n),br=cross3(rb,n);
    float effective=1.f+spinMass(&a,ar);
    // jn is impulse divided by the receiving block mass.
    if(!b.pinned)effective+=(a.kg/b.kg)*(1.f+spinMass(&b,br));
    // Global controls scale the per-material coefficients. The symmetric
    // pair rule gives identical impulses in both Jacobi work items.
    float pairBounce=lesser(1.f,bounce*((a.bounce+b.bounce)/.48f));
    float pairFriction=friction*((a.mu+b.mu)/1.16f);
    float jn=-vn*(1.f+(vn<-.85f?pairBounce:0.f))/effective;
    normalSum+=jn;
    Axis tangent=minus3(rel,mul3(n,vn));
    float jt=lesser(.24f*share,pairFriction*jn*invlen(product(tangent,tangent)+1.e-10f));
    Axis impulse=minus3(mul3(n,jn),mul3(tangent,jt));
    dv=plus3(dv,impulse);dw=plus3(dw,inverseTurn(&a,cross3(ra,impulse)));
    if(-vn>a.hit)a.hit=-vn;
    if(jn>a.strike){a.struck=j;a.strike=jn;}
   }
   touches++;
  }
 }
 float relax=touches>1?1.45f/touches:1.f;
 a.normalImpulse+=normalSum*relax*a.kg;
 a.x+=dp.x*relax;a.y+=dp.y*relax;a.z+=dp.z*relax;
 v=plus3(v,mul3(dv,relax));a.omega=plus3(a.omega,mul3(dw,relax));
 // A tilted block touches the ground with a corner or an edge.
 Axis up=ax(0,1,0);
 Axis r;float h=floorReach(&a,&r)+.004f;
 if(a.y<h+.0005f){
  a.y=h;
  bounce=lesser(1.f,bounce*(a.bounce/.24f));friction*=a.mu/.58f;
  Axis pointVelocity=plus3(v,cross3(a.omega,r));
  if(pointVelocity.y<0){
   float closing=-pointVelocity.y;
   float amount=closing*(1.f+(closing>.9f?bounce:0.f))/(1.f+spinMass(&a,cross3(r,up)));
   a.normalImpulse+=amount*a.kg;
   Axis slide=ax(pointVelocity.x,0,pointVelocity.z);
   float drag=lesser(.27f,amount*friction*invlen(product(slide,slide)+1.e-10f));
   Axis impulse=minus3(mul3(up,amount),mul3(slide,drag));
   v=plus3(v,impulse);
   a.omega=plus3(a.omega,inverseTurn(&a,cross3(r,impulse)));
   if(closing>a.hit)a.hit=closing;
  }
  a.omega=mul3(a.omega,1.f/(1.f+dt*friction*9.f));
  // A thin movable slab may still be transmitting load to its neighbours.
  if((a.form!=RECT_FORM||a.sections)&&h<.307f&&product(a.omega,a.omega)<.18f&&product(v,v)<.004f){
   a.omega=ax(0,0,0);v=ax(0,0,0);
  }
 }
 a.vx=v.x;a.vy=v.y;a.vz=v.z;out[i]=a;
}
#ifndef HOSTCONTACT
KERNEL void solve(MEM const Particle* state,MEM Particle* out,MEM const int* grid,int n,float b,float f,float dt){
 int i=INDEX;if(i<n)contact(i,state,out,grid,b,f,dt);
}
#endif
#undef RECT_FORM
#undef FUNC
#undef MEM
#undef HOSTCONTACT
#undef KERNEL
#undef INDEX
)SIMBOX";
