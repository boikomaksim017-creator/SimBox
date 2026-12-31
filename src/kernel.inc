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
 int struck;
 float strike,kg,mu,bounce;
} Particle;
#define BUCKETS 16384
FUNC int cellcoord(float x){float v=x*.96f;return (int)v-(v<(int)v);}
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
FUNC void contact(int i,MEM const Particle* state,MEM Particle* out,MEM const int* grid,
                  float bounce,float friction,float dt){
 Particle a=state[i];
 // Bonded neighbours, including pairs in the same moving assembly, can
 // still collide. Only foundation constraints have zero inverse mass.
 if(a.pinned){out[i]=a;return;}
 int ix=cellcoord(a.x),iy=cellcoord(a.y),iz=cellcoord(a.z);
 Axis dp=ax(0,0,0),dv=dp,dw=dp,v=ax(a.vx,a.vy,a.vz);
 const float inertiaInv=17.12f; // Cube mass divided by I_cm, 6 / side^2.
 int touches=0;
 for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++){
  for(int j=grid[bucket(x,y,z)];j!=-1;j=grid[BUCKETS+j]){
   if(j==i)continue;
   Particle b=state[j];
   Axis d=ax(a.x-b.x,a.y-b.y,a.z-b.z);
   if(product(d,d)>1.052f)continue;
   if(cellcoord(b.x)!=x||cellcoord(b.y)!=y||cellcoord(b.z)!=z)continue;
   Axis n;float depth;
   if(!overlap3(a.axis,b.axis,d,&n,&depth))continue;
   float share=!b.pinned?b.kg/(a.kg+b.kg):1.f;
   dp=plus3(dp,mul3(n,.75f*share*depth));
   Axis ra=feature3(a.axis,mul3(n,-1),mul3(d,-.5f));
   Axis rb=feature3(b.axis,n,mul3(d,.5f));
   // Use one point on both bodies to keep angular impulses consistent.
   ra=mul3(plus3(ra,minus3(rb,d)),.5f);rb=plus3(ra,d);
   Axis va=plus3(v,cross3(a.omega,ra));
   Axis vb=plus3(ax(b.vx,b.vy,b.vz),cross3(b.omega,rb));
   Axis rel=minus3(va,vb);float vn=product(rel,n);
   if(vn<0){
    Axis ar=cross3(ra,n),br=cross3(rb,n);
    float effective=1.f+inertiaInv*product(ar,ar);
    // jn is impulse divided by the receiving block mass.
    if(!b.pinned)effective+=(a.kg/b.kg)*(1.f+inertiaInv*product(br,br));
    // Global controls scale the per-material coefficients. The symmetric
    // pair rule gives identical impulses in both Jacobi work items.
    float pairBounce=lesser(1.f,bounce*((a.bounce+b.bounce)/.48f));
    float pairFriction=friction*((a.mu+b.mu)/1.16f);
    float jn=-vn*(1.f+(vn<-.85f?pairBounce:0.f))/effective;
    Axis tangent=minus3(rel,mul3(n,vn));
    float jt=lesser(.24f*share,pairFriction*jn*invlen(product(tangent,tangent)+1.e-10f));
    Axis impulse=minus3(mul3(n,jn),mul3(tangent,jt));
    dv=plus3(dv,impulse);dw=plus3(dw,mul3(cross3(ra,impulse),inertiaInv));
    if(-vn>a.hit)a.hit=-vn;
    if(jn>a.strike){a.struck=j;a.strike=jn;}
   }
   touches++;
  }
 }
 float relax=touches>1?1.45f/touches:1.f;
 a.x+=dp.x*relax;a.y+=dp.y*relax;a.z+=dp.z*relax;
 v=plus3(v,mul3(dv,relax));a.omega=plus3(a.omega,mul3(dw,relax));
 // A tilted block touches the ground with a corner or an edge.
 Axis up=ax(0,1,0);
 float h=extent3(a.axis,up)+.004f;
 if(a.y<h+.0005f){
  a.y=h;
  bounce=lesser(1.f,bounce*(a.bounce/.24f));friction*=a.mu/.58f;
  Axis r=feature3(a.axis,ax(0,-1,0),ax(0,0,0));
  Axis pointVelocity=plus3(v,cross3(a.omega,r));
  if(pointVelocity.y<0){
   float closing=-pointVelocity.y;
   float amount=closing*(1.f+(closing>.9f?bounce:0.f))/(1.f+inertiaInv*(r.x*r.x+r.z*r.z));
   Axis slide=ax(pointVelocity.x,0,pointVelocity.z);
   float drag=lesser(.27f,amount*friction*invlen(product(slide,slide)+1.e-10f));
   Axis impulse=minus3(mul3(up,amount),mul3(slide,drag));
   v=plus3(v,impulse);
   a.omega=plus3(a.omega,mul3(cross3(r,impulse),inertiaInv));
   if(closing>a.hit)a.hit=closing;
  }
  a.omega=mul3(a.omega,1.f/(1.f+dt*friction*9.f));
  if(h<.307f&&product(a.omega,a.omega)<.18f&&product(v,v)<.004f){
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
#undef FUNC
#undef MEM
#undef HOSTCONTACT
#undef KERNEL
#undef INDEX
)SIMBOX";
