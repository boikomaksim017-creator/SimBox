static const char kernelText[]=R"SIMBOX(
// Compiled as C++ on CPU, OpenCL C or CUDA C++ on the selected accelerator.
// One thread per body. Jacobi contacts read an immutable snapshot, no atomic floats.
#if defined(__OPENCL_VERSION__) || defined(__OPENCL_C_VERSION__)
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
typedef struct {float x,y,z,vx,vy,vz,roll,hit;int live;} Particle;
#define BUCKETS 16384
FUNC int cellcoord(float x){float v=x*1.6f;return (int)v-(v<(int)v);}
FUNC int bucket(int x,int y,int z){
 return (int)(((unsigned)x*73856093u ^ (unsigned)y*19349663u ^ (unsigned)z*83492791u)&(BUCKETS-1));
}
FUNC void contact(int i,MEM const Particle* state,MEM Particle* out,MEM const int* grid,
                  float bounce,float friction,float dt){
 Particle a=state[i];
 int ix=cellcoord(a.x),iy=cellcoord(a.y),iz=cellcoord(a.z);
 float dx=0,dy=0,dz=0,dvx=0,dvy=0,dvz=0;
 int count=0;
 // Stationary blocks are tested against moving bodies for impact damage too.
 if(a.live){
 for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++){
  for(int j=grid[bucket(x,y,z)];j!=-1;j=grid[BUCKETS+j]){
   if(j==i)continue;
   Particle b=state[j];
   float nx=a.x-b.x,ny=a.y-b.y,nz=a.z-b.z;
   float d=nx*nx+ny*ny+nz*nz;
   if(d>=.355216f||d<1e-10f)continue;
   // A bucket may represent several cells. Process each pair once per pass.
   if(cellcoord(b.x)!=x||cellcoord(b.y)!=y||cellcoord(b.z)!=z)continue;
   float dist=(float)sqrt(d),inv=1.f/dist;
   nx*=inv;ny*=inv;nz*=inv;
   float weight=b.live?.5f:1.f;
   float sep=(.596f-dist)*.79f*weight;
   dx+=sep*nx;dy+=sep*ny;dz+=sep*nz;
   float rx=a.vx-b.vx,ry=a.vy-b.vy,rz=a.vz-b.vz;
   float vn=rx*nx+ry*ny+rz*nz;
   if(vn<0){
    float jn=-vn*(1.f+(vn<-.7f?bounce:0.f))*weight;
    float f=friction*.36f*weight;
    dvx+=jn*nx-f*(rx-vn*nx);dvy+=jn*ny-f*(ry-vn*ny);dvz+=jn*nz-f*(rz-vn*nz);
    if(-vn>a.hit)a.hit=-vn;
    a.roll*=1.f-friction*.14f;
   }
   count++;
  }
 }
 float correction=count>2?2.f/count:1.f;
 a.x+=dx*correction;a.y+=dy*correction;a.z+=dz*correction;
 a.vx+=dvx*correction;a.vy+=dvy*correction;a.vz+=dvz*correction;
 if(a.y<.30f){
  a.y=.30f;
  if(a.vy<0)a.vy=a.vy<-.75f?-a.vy*bounce:0.f;
  float k=1.f/(1.f+friction*dt*14.f);
  a.vx*=k;a.vz*=k;a.roll*=k;
 }
 }
 out[i]=a;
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
