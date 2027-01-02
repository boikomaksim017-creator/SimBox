#pragma once
#include "base.hpp"
#include "contact.h"
#include "kernel.inc"

struct Work {
 const Particle* in; Particle* out; const int* grid;
 int n;float bounce,friction,dt;
 void* context;void (*batch)(void*,int,int);
 void run(int a,int b){if(batch){batch(context,a,b);return;}for(int i=a;i<b;++i)contact(i,in,out,grid,bounce,friction,dt);}
};
struct Pool {
 int n;Work job;
 struct Worker{
  Pool* owner; Signal go,done;int id;
#ifdef _WIN32
  void* handle;
  static u32 entry(void* p){
#else
  pthread_t handle;
  static void* entry(void* p){
#endif
   Worker& s=*(Worker*)p;Pool& pool=*s.owner;
   for(;;){
    s.go.wait();Work& j=pool.job;if(!j.in&&!j.batch)break;
    j.run(j.n*s.id/pool.n,j.n*(s.id+1)/pool.n);s.done.send();
   }return 0;
  }
 } w[MAX_THREADS];
 bool start(int num){
  n=1;
  for(int i=1;i<num;i++){
   Worker& s=w[i];s.id=i;s.owner=this;s.go.init();s.done.init();
#ifdef _WIN32
   s.handle=CreateThread(nullptr,0,Worker::entry,&s,0,nullptr);
   bool bad=!s.handle;
#else
   bool bad=pthread_create(&s.handle,nullptr,Worker::entry,&s)!=0;
#endif
   if(bad){s.go.close();s.done.close();stop();return false;}n++;
  }return true;
 }
 void submit(Work x){
  job=x;for(int i=1;i<n;i++)w[i].go.send();
  job.run(0,job.n/n);for(int i=1;i<n;i++)w[i].done.wait();
 }
 void stop(){
  job={};
  for(int i=1;i<n;i++){
   Worker& s=w[i];s.go.send();
#ifdef _WIN32
   WaitForSingleObject(s.handle,0xffffffff);CloseHandle(s.handle);
#else
   pthread_join(s.handle,nullptr);
#endif
   s.go.close();s.done.close();
  }n=0;
 }
};

#define API(ret,name,...) ret (*name)(__VA_ARGS__)
#define BIND(l,f) if(!(f=(decltype(f))sym(l,#f)))return false
using H=void*;
struct Device {int kind;H id;char name[128];};
struct Devices {
 Device list[17];int n;
 void add(int kind,H id,const char* s){if(n==17)return;Device& d=list[n++];d.kind=kind;d.id=id;
  int i=0;for(;i<120&&s[i];i++)d.name[i]=s[i];d.name[i]=0;}
};
struct CL {
 API(int,clGetPlatformIDs,u32,H*,u32*);
 API(int,clGetDeviceIDs,H,u64,u32,H*,u32*);
 API(int,clGetDeviceInfo,H,u32,usize,void*,usize*);
 API(H,clCreateContext,const void*,u32,const H*,H,H,int*);
 API(H,clCreateCommandQueue,H,H,u64,int*);
 API(H,clCreateProgramWithSource,H,u32,const char**,const usize*,int*);
 API(int,clBuildProgram,H,u32,H*,const char*,H,H);
 API(H,clCreateKernel,H,const char*,int*);
 API(H,clCreateBuffer,H,u64,usize,H,int*);
 API(int,clSetKernelArg,H,u32,usize,const void*);
 API(int,clEnqueueWriteBuffer,H,H,u32,usize,usize,const void*,u32,H,H);
 API(int,clEnqueueReadBuffer,H,H,u32,usize,usize,void*,u32,H,H);
 API(int,clEnqueueNDRangeKernel,H,H,u32,const usize*,const usize*,const usize*,u32,H,H);
 API(int,clReleaseCommandQueue,H);API(int,clReleaseContext,H);API(int,clReleaseMemObject,H);
 API(int,clReleaseProgram,H);API(int,clReleaseKernel,H);
 H context,q,program,kernel,a,b,grid,record;
 bool detect(Devices& dev){
#ifdef _WIN32
  H l=lib("OpenCL.dll");
#else
  H l=lib("libOpenCL.so.1");
#endif
  if(!l)return false;
  BIND(l,clGetPlatformIDs);BIND(l,clGetDeviceIDs);BIND(l,clGetDeviceInfo);BIND(l,clCreateContext);
  BIND(l,clCreateCommandQueue);BIND(l,clCreateProgramWithSource);BIND(l,clBuildProgram);
  BIND(l,clCreateKernel);BIND(l,clCreateBuffer);BIND(l,clSetKernelArg);
  BIND(l,clEnqueueWriteBuffer);BIND(l,clEnqueueReadBuffer);BIND(l,clEnqueueNDRangeKernel);
  BIND(l,clReleaseCommandQueue);BIND(l,clReleaseContext);BIND(l,clReleaseMemObject);
  BIND(l,clReleaseProgram);BIND(l,clReleaseKernel);
  H platforms[16],ids[16];u32 np=0;
  if(clGetPlatformIDs(16,platforms,&np))return false;
  for(u32 i=0;i<minv(np,16u);i++){u32 count=0;if(clGetDeviceIDs(platforms[i],4,16,ids,&count))continue;
   for(u32 k=0;k<minv(count,16u);k++){char s[256]={};u32 ok=0;
    if(!clGetDeviceInfo(ids[k],0x1027,4,&ok,nullptr)&&ok&&!clGetDeviceInfo(ids[k],0x102b,255,s,nullptr))dev.add(1,ids[k],s);
   }
  }return true;
 }
 bool init(H id){
  context=clCreateContext(nullptr,1,&id,nullptr,nullptr,nullptr);if(!context)return false;
  q=clCreateCommandQueue(context,id,0,nullptr);if(!q)return false;
  const char* text=kernelText;
  program=clCreateProgramWithSource(context,1,&text,nullptr,nullptr);
  // Match host rounding where the OpenCL device supports it.
  constexpr u32 singleFPConfig=0x101b; // CL_DEVICE_SINGLE_FP_CONFIG
  constexpr u64 roundedDivideSqrt=1ull<<7;
  u64 caps=0;const char* flags="";
  if(!clGetDeviceInfo(id,singleFPConfig,sizeof(caps),&caps,nullptr)&&(caps&roundedDivideSqrt))
   flags="-cl-fp32-correctly-rounded-divide-sqrt";
  if(!program||clBuildProgram(program,1,&id,flags,nullptr,nullptr))return false;
  kernel=clCreateKernel(program,"solve",nullptr);if(!kernel)return false;
  a=clCreateBuffer(context,1,MAX_N*sizeof(Particle),nullptr,nullptr);
  b=clCreateBuffer(context,1,MAX_N*sizeof(Particle),nullptr,nullptr);
  grid=clCreateBuffer(context,1,(BUCKETS+MAX_N)*4,nullptr,nullptr);return a&&b&&grid;
 }
 bool run(Work w){
  usize n=w.n;
  if(clEnqueueWriteBuffer(q,a,1,0,n*sizeof(Particle),w.in,0,nullptr,nullptr)||
     clEnqueueWriteBuffer(q,grid,1,0,(BUCKETS+n)*4,w.grid,0,nullptr,nullptr))return false;
  void* args[]={&a,&b,&grid,&w.n,&w.bounce,&w.friction,&w.dt};
  for(int i=0;i<7;i++)if(clSetKernelArg(kernel,i,i<3?sizeof(H):4,args[i]))return false;
  return !clEnqueueNDRangeKernel(q,kernel,1,nullptr,&n,nullptr,0,nullptr,nullptr)
    &&!clEnqueueReadBuffer(q,b,1,0,n*sizeof(Particle),w.out,0,nullptr,nullptr);
 }
 void clear(){
  if(record)clReleaseMemObject(record);record=nullptr;
  if(a)clReleaseMemObject(a);if(b)clReleaseMemObject(b);if(grid)clReleaseMemObject(grid);
  if(kernel)clReleaseKernel(kernel);if(program)clReleaseProgram(program);
  if(q)clReleaseCommandQueue(q);if(context)clReleaseContext(context);
  a=b=grid=kernel=program=q=context=nullptr;
 }
};

struct CUDA {
 API(int,cuInit,u32);API(int,cuDeviceGetCount,int*);API(int,cuDeviceGetName,char*,int,int);
 API(int,cuDeviceGet,int*,int);API(int,cuDeviceGetAttribute,int*,int,int);
 API(int,cuCtxSetCurrent,H);API(int,cuCtxCreate_v2,H*,u32,int);API(int,cuCtxDestroy_v2,H);
 API(int,cuModuleLoadData,H*,const void*);API(int,cuModuleGetFunction,H*,H,const char*);
 API(int,cuMemAlloc_v2,u64*,usize);API(int,cuMemcpyHtoD_v2,u64,const void*,usize);
 API(int,cuMemcpyDtoH_v2,void*,u64,usize);
 API(int,cuLaunchKernel,H,u32,u32,u32,u32,u32,u32,u32,H,void**,void**);
 API(int,nvrtcCreateProgram,H*,const char*,const char*,int,const char**,const char**);
 API(int,nvrtcCompileProgram,H,int,const char**);API(int,nvrtcGetPTXSize,H,usize*);
 API(int,nvrtcGetPTX,H,char*);API(int,nvrtcDestroyProgram,H*);
 H ctx,kernel;u64 a,b,grid,record;
 bool detect(Devices& dev){
#ifdef _WIN32
  H l=lib("nvcuda.dll");if(!l)return false;
  H r=lib("nvrtc64_130_0.dll");if(!r)r=lib("nvrtc64_120_0.dll");if(!r)r=lib("nvrtc64_112_0.dll");
#else
  H l=lib("libcuda.so.1");if(!l)return false;
  H r=lib("libnvrtc.so");if(!r)r=lib("libnvrtc.so.13");if(!r)r=lib("libnvrtc.so.12");
#endif
  if(!r)return false;
  BIND(l,cuInit);BIND(l,cuDeviceGetCount);BIND(l,cuDeviceGetName);BIND(l,cuDeviceGet);
  BIND(l,cuDeviceGetAttribute);BIND(l,cuCtxSetCurrent);BIND(l,cuCtxCreate_v2);BIND(l,cuCtxDestroy_v2);
  BIND(l,cuModuleLoadData);BIND(l,cuModuleGetFunction);BIND(l,cuMemAlloc_v2);
  BIND(l,cuMemcpyHtoD_v2);BIND(l,cuMemcpyDtoH_v2);BIND(l,cuLaunchKernel);
  BIND(r,nvrtcCreateProgram);BIND(r,nvrtcCompileProgram);BIND(r,nvrtcGetPTXSize);
  BIND(r,nvrtcGetPTX);BIND(r,nvrtcDestroyProgram);
  int n=0;if(cuInit(0)||cuDeviceGetCount(&n))return false;
  for(int i=0;i<n;++i){int id;char name[128]={};
   if(!cuDeviceGet(&id,i)&&!cuDeviceGetName(name,127,id))dev.add(2,(H)(usize)id,name);}
  return true;
 }
 bool init(H device){
  int id=int((usize)device),major=0,minor=0;
  if(cuDeviceGetAttribute(&major,75,id)||cuDeviceGetAttribute(&minor,76,id)||cuCtxCreate_v2(&ctx,0,id))return false;
  char arch[64];formatText(arch,"--gpu-architecture=compute_%d%d",major,minor);const char* args[]={arch,"--fmad=false"};
  H p=nullptr;if(nvrtcCreateProgram(&p,kernelText,"contact.cu",0,nullptr,nullptr))return false;
  usize size=0;char* ptx=nullptr;H mod=nullptr;
  bool ok=!nvrtcCompileProgram(p,2,args)&&!nvrtcGetPTXSize(p,&size)&&(ptx=(char*)malloc(size))
    &&!nvrtcGetPTX(p,ptx)&&!cuModuleLoadData(&mod,ptx)&&!cuModuleGetFunction(&kernel,mod,"solve");
  free(ptx);nvrtcDestroyProgram(&p);
  return ok&&!cuMemAlloc_v2(&a,MAX_N*sizeof(Particle))&&!cuMemAlloc_v2(&b,MAX_N*sizeof(Particle))
    &&!cuMemAlloc_v2(&grid,(BUCKETS+MAX_N)*4);
 }
 bool run(Work w){
  void* args[]={&a,&b,&grid,&w.n,&w.bounce,&w.friction,&w.dt};
  return !cuMemcpyHtoD_v2(a,w.in,w.n*sizeof(Particle))&&!cuMemcpyHtoD_v2(grid,w.grid,(BUCKETS+w.n)*4)
   && !cuLaunchKernel(kernel,(w.n+127)/128,1,1,128,1,1,0,nullptr,args,nullptr)
   && !cuMemcpyDtoH_v2(w.out,b,w.n*sizeof(Particle));
 }
 void clear(){if(ctx)cuCtxDestroy_v2(ctx);ctx=nullptr;}
};
#undef BIND
struct Compute {
 Devices devices;Pool cpu;CUDA cuda;CL cl;int kind;
 void detect(){devices.n=0;devices.add(0,nullptr,"CPU");cuda.detect(devices);cl.detect(devices);}
 bool start(Options opt){if(opt.device<0||opt.device>=devices.n)return false;
  Device d=devices.list[opt.device];kind=d.kind;
  return kind==1?cl.init(d.id):kind==2?cuda.init(d.id):cpu.start(opt.threads);
 }
 bool run(Work w){if(kind==1)return cl.run(w);if(kind==2)return cuda.run(w);cpu.submit(w);return true;}
 bool videoInit(usize bytes){
  if(kind==1){cl.record=cl.clCreateBuffer(cl.context,1,bytes,nullptr,nullptr);return cl.record!=nullptr;}
  return kind==2&&!cuda.cuMemAlloc_v2(&cuda.record,bytes);
 }
 bool videoWrite(usize offset,const Pose* ptr,u32 size){
  if(kind==1)return !cl.clEnqueueWriteBuffer(cl.q,cl.record,1,offset,size,ptr,0,nullptr,nullptr);
  return kind==2&&!cuda.cuMemcpyHtoD_v2(cuda.record+offset,ptr,size);
 }
 bool videoRead(usize offset,Pose* ptr,u32 size){
  if(kind==1)return !cl.clEnqueueReadBuffer(cl.q,cl.record,1,offset,size,ptr,0,nullptr,nullptr);
  return kind==2&&!cuda.cuMemcpyDtoH_v2(ptr,cuda.record+offset,size);
 }
 void stop(){if(kind==1)cl.clear();else if(kind==2)cuda.clear();else cpu.stop();kind=0;}
};
