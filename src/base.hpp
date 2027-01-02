#pragma once
// SimBox 0.1. No platform headers are required by the solver.
using u32=unsigned int; using u64=unsigned long long; using byte=unsigned char;
#ifdef _WIN32
#ifndef SIMBOX_CROSS
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#endif
using usize=unsigned long long;
extern "C" {
#ifdef SIMBOX_CROSS
void* malloc(usize); void free(void*); void* memset(void*,int,usize);
void* memcpy(void*,const void*,usize); int _snprintf(char*,usize,const char*,...);
double atan2(double,double); double sqrt(double); double cos(double); double sin(double); double acos(double);
double pow(double,double); double exp(double); double floor(double);
#endif
void* LoadLibraryA(const char*); void* GetProcAddress(void*,const char*);
void* CreateThread(void*,usize,u32(*)(void*),void*,u32,u32*);
void* CreateEventA(void*,int,int,const char*); int SetEvent(void*);
u32 WaitForSingleObject(void*,u32); int CloseHandle(void*);
int QueryPerformanceCounter(long long*); int QueryPerformanceFrequency(long long*);
void GetSystemInfo(void*); void Sleep(u32);
u32 GetTempPathA(u32,char*); u32 GetTempFileNameA(const char*,const char*,u32,char*);
void* CreateFileA(const char*,u32,u32,void*,u32,u32,void*); int DeleteFileA(const char*);
int WriteFile(void*,const void*,u32,u32*,void*); int ReadFile(void*,void*,u32,u32*,void*);
int SetFilePointerEx(void*,long long,long long*,u32);
}
inline double seconds(){long long a,b;QueryPerformanceFrequency(&b);QueryPerformanceCounter(&a);return double(a)/double(b);}
inline void* lib(const char* n){return LoadLibraryA(n);}
inline void* sym(void*l,const char*n){return GetProcAddress(l,n);}
inline int cpus(){u32 info[20]={};GetSystemInfo(info);return info[8];}
struct Signal {
 void* h;
 void init(){h=CreateEventA(nullptr,0,0,nullptr);}
 void wait(){WaitForSingleObject(h,0xffffffff);}
 void send(){SetEvent(h);}
 void close(){CloseHandle(h);}
};
struct Temp {
 void* f;
 bool open(){
  char path[270],name[270];u32 n=GetTempPathA(260,path);
  if(!n||n>245||!GetTempFileNameA(path,"sbx",0,name))return false;
  f=CreateFileA(name,0xc0000000,0,nullptr,2,0x04000100,nullptr);
  if(f==(void*)-1){DeleteFileA(name);f=nullptr;return false;}return true;
 }
 bool put(const void*p,u32 n){u32 count;return WriteFile(f,p,n,&count,nullptr)&&n==count;}
 bool get(u64 pos,void*p,u32 n){u32 count;return SetFilePointerEx(f,pos,nullptr,0)&&ReadFile(f,p,n,&count,nullptr)&&count==n;}
 bool seek(u64 pos){return SetFilePointerEx(f,pos,nullptr,0);}
 bool toEnd(){return !f||SetFilePointerEx(f,0,nullptr,2);}
 void close(){if(f)CloseHandle(f);f=nullptr;}
};
#else
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <unistd.h>
#include <time.h>
#include <dlfcn.h>
#include <pthread.h>
#include <semaphore.h>
#include <errno.h>
using usize=unsigned long;
inline double seconds(){timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;}
inline void* lib(const char*n){return dlopen(n,RTLD_NOW|RTLD_LOCAL);}
inline void* sym(void*l,const char*n){return dlsym(l,n);}
inline int cpus(){return int(sysconf(_SC_NPROCESSORS_ONLN));}
struct Signal {
 sem_t sem;
 void init(){sem_init(&sem,0,0);}
 void wait(){while(sem_wait(&sem)&&errno==EINTR){}}
 void send(){sem_post(&sem);}
 void close(){sem_destroy(&sem);}
};
struct Temp {
 FILE* f;
 bool open(){f=tmpfile();if(!f){char path[]=".simboxXXXXXX";int fd=mkstemp(path);if(fd<0)return false;unlink(path);f=fdopen(fd,"w+b");if(!f)::close(fd);}return f;}
 bool put(const void*p,u32 n){return fwrite(p,1,n,f)==n;}
 bool get(u64 pos,void*p,u32 n){return !fseeko(f,pos,SEEK_SET)&&fread(p,1,n,f)==n;}
 bool seek(u64 pos){return !fseeko(f,pos,SEEK_SET);}
 bool toEnd(){return !f||!fseeko(f,0,SEEK_END);}
 void close(){if(f)fclose(f);f=nullptr;}
};
#endif
// Bake tracks may lend their write buffer to the disk service. Reads,
// restores and standalone solver tests keep the ordinary Temp API.
struct RecordingFile:Temp {
 void* context;
 bool (*dispatch)(void*,Temp*,const void*,u32);
 bool put(const void* data,u32 bytes){
  return dispatch?dispatch(context,this,data,bytes):Temp::put(data,bytes);
 }
};
template<usize N,class... Args> inline void formatText(char (&buffer)[N], const char* pattern,Args... args){
#ifdef SIMBOX_CROSS
 _snprintf(buffer,N-1,pattern,args...);
#else
 std::snprintf(buffer,N,pattern,args...);
#endif
 buffer[N-1]=0;
}
template<class T> inline T minv(T a,T b){return a<b?a:b;}
template<class T> inline T maxv(T a,T b){return a>b?a:b;}
template<class T> inline T clamp(T x,T a,T b){return minv(maxv(x,a),b);}
inline float ab(float a){return a<0?-a:a;}
inline int fl(float a){return int(a)-(a<int(a));}
inline float root(float x){return float(sqrt(x));}
inline u32 hash32(u32 s){s^=s>>16;s*=0x7feb352d;s^=s>>15;s*=0x846ca68b;return s^(s>>16);}
inline float rnd(u32 n){return float(hash32(n)&65535)/65535.f;}
struct V {
 float x,y,z;
 V operator+(V a)const{return {x+a.x,y+a.y,z+a.z};}
 V operator-(V a)const{return {x-a.x,y-a.y,z-a.z};}
 V operator*(float f)const{return {x*f,y*f,z*f};}
 V& operator+=(V a){return *this=*this+a;}
};
inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float len(V v){return root(dot(v,v));}
inline V unit(V v){return v*(1.f/maxv(0.000001f,len(v)));}
struct Q{float x,y,z,w;};
inline Q normalized(Q q){
 float s=1/root(maxv(1.e-16f,q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w));
 return {q.x*s,q.y*s,q.z*s,q.w*s};
}
inline Q unturn(Q q){return {-q.x,-q.y,-q.z,q.w};}
inline Q spin(Q a,Q b){
 V u={a.x,a.y,a.z},v={b.x,b.y,b.z},r=u*b.w+v*a.w+cross(u,v);
 return {r.x,r.y,r.z,a.w*b.w-dot(u,v)};
}
inline Q axisTurn(V axis,float radians){
 float s=float(sin(.5*radians));
 return {axis.x*s,axis.y*s,axis.z*s,float(cos(.5*radians))};
}
// Zero is the compact map representation of the identity rotation.
inline Q storedRotation(Q q){
 q=normalized(q);
 if(q.x*q.x+q.y*q.y+q.z*q.z<1.e-14f)return {};
 return q.w<0?Q{-q.x,-q.y,-q.z,-q.w}:q;
}
inline Q slerp(Q a,Q b,float f){
 float d=a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w; float sign=d<0?-1.f:1.f;
 d=ab(d); float l=1-f,r=f;
 if(d<.9995f){float angle=float(acos(d)),inv=1/root(1-d*d);l=float(sin(l*angle))*inv;r=float(sin(r*angle))*inv;}
 r*=sign;return normalized({a.x*l+b.x*r,a.y*l+b.y*r,a.z*l+b.z*r,a.w*l+b.w*r});
}
inline V rotate(Q q,V v){V u={q.x,q.y,q.z};return v+cross(u,cross(u,v)+v*q.w)*2;}
struct Pose{V p;Q q;};
static_assert(sizeof(Pose)==28);
inline Pose blend(Pose a,Pose b,float t){if(t<=0)return a;if(t>=1)return b;return {a.p+(b.p-a.p)*t,slerp(a.q,b.q,t)};}
constexpr int MAX_N=32768, defaultBlocks=8192, MAX_SHOTS=12, MAX_THREADS=32;
constexpr float pitch=.60f, blockSide=.592f, blockKg=48.f;
// Corner bits are X=1, Y=2, Z=4. Bit k in broken refers to pair k
// in lexicographic order (i,j), i<j. A failed lattice becomes loose pieces.
struct NodeShape {
 V p[8];u32 broken;
 static constexpr u32 rubble=1u<<28;
 V center()const{V c={};for(V x:p)c+=x;return c*.125f;}
 static V corner(int k){return V{k&1?1.f:-1.f,k&2?1.f:-1.f,k&4?1.f:-1.f}*(blockSide*.5f);}
};
inline NodeShape interpolate(const NodeShape& a,const NodeShape& b,float f){
 if(f<=0)return a;if(f>=1)return b;
 if((a.broken^b.broken)&NodeShape::rubble)return a;
 NodeShape s=a;for(int k=0;k<8;k++)s.p[k]+=(b.p[k]-a.p[k])*f;return s;
}
// A seek to n/hz may land a few ulps before or after n. Do not fetch
// a neighbouring (possibly unreadable) page for a single-frame seek.
inline double replayFrame(double t,int hz,int count){
 double frame=clamp(t*hz,0.,double(count-1));
 int nearest=int(frame+.5);
 return frame-nearest<1.e-9&&nearest-frame<1.e-9?double(nearest):frame;
}
// SBX stores flags as 32-bit integers so malformed maps can be rejected.
struct Detail {
 int depth,limit;float minCM;
 int adaptive,scan,secondary,fatigue,crumbs,dust,grid,sound;
 static Detail standard(){return {2,4096,7.5f,1,1,1,1,1,1,1,1};}
 bool valid()const{
  if(depth<0||depth>4||limit<8||limit>100000||!(minCM>=3.75f&&minCM<=60))return false;
  int flags=adaptive|scan|secondary|fatigue|crumbs|dust|grid|sound;
  return flags==0||flags==1;
 }
 int levels(float scale=1)const{
  int n=0;while(n<depth&&(crumbs||n<2)&&60.f*scale/(2<<n)>=minCM)n++;return n;
 }
};
static_assert(sizeof(Detail)==44);
struct Atmosphere {
 int fog,vacuum;
 float start,end,density; // metres, metres, kg/m³
 bool operator==(const Atmosphere&)const=default;
 static Atmosphere standard(){return {1,0,38,80,1.225f};}
 bool valid()const{
  return (fog==0||fog==1)&&(vacuum==0||vacuum==1)&&start>=0&&end>=start+1&&end<=500&&density>=0&&density<=20;
 }
 float factor()const{return vacuum?0:density/1.225f;}
};
// Only the third model refines time. Keep the two original integrators
// independent of the chosen preset, including when loading old experiments.
struct ImpactConfig {
 int enabled,profile,customHz,byDensity;
 static ImpactConfig standard(){return {0,1,3840,0};}
 bool valid()const{
  return (enabled>=0&&enabled<=2)&&profile>=0&&profile<=4&&customHz>=240&&customHz<=16000&&
         (byDensity==0||byDensity==1);
 }
 int target()const{
  constexpr int hz[]={480,1920,3840,7680};
  return profile==4?customHz:hz[profile];
 }
};
struct Probe {float joules,pascals;V velocity;};
static_assert(sizeof(Probe)==20);
// Zero keeps pre-21 solver fixtures reproducible. The desktop opts into
// progressive wear on new scenes and when importing an older map.
struct WearSettings {
 enum {PROGRESSIVE=1,PLASTIC=2,FATIGUE=4,CREEP=8,BASE=16,INSTANT=32};
 int flags,rate;
 static WearSettings standard(){return {31,1};}
 bool progressive()const{return flags&PROGRESSIVE;}
 bool valid()const{
  return (!flags&&!rate)||((flags==INSTANT||(progressive()&&flags>0&&flags<32))&&
         (rate==1||rate==10||rate==100||rate==1000));
 }
};
struct Options{
 int duration,hz,rate,sub,iterations,threads,device,ramMB;
 float gravity,drag,friction,restitution,strength;
 bool disk,video;int videoMB;
 bool nodes;int quality;Detail detail;
 float unitScale; // metres per solver unit, supplied by the active scene
 Atmosphere air;
 ImpactConfig impact;
 int spatialMM; // Target maximum cell edge for projectile contacts only.
 int flex; // Bit 0 enables sections. Bit 1 selects transient propagation.
 static constexpr int waveModel=3;
 // SBX24 stores the refinement preset above the two original model bits.
 bool waves()const{return (flex&3)==waveModel;}
 int subdivision()const{return flex>>2;}
 static bool validSections(int f){return f>=1&&f<=19&&(f&1);}
 void subdivide(int level){flex=(waves()?waveModel:1)|(level<<2);}
 int realisticCubes; // Use material stress limits for lattice bonds in Blocks mode.
 WearSettings wear;
 bool validFlex()const{
  return wear.valid()&&(flex==0||validSections(flex))&&(realisticCubes==0||realisticCubes==1)&&
         (!nodes||(!flex&&!realisticCubes));
 }
 bool local()const{return nodes&&impact.enabled==2;}
 bool validSpace()const{return spatialMM>=10&&spatialMM<=500;}
 int localLevel(float edge)const{
  int level=0;
  while(level<8&&edge*1000>spatialMM+.001f){edge*=.5f;++level;}
  return level;
 }
 bool adaptive()const{return nodes&&impact.enabled;}
 int baseHz()const{return hz*sub*slices();}
 // Every accepted interval is an integer number of ticks on the same
 // clock. A higher user-specified base frequency always takes priority.
 int refinement()const{
  if(!adaptive())return 1;
  int multiple=1;
  while(baseHz()*multiple*2<=impact.target())multiple*=2;
  return multiple;
 }
 int clockHz()const{return baseHz()*refinement();}
 float airDrag()const{return drag*air.factor();}
 int levels()const{return detail.levels(unitScale);}
 bool slabChips()const{return !nodes&&subdivision()>0&&detail.depth>0;}
 bool fine()const{return slabChips()||(nodes&&(levels()>0||local()));}
 bool survey()const{return nodes&&levels()>0&&detail.adaptive&&detail.scan;}
 int minHz()const{return nodes&&!quality?180:(flex?240:120)<<quality;}
 int passes()const{return nodes&&!quality?3:2<<quality;}
 int cubePasses()const{return passes()*(realisticCubes?4:1);}
 int slices()const{return (minHz()+hz*sub-1)/(hz*sub);}
 void defaults(){*this={10,60,60,1,2,1,0,256,9.81f,.12f,.58f,.24f,1.f,false,false,256,false,1,Detail::standard(),1.f,Atmosphere::standard(),ImpactConfig::standard(),40,0,0};}
 int frames()const{return duration*rate+1;}
 int steps()const{return duration*hz*sub;}
 u64 bytes(int n)const{return u64(n)*frames()*(sizeof(Pose)+sizeof(Probe)+(nodes?sizeof(NodeShape):0));}
};
constexpr float defaultDiameter=.36f;
// Reference densities in kg/m³. Legacy block masses are deliberately
// independent, so opening an existing experiment never changes its load.
constexpr int materialCount=9,annealed=4,tempered=8;
constexpr bool glazing(int kind){return kind==annealed||kind==tempered;}
constexpr float densities[materialCount]={2400,1800,650,7850,2500,1100,2700,917,2500};
enum BodyForm {BLOCK,SPHERE,PRISM,PRISM_X,CUBOID};
inline bool prismForm(int form){return form==PRISM||form==PRISM_X;}
inline const char* formTitle(int shape){
 return shape==CUBOID?"Брус":shape==BLOCK?"Куб":shape==SPHERE?"Шар":shape==PRISM?"Призма Z":"Призма X";
}
inline float volume(int shape,float size){
 return size*size*size*(shape==BLOCK?1.f:shape==SPHERE?.5235987756f:.5f);
}
struct Limits {
 int blocks;
 float mass,speed,diameter;
 static Limits standard(){return {defaultBlocks,100,300,3};}
 bool valid()const{
  return blocks>=1&&blocks<=MAX_N&&mass>=1&&mass<=1000000&&speed>=5&&speed<=1000&&diameter>=.05f&&diameter<=6;
 }
};
struct BallSpec {
 int recipe,contact;
 float rho,friction,restitution;
 bool valid()const{
  return (contact==0||contact==1)&&(rho==0||rho>=.1f)&&rho<=50000&&friction>=0&&friction<=2&&restitution>=0&&restitution<=1;
 }
};
struct Event {
 V p,dir;float power,radius,delay,mass,speed;int projectile;
 float diameter;
 int material; // 0 manual, otherwise 1 + palette index
 BallSpec ball;
 bool manual()const{return !material&&!ball.rho;}
 float massKg()const{
  return material>0&&material<=materialCount?volume(SPHERE,2*ballRadius())*densities[material-1]:ball.rho>0?volume(SPHERE,2*ballRadius())*ball.rho:mass;
 }
 float density()const{return massKg()/volume(SPHERE,2*ballRadius());}
 bool validBall(Limits limits=Limits::standard())const{
  return material>=0&&material<=materialCount&&ball.valid()&&(!manual()||(mass>=.001f&&mass<=limits.mass))&&
   speed>=.1f&&speed<=limits.speed&&ballRadius()>=.025f&&ballRadius()<=limits.diameter*.5f&&
   (!diameter||diameter>=.05f)&&delay>=0&&delay<=5&&ab(len(dir)-1)<.001f;
 }
 float ballRadius()const{return (diameter>0?diameter:defaultDiameter)*.5f;}
};
// Per-block properties are copied when a brush touches the map. A preset
// is only a starting point. The material id controls its visual finish.
struct Surface {
 int kind;
 float bond,hardness,friction,restitution;
};
#include "world_members.hpp"
#include "world_mitre.hpp"
struct Paint {
 Surface surface;
 // Maps v9 and earlier had a 32-bit recipe slot, always in 0..12.
 float kg;int form;int recipe:16,part:16;
 V span; // Full cuboid dimensions in solver units. Other forms ignore these.
 Member member;
 V shift; // Subcell offset from the grid reservation, in solver units.
 Q orientation;
 float diameter; // Optional side/diameter for a uniformly resized primitive.
 Mitre mitre;
 V stock(V anchor)const;
 V centroid()const{return mitre.any()?mitre.centroid(member.axis(),span):V{};}
 V corner(int k)const{
  V v={(k&1?.5f:-.5f)*span.x,(k&2?.5f:-.5f)*span.y,(k&4?.5f:-.5f)*span.z};
  if(!mitre.any())return v;
  int a=member.axis();
  return v+directionOf(a)*dot(component(v,a)>0?mitre.hi:mitre.lo,v);
 }
 bool turned()const{return orientation.x!=0||orientation.y!=0||orientation.z!=0;}
 Q rotation()const{return turned()?orientation:Q{0,0,0,1};}
 float side()const{return diameter>0?diameter:blockSide;}
 bool shifted()const{return shift.x!=0||shift.y!=0||shift.z!=0||turned()||diameter!=0;}
 const char* shapeTitle()const{return member.kind?memberName(member.kind):formTitle(form);}
 Profile profile()const{return Profile::build(member,span);}
 void yaw(){
  shift={-shift.z,shift.y,shift.x};
  if(turned()){
   Q yaw={0,-.70710678f,0,.70710678f};
   orientation=storedRotation(spin(spin(yaw,rotation()),unturn(yaw)));
  }
  if(form==CUBOID){if(mitre.any())mitre.yaw(member.axis());span={span.z,span.y,span.x};member.yaw();}
  else if(prismForm(form))form=form==PRISM?PRISM_X:PRISM;
 }
 bool validSpan()const{
  if(mitre.any()&&(form!=CUBOID||!mitre.valid(member,span)))return false;
  if(diameter!=0&&(form==CUBOID||!(diameter>=.0099f&&diameter<=64*pitch)))return false;
  if((member.kind&&form!=CUBOID)||!member.valid(span))return false;
  return form!=CUBOID||(!part&&span.x>=.0099f&&span.x<=80*pitch&&
   span.y>=.0099f&&span.y<=64*pitch&&span.z>=.0099f&&span.z<=80*pitch);
 }
};

struct Material {const char* title;u32 rgb;Paint paint;};
constexpr Material palette[materialCount]={
 {"Бетон",   0xcbbda9,{{0,1,1,.58f,.24f},48}},
 {"Кирпич",  0xc26c4e,{{1,.75f,.8f,.68f,.13f},36}},
 {"Дерево",  0xd79c54,{{2,1.3f,.72f,.5f,.32f},14}},
 {"Сталь",   0x7394af,{{3,3.8f,3.2f,.37f,.29f},157}},
 {"Стекло",  0x94d1dc,{{4,.32f,.28f,.22f,.17f},50}},
 {"Резина",  0x404859,{{5,.65f,1.4f,1.15f,.84f},22}},
 {"Камень",  0x938983,{{6,.48f,1.8f,.81f,.08f},54}},
 {"Лёд",     0xb9e8ff,{{7,.23f,.38f,.04f,.16f},18}},
 {"Стекло закал.",0x6bb2bf,{{8,.88f,.84f,.22f,.17f},50}}
};
#include "world_material.hpp"
inline bool samePaint(Paint a,Paint b){
 if(!a.mitre.same(b.mitre))return false;
 if(a.diameter!=b.diameter||a.orientation.x!=b.orientation.x||a.orientation.y!=b.orientation.y||
    a.orientation.z!=b.orientation.z||a.orientation.w!=b.orientation.w)return false;
 Surface x=a.surface,y=b.surface;
 if(!(a.member==b.member)||a.shift.x!=b.shift.x||a.shift.y!=b.shift.y||a.shift.z!=b.shift.z)return false;
 if(a.form==CUBOID&&(a.span.x!=b.span.x||a.span.y!=b.span.y||a.span.z!=b.span.z))return false;
 return a.recipe==b.recipe&&a.part==b.part&&a.form==b.form&&a.kg==b.kg&&x.kind==y.kind&&x.bond==y.bond&&x.hardness==y.hardness&&x.friction==y.friction&&x.restitution==y.restitution;
}
// Slots are local to the map. Physics always indexes the base
// failure laws, never an arbitrary user-defined slot number.
struct Recipe {
 char name[36];
 Surface surface;
 float rho;
 u32 color;
 bool valid()const{
  if(!(rho>=.1f&&rho<=50000&&color<=0xffffff&&surface.kind>=0&&surface.kind<materialCount&&
    surface.bond>=0&&surface.bond<=10&&surface.hardness>=.05f&&surface.hardness<=10&&
    surface.friction>=0&&surface.friction<=2&&surface.restitution>=0&&surface.restitution<=1))return false;
  bool text=false;
  for(int k=0;k<36;k++){
   byte c=name[k];
   if(!c)return text;
   if(c==32)continue;
   if(c>=128){
    if((c!=208&&c!=209)||++k>=36||(byte(name[k])&192)!=128)return false;
   }else if(c<32||c>126)return false;
   text=true;
  }
  return false;
 }
};
struct Recipes {
 static constexpr int capacity=12;
 int count;
 Recipe items[capacity];
 bool valid()const{
  if(count<0||count>capacity)return false;
  for(int k=0;k<count;k++)if(!items[k].valid())return false;
  return true;
 }
 bool has(int id)const{return id>0&&id<=count;}
 const Recipe& get(int id)const{return items[id-1];}
 bool matches(Event e)const{
  if(!e.ball.recipe)return true;
  if(!has(e.ball.recipe)||e.material||!e.ball.contact)return false;
  auto& r=get(e.ball.recipe);
  return e.ball.rho==r.rho&&e.ball.friction==r.surface.friction&&e.ball.restitution==r.surface.restitution;
 }
 void bind(Event& e,int id)const{
  auto& r=get(id);e.material=0;
  e.ball={id,1,r.rho,r.surface.friction,r.surface.restitution};
  e.mass=e.massKg();
 }
};
struct Dimensions {
 float edge,grid;
 static Dimensions standard(){return {blockSide,1.f};}
 float unit()const{return edge/blockSide;}
 float spacing()const{return pitch*unit();}
 bool valid()const{return edge>=.10f&&edge<=2.f&&grid>=.05f&&grid<=10.f;}
};
// Maps use integer cells. Preserve the half-cell offsets of legacy presets.
struct Cell {int x,y,z;};
inline Cell lower(Cell a,Cell b){return {minv(a.x,b.x),minv(a.y,b.y),minv(a.z,b.z)};}
inline Cell upper(Cell a,Cell b){return {maxv(a.x,b.x),maxv(a.y,b.y),maxv(a.z,b.z)};}
inline bool equal(Cell a,Cell b){return a.x==b.x&&a.y==b.y&&a.z==b.z;}
inline int rounded(float v){return fl(v+.5f);}
constexpr int mapWidth=80,mapHeight=64,mapVolume=mapWidth*mapWidth*mapHeight;
inline bool inside(Cell c){return c.x>=-40&&c.x<40&&c.y>=0&&c.y<mapHeight&&c.z>=-40&&c.z<40;}
inline int address(Cell c){return (c.y*80+c.z+40)*80+c.x+40;}
inline V lattice(int phase){return {phase&1?.5f:0,.5f,phase&2?.5f:0};}
inline V position(Cell c,int phase){return (V{float(c.x),float(c.y),float(c.z)}+lattice(phase))*pitch;}
inline Cell gridCell(V p,int phase){
 V v=p*(1.f/pitch)-lattice(phase);return {rounded(v.x),rounded(v.y),rounded(v.z)};
}
// Low four bits select the object, two rotate it, four mark outer
// frame edges and one indicates the door handle at hand height.
enum DetailPart {PANEL=1,WINDOW_PANE,DOOR_LEAF,DESK,CHAIR,PLANT,LAMP,SHELVES};
inline int rotatedPart(int code,int turns){
 return !code?0:((code&~48)|((((code>>4)+turns)&3)<<4));
}
inline float fillRatio(int part){
 constexpr float ratios[]={1,.04f,.092f,.132f,.125f,.137f,.16f,.06f,.193f};
 return ratios[part&15];
}
inline float partVolume(int form,float edge,int part){return volume(form,edge)*fillRatio(part);}
inline float paintVolume(Paint p,float edge){
 if(p.form!=CUBOID)return partVolume(p.form,p.diameter?edge*(p.side()/blockSide):edge,p.part);
 if(p.member.profile()){
  float scale=edge/blockSide;return p.profile().volume*scale*scale*scale;
 }
 V size=p.span*(edge/blockSide);
 return size.x*size.y*size.z;
}
// Each solid owns a rectangular range of editor cells. Only the reservation
// rounds up. Centre the cross-section, and rest the base on the layer.
inline int cellsFor(float size){return maxv(1,-fl(-size/pitch+.00001f));}
inline Cell footprint(Paint p){
 return p.form==CUBOID?Cell{cellsFor(p.span.x),cellsFor(p.span.y),cellsFor(p.span.z)}:Cell{1,1,1};
}
inline Cell lastCell(Cell c,Cell size){return {c.x+size.x-1,c.y+size.y-1,c.z+size.z-1};}
template<class F> bool visitCells(Cell origin,Cell size,F visit){
 if(!inside(origin)||!inside(lastCell(origin,size)))return false;
 for(int y=0;y<size.y;y++)for(int z=0;z<size.z;z++)for(int x=0;x<size.x;x++)
  if(!visit(Cell{origin.x+x,origin.y+y,origin.z+z}))return false;
 return true;
}
inline V solidCenter(V anchor,Paint p){
 if(p.form!=CUBOID)return anchor+p.shift-rotate(p.rotation(),V{0,prismForm(p.form)?p.side()/6:0,0});
 Cell size=footprint(p);
 V center=anchor+V{(size.x-1)*pitch,p.span.y-blockSide,(size.z-1)*pitch}*.5f+p.shift;
 if(p.mitre.any())return center+rotate(p.rotation(),p.centroid());
 return p.member.profile()?center+rotate(p.rotation(),p.profile().centroid):center;
}
inline V Paint::stock(V anchor)const{
 V c=solidCenter(anchor,*this);
 return c-rotate(rotation(),member.profile()?profile().centroid:centroid());
}
constexpr int MAX_CONNECTIONS=MAX_N*3;
enum FastenerKind {WELD,MORTAR,GLUE,NAIL,SCREW,BOLT,HINGE,BALL_JOINT,
                   WELD_SEAM,RIVET,ANCHOR,TENON,FLANGE,SPLICE_PLATE,REBAR,MONOLITH,ROPE,STEEL_CABLE,BUNGEE,FASTENER_COUNT};
inline const char* fastenerName(int kind){
 constexpr const char* names[]={"Стык","Раствор","Клей","Гвоздь","Саморез","Болт","Петля","Шарнир",
  "Сварка","Заклёпка","Анкер","Шип-паз","Фланец","Накладка","Арматура","Монолит","Верёвка","Стальной трос","Эластичный шнур"};
 return names[clamp(kind,0,int(FASTENER_COUNT)-1)];
}
inline bool surfaceJoint(int k){return k==MORTAR||k==GLUE||k==MONOLITH;}
inline bool tetherJoint(int k){return k>=ROPE&&k<FASTENER_COUNT;}
inline bool pointJoint(int k){return k!=WELD&&!surfaceJoint(k)&&!tetherJoint(k);}
inline bool removableJoint(int k){
 return tetherJoint(k)||k==SCREW||k==BOLT||k==HINGE||k==BALL_JOINT||k==TENON||k==FLANGE||k==SPLICE_PLATE;
}
struct HingeStop {
 float low,high,stiffness,capacity,drag; // degrees, Nm/rad, Nm, Nm s/rad
 bool enabled()const{return stiffness>0;}
 bool empty()const{return !low&&!high&&!stiffness&&!capacity&&!drag;}
 bool valid()const{
  return drag>=0&&drag<=1.e5f&&((!low&&!high&&!stiffness&&!capacity)||
    (low>=-180&&low<=0&&high>=0&&high<=180&&low<high&&stiffness>=1&&
     stiffness<=1.e8f&&capacity>=.01f&&capacity<=1.e8f));
 }
 bool operator==(const HingeStop&)const=default;
};
// SBX 22. Zero retains the automatic site. Otherwise each axis is in
// hundredths of a percent. The high two bits identify the picked web/flange.
struct TetherPoint {
 unsigned short first,second;
 bool manual()const{return first||second;}
 int part()const{return first>>14;}
 int u()const{return manual()?(first&16383)-1:5000;}
 int v()const{return manual()?second:5000;}
 bool valid(int face)const{return !manual()||(face&&u()>=0&&u()<=10000&&v()<=10000);}
 static TetherPoint at(int u,int v,int part=0){
  return {static_cast<unsigned short>((part<<14)|(1+u)),static_cast<unsigned short>(v)};
 }
 bool operator==(const TetherPoint&)const=default;
};
struct Connection {
 int a,b;float limit; // Endpoints and ultimate load in kN
 byte kind,axis,u,v; // Local axis of A (1..3), coordinates on the shared patch (%)
 HingeStop stop;
 TetherPoint pointA,pointB;
 bool manual()const{return pointA.manual()||pointB.manual();}
 bool validFastener()const{
  if(kind==HINGE?!stop.valid():!stop.empty())return false;
  // Tethers use two local face selectors and a free-length allowance.
  if(tetherJoint(kind))return axis<=100&&u<=6&&v<=6&&pointA.valid(u)&&pointB.valid(v);
  if(manual())return false;
  return kind==WELD?!(axis||u||v):(kind<FASTENER_COUNT&&axis>=1&&axis<=3&&u<=100&&v<=100);
 }
};
// Names belong to scene objects, never to the paint used for a new brush.
// Use the printable ASCII and two-byte Cyrillic supported by the editor.
struct ObjectName {
 char value[48];
 int length()const{
  for(int i=0;i<int(sizeof(value));i++){
   byte c=value[i];
   if(!c)return i;
   if(c==208||c==209){
    if(++i>=int(sizeof(value))||(byte(value[i])&192)!=128)return -1;
   }else if(c<32||c>126)return -1;
  }
  return -1;
 }
 bool valid()const{return length()>=0;}
};
inline void mitreCorners(Paint p,Pose pose,V* vertices){
 V center=p.centroid();
 for(int k=0;k<8;k++)vertices[k]=pose.p+rotate(pose.q,p.corner(k)-center);
}
struct Scene {
 int jointCount;
 Connection joints[MAX_CONNECTIONS];
 ObjectName name[MAX_N];
 V shift[MAX_N];Q orientation[MAX_N];float diameter[MAX_N];
 V span[MAX_N];Member member[MAX_N];Mitre mitre[MAX_N];
 Dimensions dims;
 Limits limits;
 Recipes recipes;
 int form[MAX_N],recipe[MAX_N],part[MAX_N];
 float referenceDensity(int i)const{
  return recipes.has(recipe[i])?recipes.get(recipe[i]).rho:densities[surface[i].kind];
 }
 void fromDensity(int i){kg[i]=referenceDensity(i)*paintVolume(paint(i),dims.edge);}
 const char* title(int i)const{return recipes.has(recipe[i])?recipes.get(recipe[i]).name:palette[surface[i].kind].title;}
 const char* objectTitle(int i)const{return name[i].value[0]?name[i].value:paint(i).shapeTitle();}
 const char* ballTitle(Event e)const{
  return recipes.has(e.ball.recipe)?recipes.get(e.ball.recipe).name:e.material?palette[e.material-1].title:"Свой шар";
 }
 bool turned(int i)const{return orientation[i].x!=0||orientation[i].y!=0||orientation[i].z!=0;}
 Q rotation(int i)const{return turned(i)?orientation[i]:Q{0,0,0,1};}
 float side(int i)const{return diameter[i]?diameter[i]:blockSide;}
 Pose pose(int i)const{return {center(i),rotation(i)};}
 bool shifted(int i)const{return shift[i].x!=0||shift[i].y!=0||shift[i].z!=0||turned(i)||diameter[i]!=0;}
 bool hasFasteners()const{
  for(int i=0;i<jointCount;i++)if(joints[i].kind)return true;
  return false;
 }
 bool hasMembers()const{for(int i=0;i<n;i++)if(member[i].kind)return true;return false;}
 bool freeForms()const{for(int i=0;i<n;i++)if(form[i]||shifted(i))return true;return false;}
 V center(int i)const{return solidCenter(home[i],paint(i));}
 V halfSize(int i)const{return form[i]==CUBOID?span[i]*.5f:V{1,1,1}*(side(i)*.5f);}
 float bakeMass(int i,const Options& settings)const{
  return settings.adaptive()&&settings.impact.byDensity?
   referenceDensity(i)*paintVolume(paint(i),dims.edge):kg[i];
 }
 float density(int i)const{return kg[i]/paintVolume(paint(i),dims.edge);}
 Event inWorld(Event e)const{
  float u=dims.unit();
  if(e.projectile){e.mass=e.massKg();e.diameter=2*e.ballRadius()/u;e.speed/=u;}
  else{e.power/=u;e.radius/=u;}
  return e;
 }
 Options inWorld(Options o)const{o.unitScale=dims.unit();o.gravity/=o.unitScale;return o;}
 int preset,n,count,phase; V home[MAX_N];float kg[MAX_N];Surface surface[MAX_N];Event events[MAX_SHOTS];
 Paint paint(int i)const{return {surface[i],kg[i],form[i],recipe[i],part[i],span[i],member[i],shift[i],orientation[i],diameter[i],mitre[i]};}
 void set(int i,Paint m){
  orientation[i]=m.orientation;diameter[i]=m.diameter;mitre[i]=m.mitre;
  shift[i]=m.shift;span[i]=m.form==CUBOID?m.span:V{};
  member[i]=m.member;part[i]=m.part;recipe[i]=m.recipe;
  form[i]=m.form;surface[i]=m.surface;kg[i]=m.kg;
 }
 void add(float x,float y,float z,float mass=blockKg){if(!limits.blocks)limits=Limits::standard();if(n>=limits.blocks)return;if(!n&&!dims.edge)dims=Dimensions::standard();name[n]={};set(n,palette[0].paint);kg[n]=mass;home[n++]={x*pitch,(y+.5f)*pitch,z*pitch};}
 void erase(int i){
  --n;home[i]=home[n];set(i,paint(n));name[i]=name[n];name[n]={};
  // Remove incident connections and follow the last piece into its new slot.
  int out=0;
  for(int k=0;k<jointCount;k++){
   Connection c=joints[k];
   if(c.a==i||c.b==i)continue;
   if(c.a==n)c.a=i;
   if(c.b==n)c.b=i;
   joints[out++]=c;
  }
  jointCount=out;
 }
 void make(int type){
  memset(name,0,sizeof(name));
  limits=Limits::standard();recipes={};dims=Dimensions::standard();n=count=jointCount=0;preset=type;phase=type==2?1:type==0?2:0;
  if(type==3)return;
  if(type==4){apartments();return;}
  if(type==0){
   for(int x=0;x<25;++x)for(int y=0;y<10;++y)for(int z=0;z<2;++z)add(x-12,y,z-.5f);
  }else if(type==1){
   for(int y=0;y<30;++y)for(int x=0;x<9;++x)for(int z=0;z<9;++z)
    if(x==0||x==8||z==0||z==8||(x==1||x==7)||((x==2||x==6)&&(z==1||z==7)))add(x-4,y,z-4);
  }else{
   // Five blocks deep. Three openings with stepped arch crowns; 500 blocks in elevation.
   for(int x=0;x<50;++x){
    int start=0;
    for(int k=0;k<3;++k){int d=x-(5+14*k);
     if(d>=0&&d<12){int e=minv(d,11-d);start=(e==0?6:e==1?9:e==2?10:11)+(k==1&&e==5);}
    }
    for(int y=start;y<17;++y)for(int z=0;z<5;++z)add(x-24.5f,y,z-2);
   }
  }
 }
 void apartments();
 void demo(){
  if(preset==4){
   events[0]={{-3.6f,1.8f,3.54f},{},62,4.3f,.65f};count=1;return;
  }
  if(preset==3){count=0;return;}
  if(preset==1){
   events[0]={{2.1f,1.5f,2.7f},{},36.f,6.1f,.65f,0,0,0};count=1;return;
  }
  V target=preset==0?V{0,3,.6f}:V{0,9.3f,1.5f};
  events[0]={target,{},23,5.1f,.65f,0,0,0};count=1;
 }
};

#include "apartments.hpp"
#include "world_fit.hpp"
