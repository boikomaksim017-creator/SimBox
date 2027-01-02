#pragma once
#include "editor.hpp"

#ifdef _WIN32
using PathChar=wchar_t;
extern "C" {
 void* CreateFileW(const wchar_t*,u32,u32,void*,u32,u32,void*);
 int MoveFileExW(const wchar_t*,const wchar_t*,u32);int DeleteFileW(const wchar_t*);
 int FreeLibrary(void*);
}
#else
using PathChar=char;
#endif

// SBX1, little endian. Persist the experiment, never process state, device
// identifiers, hidden cells, temporary files, or stale data beyond the counts.
struct MapFile {
 // v11 appends a size table to v9/v10. v12 appends section descriptors.
 // v13 adds one shift per piece, a 32-bit connection count and that many
 // {a,b,limit} records. v14 appends the enabled flex flag to v13 so
 // it is covered by the checksum. v15 keeps the flag (now 0 or 1) and
 // appends an object name per piece. Only the anchor must be unique.
 // v16 appends the local rotation and optional primitive size after names.
 // v17 appends a checksummed 32-bit opt-in for realistic cube bonds.
 // v18 widens each connection from 12 to 16 bytes with kind, axis, u and v.
 // The cube option can be off in v18. All other tables retain their layouts.
 // v19 appends two local end slopes per part after the v18 tables.
 // v20 preserves v19 tables. A tether's axis byte is its allowance
 // in percent, and u/v select a local face on each of its two bodies.
 // v21 adds wear and stops. v22 stores manual anchors. v23 uses
 // the same layout with the wave model specified in the flex flag.
 // Never persist generated sections.
 struct Record {
  Cell cell;
  struct {Surface surface;float kg;int form;int recipe:16,part:16;} paint;
 };
 struct Transform {Q orientation;float diameter;};
 struct LegacyJoint {int a,b;float limit;};
 struct Data {
  u32 magic,version,checksum;
  int n,count,phase,preset;
  int duration,hz,rate,sub,iterations;
  float gravity,drag,friction,restitution,strength;
  int nodes,quality;Detail detail;
  Dimensions dims;
  Event events[MAX_SHOTS];
  Atmosphere air;
  ImpactConfig impact;
  Limits limits;Recipes recipes;int spatialMM;
  Record blocks[MAX_N];
  V extension[MAX_N];Member members[MAX_N];V shifts[MAX_N];
  int jointCount;Connection joints[MAX_CONNECTIONS];int flex;ObjectName names[MAX_N];
  Transform transforms[MAX_N];int realisticCubes;Mitre mitres[MAX_N];WearSettings wear;
 } data;
 static constexpr u32 header=sizeof(Data)-sizeof(WearSettings)-(sizeof(Record)+2*sizeof(V)+sizeof(Member)+sizeof(ObjectName)+sizeof(Transform)+sizeof(Mitre))*MAX_N
  -3*sizeof(int)-sizeof(Connection)*MAX_CONNECTIONS;
 static_assert(sizeof(LegacyJoint)==12&&sizeof(Connection)==44&&sizeof(ObjectName)==48&&sizeof(Transform)==20);
 static_assert(sizeof(Record)==44&&sizeof(Event)==76&&header==132+76*MAX_SHOTS+36+sizeof(Limits)+sizeof(Recipes));
 byte used[mapVolume];
 PathChar path[1024],temporary[1032];
 static bool range(float v,float low,float high){return v>=low&&v<=high;}
 static bool valid(V v){return range(v.x,-1.e6f,1.e6f)&&range(v.y,-1.e6f,1.e6f)&&range(v.z,-1.e6f,1.e6f);}
 static bool valid(Paint p){
  Surface s=p.surface;
  if(!valid(p.shift))return false;
  // The all-zero sentinel is the identity. Reject non-unit rotations
  // before they can affect bounds, collision tests or contact anchors.
  Q q=p.orientation;
  if(p.turned()){
   if(!range(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w,.999998f,1.000002f))return false;
  }else if(q.w!=0)return false;
  return (!p.part||(p.form==BLOCK&&p.part>0&&p.part<2048&&(p.part&15)>=1&&(p.part&15)<=SHELVES))&&s.kind>=0&&s.kind<materialCount&&p.form>=BLOCK&&p.form<=CUBOID&&p.validSpan()&&range(p.kg,.000001f,1.e9f)&&range(s.bond,0,10)
   &&range(s.hardness,.05f,10)&&range(s.friction,0,2)&&range(s.restitution,0,1);
 }
 // Packed size table begins immediately after the used records, independent
 // of MAX_N. Read it only after checking n and the exact file length.
 u32 spanOffset(int i)const{return header+data.n*sizeof(Record)+i*sizeof(V);}
 u32 memberOffset(int i)const{return spanOffset(data.n)+i*sizeof(Member);}
 u32 shiftOffset(int i)const{return memberOffset(data.n)+i*sizeof(V);}
 u32 jointOffset(int k)const{
  return shiftOffset(data.n)+sizeof(int)+k*(data.version>=22?sizeof(Connection):data.version>=21?36:data.version>=18?16:sizeof(LegacyJoint));
 }
 int jointCount()const{
  if(data.version<13)return 0;
  int n;memcpy(&n,(const byte*)&data+shiftOffset(data.n),sizeof(n));return n;
 }
 int flexFlag()const{
  if(data.version<14)return 0;
  int flag;memcpy(&flag,(const byte*)&data+jointOffset(jointCount()),sizeof(flag));return flag;
 }
 u32 nameOffset(int i)const{return jointOffset(jointCount())+sizeof(int)+i*sizeof(ObjectName);}
 u32 transformOffset(int i)const{return nameOffset(data.n)+i*sizeof(Transform);}
 int cubeFlag()const{
  if(data.version<17)return 0;
  int flag;memcpy(&flag,(const byte*)&data+transformOffset(data.n),sizeof(flag));return flag;
 }
 ObjectName objectName(int i)const{
  ObjectName result={};
  if(data.version>=15)memcpy(&result,(const byte*)&data+nameOffset(i),sizeof(result));
  return result;
 }
 u32 mitreOffset(int i)const{return transformOffset(data.n)+sizeof(int)+i*sizeof(Mitre);}
 u32 size()const{
  if(data.n<0||data.n>MAX_N)return 0;
  if(data.version<11)return spanOffset(0);
  if(data.version==11)return memberOffset(0);
  if(data.version==12)return shiftOffset(0);
  int count=jointCount();
  if(count<0||count>MAX_CONNECTIONS)return 0;
  if(data.version>=19)return mitreOffset(data.n)+(data.version>=21?sizeof(WearSettings):0);
  if(data.version>=16)return transformOffset(data.n)+(data.version>=17?sizeof(int):0);
  if(data.version==15)return nameOffset(data.n);
  return jointOffset(count)+(data.version==14?sizeof(int):0);
 }
 Paint ink(int i)const{
  auto& p=data.blocks[i].paint;
  Paint result={p.surface,p.kg,p.form,p.recipe,p.part};
  if(data.version>=19)memcpy(&result.mitre,(const byte*)&data+mitreOffset(i),sizeof(Mitre));
  if(data.version>=16){
   Transform t;
   memcpy(&t,(const byte*)&data+transformOffset(i),sizeof(t));
   result.orientation=t.orientation;result.diameter=t.diameter;
  }
  if(data.version>=13)memcpy(&result.shift,(const byte*)&data+shiftOffset(i),sizeof(V));
  if(data.version>=12)memcpy(&result.member,(const byte*)&data+memberOffset(i),sizeof(Member));
  if(data.version>=11)memcpy(&result.span,(const byte*)&data+spanOffset(i),sizeof(V));
  return result;
 }
 u32 checksum()const{
  const byte* bytes=(const byte*)&data;
  u32 value=2166136261u;
  for(u32 i=12,end=size();i<end;++i)value=(value^bytes[i])*16777619u;
  return value;
 }
 bool reserve(Cell anchor,Cell extent){
  return visitCells(anchor,extent,[&](Cell c){
   auto& flag=used[address(c)];if(flag)return false;flag=1;return true;
  });
 }
 bool verify(u32 length){
  const Data& d=data;
  if(length<header||d.magic!=0x31584253u||(d.version<9||d.version>24)||d.spatialMM<10||d.spatialMM>500||!d.limits.valid()||d.n>d.limits.blocks||!d.recipes.valid()||!d.impact.valid()||(!d.nodes&&d.impact.enabled)||!d.air.valid()||!d.dims.valid()||!d.detail.valid()||d.nodes<0||d.nodes>1||d.quality<0||d.quality>2||
    d.n<0||d.n>MAX_N||d.count<0||d.count>MAX_SHOTS||d.phase<0||d.phase>3||
    d.preset<0||d.preset>4||(d.version>=13&&length<jointOffset(0))||length!=size()||checksum()!=d.checksum)return false;
  if(d.version>=14){
   int flag=flexFlag();
   if((d.version==24?(!Options::validSections(flag)||flag<5):d.version==23?flag!=Options::waveModel:flag<0||flag>1)||(flag&&d.nodes)||(!flag&&d.version==14))return false;
  }
  if(d.version==17&&(cubeFlag()!=1||d.nodes))return false;
  if(d.version>=18&&(d.nodes||cubeFlag()<0||cubeFlag()>1))return false;
  if(d.duration<1||d.duration>60||d.hz<10||d.hz>1000||d.rate<1||d.rate>d.hz||
    d.sub<1||d.sub>8||d.iterations<1||d.iterations>8||!range(d.gravity,0,50)||
    !range(d.drag,0,3)||!range(d.friction,0,1)||!range(d.restitution,0,1)||!range(d.strength,.1f,5))return false;
  memset(used,0,sizeof(used));
  for(int i=0;i<d.n;i++){
   auto& b=d.blocks[i];
   if(d.version==9&&b.paint.part)return false;
   int slot=b.paint.recipe;
   if(slot&&(!d.recipes.has(slot)||d.recipes.get(slot).surface.kind!=b.paint.surface.kind))return false;
   Paint p=ink(i);
   if(!valid(p)||((p.form||p.shifted())&&d.nodes)||(p.form==CUBOID&&d.version<11))return false;
   if(p.form!=CUBOID&&(p.span.x!=0||p.span.y!=0||p.span.z!=0))return false;
   if(d.version>=15&&!objectName(i).valid())return false;
   if(!reserve(b.cell,d.version>=15?Cell{1,1,1}:footprint(p)))return false;
  }
  for(int i=0;i<d.count;i++){
   Event e=d.events[i];
   if(!valid(e.p)||!valid(e.dir)||!range(e.delay,0,5)||!range(e.power,0,80)||
      !range(e.radius,0,12)||!range(e.mass,0,6000000)||e.material<0||e.material>materialCount||!range(e.speed,0,1000))return false;
   if(e.projectile==1){
    if(!range(e.diameter,.05f,d.limits.diameter)||!d.recipes.matches(e)||!e.validBall(d.limits)||ab(e.mass-e.massKg())>.00001f*e.massKg())return false;
   }else if(e.projectile!=0||e.radius<.5f||e.power<1)return false;
  }
  return d.version<13||verifyAssembly();
 }
 bool encode(const Scene& scene,const Options& settings){
  if(!settings.validFlex())return false;
  if(scene.jointCount<0||scene.jointCount>MAX_CONNECTIONS)return false;
  if(scene.n<0||scene.n>MAX_N||scene.count<0||scene.count>MAX_SHOTS)return false;
  memset(&data,0,sizeof(data));Data& d=data;
  d.magic=0x31584253u;d.version=9;d.spatialMM=settings.spatialMM;d.limits=scene.limits;d.recipes=scene.recipes;d.impact=settings.impact;d.air=settings.air;d.dims=scene.dims;d.detail=settings.detail;d.nodes=settings.nodes;d.quality=settings.quality;d.n=scene.n;d.count=scene.count;d.phase=scene.phase;d.preset=scene.preset;
  d.duration=settings.duration;d.hz=settings.hz;d.rate=settings.rate;d.sub=settings.sub;d.iterations=settings.iterations;
  d.gravity=settings.gravity;d.drag=settings.drag;d.friction=settings.friction;d.restitution=settings.restitution;d.strength=settings.strength;
  for(int i=0;i<d.count;i++){
   d.events[i]=scene.events[i];
   if(d.events[i].projectile)d.events[i].mass=d.events[i].massKg();
   if(d.events[i].projectile&&!d.events[i].diameter)d.events[i].diameter=defaultDiameter;
  }
  // Use the oldest compatible layout. A collision of rounded footprints
  // only changes the layout; verifyAssembly still checks the real volumes.
  bool compact=false,transformed=false,mitred=false;
  memset(used,0,sizeof(used));
  for(int i=0;i<d.n;i++){
   Paint p=scene.paint(i);
   if(!valid(p)||!valid(scene.home[i]))return false;
   d.blocks[i]={gridCell(scene.home[i],scene.phase),{p.surface,p.kg,p.form,p.recipe,p.part}};
   mitred|=p.mitre.any();
   if(p.turned()||p.diameter!=0)transformed=true;
   if(!compact&&(scene.name[i].value[0]||!reserve(d.blocks[i].cell,footprint(p))))compact=true;
   if(p.shifted())d.version=13;
   else if(p.member.kind&&d.version<12)d.version=12;
   else if(p.form==CUBOID&&d.version<11)d.version=11;
   else if(p.part&&d.version==9)d.version=10;
  }
  if(scene.jointCount)d.version=13;
  if(settings.flex)d.version=14;
  if(compact)d.version=15;
  if(transformed)d.version=16;
  if(settings.realisticCubes)d.version=17;
  for(int k=0;k<scene.jointCount;k++){
   const auto& c=scene.joints[k];
   if(!c.validFastener())return false;
   if(tetherJoint(c.kind))d.version=20;
   else if(c.kind!=WELD&&d.version<18)d.version=18;
  }
  if(mitred&&d.version<19)d.version=19;
  if(!settings.nodes&&settings.wear.flags&&scene.jointCount)d.version=21;
  for(int k=0;k<scene.jointCount;k++)if(!scene.joints[k].stop.empty())d.version=21;
  for(int k=0;k<scene.jointCount;k++)if(scene.joints[k].manual())d.version=22;
  if(settings.subdivision())d.version=24;
  else if(settings.waves())d.version=23; // v22 layout with explicit model bits
  if(d.version>=13){
   byte* bytes=(byte*)&data;
   memcpy(bytes+shiftOffset(0),scene.shift,d.n*sizeof(V));
   memcpy(bytes+shiftOffset(d.n),&scene.jointCount,sizeof(int));
   if(d.version>=21){
    for(int k=0;k<scene.jointCount;k++)
     memcpy(bytes+jointOffset(k),scene.joints+k,jointOffset(k+1)-jointOffset(k));
    memcpy(bytes+mitreOffset(d.n),&settings.wear,sizeof(WearSettings));
   }else if(d.version>=18){
    for(int k=0;k<scene.jointCount;k++)memcpy(bytes+jointOffset(k),scene.joints+k,16);
   }
   else for(int k=0;k<scene.jointCount;k++){
    const auto& c=scene.joints[k];
    LegacyJoint old={c.a,c.b,c.limit};
    memcpy(bytes+jointOffset(k),&old,sizeof(old));
   }
   if(d.version>=14)memcpy(bytes+jointOffset(scene.jointCount),&settings.flex,sizeof(int));
   if(d.version>=15)for(int i=0;i<d.n;i++){
    int len=scene.name[i].length();
    if(len<0)return false;
    if(len)memcpy(bytes+nameOffset(i),scene.name[i].value,len);
   }
   if(d.version>=16)for(int i=0;i<d.n;i++){
    Transform t={scene.orientation[i],scene.diameter[i]};
    memcpy(bytes+transformOffset(i),&t,sizeof(t));
   }
   if(d.version>=19)memcpy(bytes+mitreOffset(0),scene.mitre,d.n*sizeof(Mitre));
   if(d.version>=17)memcpy(bytes+transformOffset(d.n),&settings.realisticCubes,sizeof(int));
  }
  if(d.version>=12)for(int i=0;i<d.n;i++)
   memcpy((byte*)&data+memberOffset(i),scene.member+i,sizeof(Member));
  if(d.version>=11)for(int i=0;i<d.n;i++)if(scene.form[i]==CUBOID)
   memcpy((byte*)&data+spanOffset(i),scene.span+i,sizeof(V));
  d.checksum=checksum();return verify(size());
 }
 void unpack(Scene& scene,Options& o){
  const Data& d=data;
  scene.limits=d.limits;scene.recipes=d.recipes;
  scene.dims=d.dims;o.unitScale=d.dims.unit();scene.n=d.n;scene.count=d.count;scene.phase=d.phase;scene.preset=d.preset;
  for(int i=0;i<scene.count;i++)scene.events[i]=d.events[i];
  for(int i=0;i<scene.n;i++){scene.home[i]=position(d.blocks[i].cell,d.phase);scene.set(i,ink(i));scene.name[i]=objectName(i);}
  scene.jointCount=jointCount();
  o.wear={};
  if(d.version>=21){
   for(int k=0;k<scene.jointCount;k++){
    scene.joints[k]={};
    memcpy(scene.joints+k,(const byte*)&data+jointOffset(k),jointOffset(k+1)-jointOffset(k));
   }
   memcpy(&o.wear,(const byte*)&data+mitreOffset(d.n),sizeof(WearSettings));
  }else if(d.version>=18){
   for(int k=0;k<scene.jointCount;k++){
    scene.joints[k]={};memcpy(scene.joints+k,(const byte*)&data+jointOffset(k),16);
   }
  }
  else for(int k=0;k<scene.jointCount;k++){
   LegacyJoint old;
   memcpy(&old,(const byte*)&data+jointOffset(k),sizeof(old));
   scene.joints[k]={old.a,old.b,old.limit};
  }
  o.realisticCubes=cubeFlag();o.flex=flexFlag();o.spatialMM=d.spatialMM;o.impact=d.impact;o.air=d.air;o.detail=d.detail;o.nodes=d.nodes!=0;o.quality=d.quality;
  if(o.nodes){o.video=false;o.device=0;}
  o.duration=d.duration;o.hz=d.hz;o.rate=d.rate;o.sub=d.sub;o.iterations=d.iterations;
  o.gravity=d.gravity;o.drag=d.drag;o.friction=d.friction;o.restitution=d.restitution;o.strength=d.strength;
 }
 // A v13+ file may have disjoint grid reservations but overlapping physical
 // pieces. Check it in isolation before touching the scene or its history.
 struct AssemblyCheck {
  Scene s;
  SolidSweep sweep;
  static constexpr u32 slots=1u<<18;
  static_assert(slots>=2*MAX_CONNECTIONS);
  // Store index + 1. Keep the layer as the pair representative once
  // present. Its nominal U,V never reserve a point fastener's site.
  u32 pairs[slots],sites[slots];
  static u32 pairKey(Connection c){return minv(c.a,c.b)*MAX_N+maxv(c.a,c.b);}
  bool claim(int k){
   auto c=s.joints[k];
   u32 key=pairKey(c),pos=hash32(key)&(slots-1);
   while(pairs[pos]){
    auto other=s.joints[pairs[pos]-1];
    if(pairKey(other)==key){
     if(c.kind==WELD||other.kind==WELD)return false;
     if(surfaceJoint(c.kind)&&surfaceJoint(other.kind))return false;
     break;
    }
    pos=(pos+1)&(slots-1);
   }
   if(!pairs[pos]||surfaceJoint(c.kind))pairs[pos]=k+1;
   if(c.kind==WELD||surfaceJoint(c.kind))return true;
   auto siteKey=[&](Connection x)->u32{
    return tetherJoint(x.kind)?tetherSiteKey(s,x).hash():101u*x.u+x.v;
   };
   u32 site=siteKey(c);
   pos=hash32(key^hash32(site))&(slots-1);
   while(sites[pos]){
    auto other=s.joints[sites[pos]-1];
    if(pairKey(other)==key&&tetherJoint(other.kind)==tetherJoint(c.kind)&&siteKey(other)==site&&
       (!tetherJoint(c.kind)||tetherSiteKey(s,other)==tetherSiteKey(s,c)))return false;
    pos=(pos+1)&(slots-1);
   }
   sites[pos]=k+1;
   return true;
  }
  bool valid(bool anchorsOnly,bool expectFasteners){
   bool check=false;
   for(int i=0;i<s.n;i++)if(anchorsOnly||s.shifted(i)){
    if(!fitsMap(s,i))return false;
    check=true;
   }
   if(check&&!sweep.pairs(s,[&](int a,int b){
    return (!anchorsOnly&&!s.shifted(a)&&!s.shifted(b))||!solidsOverlap(s,a,b);
   }))return false;
   memset(pairs,0,sizeof(pairs));
   if(expectFasteners)memset(sites,0,sizeof(sites));
   bool hasFasteners=false;
   for(int k=0;k<s.jointCount;k++){
    Connection c=s.joints[k];
    int a=minv(c.a,c.b),b=maxv(c.a,c.b);
    if(a<0||b>=s.n||a==b||!range(c.limit,.01f,1.e8f))return false;
    if(c.kind!=WELD)hasFasteners=true;
    JointSite site={};
    if(!c.validFastener()||!jointSite(s,c,site)||!claim(k))return false;
   }
   return hasFasteners==expectFasteners;
  }
 };
 bool verifyAssembly(){
  AssemblyCheck* test=(AssemblyCheck*)malloc(sizeof(AssemblyCheck));
  if(!test)return false;
  Options tmp={};unpack(test->s,tmp);
  bool typed=data.version>=18;
  if(data.version==19){
   typed=test->s.hasFasteners();
   bool found=false;
   for(int i=0;i<test->s.n;i++)found|=test->s.mitre[i].any();
   if(!found){free(test);return false;}
  }
  bool tether=false;
  for(int k=0;k<test->s.jointCount;k++)tether|=tetherJoint(test->s.joints[k].kind);
  if(data.version>=21)typed=test->s.hasFasteners();
  bool ok=tmp.wear.valid()&&(data.version>=21||tether==(data.version==20))&&test->valid(data.version>=15,typed);
  free(test);return ok;
 }
 void quick(int slot){
  char name[64];formatText(name,"SimBox-Map-%02d.sbx",slot);
  int i=0;do{path[i]=PathChar(name[i]);}while(name[i++]);
 }
#ifdef _WIN32
 // Win64 OPENFILENAMEW. Keep the existing header-free Win32 host ABI.
 struct Dialog {
  u32 size;void *owner,*instance;const wchar_t* filter;wchar_t* custom;
  u32 customSize,index;wchar_t* file;u32 maxFile;wchar_t* fileTitle;u32 maxTitle;
  const wchar_t *dir,*title;u32 flags;unsigned short offset,ext;
  const wchar_t* defaultExt;void *user,*hook;const wchar_t* templateName;
  void* reserved;u32 reservedWord,other;
 };
 bool choose(bool save,void *owner,int slot){
  static_assert(sizeof(Dialog)==152);
  void* dll=lib("comdlg32.dll");if(!dll)return false;
  auto dialog=(int(*)(Dialog*))sym(dll,save?"GetSaveFileNameW":"GetOpenFileNameW");
  if(save)quick(slot);else path[0]=0;
  Dialog d={};d.size=sizeof(d);d.owner=owner;d.file=path;d.maxFile=1024;d.index=1;
  d.filter=L"SimBox (*.sbx)\0*.sbx\0";d.defaultExt=L"sbx";
  d.flags=0x80000|0x800|8|4|(save?2:0x1000);
  bool ok=dialog&&dialog(&d);FreeLibrary(dll);return ok;
 }
#endif
 bool exists()const{
#ifdef _WIN32
  void *f=CreateFileW(path,0,7,nullptr,3,0x80,nullptr);
  if(f==(void*)-1)return false;
  CloseHandle(f);return true;
#else
  return access(path,F_OK)==0;
#endif
 }
 bool write(){
  int n=0;while(n<1023&&path[n]){temporary[n]=path[n];++n;}
  if(n==0||path[n])return false;
  const char suffix[]=".tmp";
  for(int i=0;i<5;i++)temporary[n+i]=PathChar(suffix[i]);
  u32 bytes=size();
#ifdef _WIN32
  void* f=CreateFileW(temporary,0x40000000,0,nullptr,1,0x80,nullptr);
  if(f==(void*)-1)return false;
  u32 done=0;bool ok=WriteFile(f,&data,bytes,&done,nullptr)&&done==bytes;
  ok=CloseHandle(f)&&ok;
  if(ok&&MoveFileExW(temporary,path,9))return true;
  DeleteFileW(temporary);
#else
  FILE* f=fopen(temporary,"wbx");if(!f)return false;
  bool ok=fwrite(&data,1,bytes,f)==bytes;
  ok=fclose(f)==0&&ok;
  if(ok&&!rename(temporary,path))return true;
  remove(temporary);
#endif
  return false;
 }
 bool read(){
  u32 bytes=0;byte extra;
#ifdef _WIN32
  void* f=CreateFileW(path,0x80000000,1,nullptr,3,0x80,nullptr);if(f==(void*)-1)return false;
  u32 tail=0;bool ok=ReadFile(f,&data,sizeof(data),&bytes,nullptr)&&ReadFile(f,&extra,1,&tail,nullptr)&&!tail;
  CloseHandle(f);
#else
  FILE* f=fopen(path,"rb");if(!f)return false;
  bytes=u32(fread(&data,1,sizeof(data),f));
  bool ok=fread(&extra,1,1,f)==0&&!ferror(f);fclose(f);
#endif
  // Check legacy bytes before expanding records backwards in place.
  if(ok&&bytes>=12&&data.version==8){
   constexpr u32 old=header-4;
   if(bytes<old||data.n<0||data.n>MAX_N||bytes!=old+sizeof(Record)*data.n||data.impact.enabled>1)return false;
   byte* p=(byte*)&data;u32 sum=2166136261u;
   for(u32 i=12;i<bytes;i++)sum=(sum^p[i])*16777619u;
   if(data.checksum!=sum)return false;
   for(u32 j=bytes;j>old;j--)p[j+3]=p[j-1];
   data.spatialMM=40;data.version=9;data.checksum=checksum();bytes=size();
  }
  if(ok&&bytes>=12&&data.version>=1&&data.version<=7){
   u32 at=data.version==1?68:data.version==2?76:data.version>=5?128:120;
   u32 stride=data.version<4?48:data.version==4?52:56,record=data.version>=5?40:36,blocks=at+stride*MAX_SHOTS+(data.version==7?36:data.version==6?20:0);
   if(bytes<blocks||data.n<0||data.n>MAX_N||bytes!=blocks+record*data.n)return false;
   byte* p=(byte*)&data;u32 sum=2166136261u;
   for(u32 i=12;i<bytes;i++)sum=(sum^p[i])*16777619u;
   if(data.checksum!=sum)return false;
   Atmosphere air=Atmosphere::standard();
   ImpactConfig impact=ImpactConfig::standard();
   if(data.version>=6)memcpy(&air,p+128+56*MAX_SHOTS,sizeof(air));
   if(data.version==7)memcpy(&impact,p+128+56*MAX_SHOTS+20,sizeof(impact));
   for(int k=data.n-1;k>=0;k--){
    for(int j=int(record)-1;j>=0;j--)p[header+sizeof(Record)*k+j]=p[blocks+record*k+j];
    data.blocks[k].paint.recipe=data.blocks[k].paint.part=0;
    if(data.version<5)data.blocks[k].paint.form=BLOCK;
   }
   for(int k=MAX_SHOTS-1;k>=0;k--){
    for(int j=int(stride)-1;j>=0;j--)p[128+sizeof(Event)*k+j]=p[at+stride*k+j];
    data.events[k].ball={};
    if(stride==48)data.events[k].diameter=data.events[k].projectile?defaultDiameter:0;
    if(data.version<5)data.events[k].material=0;
   }
   data.air=air;data.impact=impact;data.limits=Limits::standard();data.recipes={};
   if(data.version<5)data.dims=Dimensions::standard();
   if(data.version==1){data.nodes=0;data.quality=1;}
   if(data.version<3){
    data.detail=Detail::standard();data.detail.depth=0;data.detail.fatigue=0;
   }
   if(data.impact.enabled>1)return false;
   data.spatialMM=40;data.version=9;data.checksum=checksum();bytes=size();
  }
  return ok&&verify(bytes);
 }
};
