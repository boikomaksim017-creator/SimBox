#pragma once
#include "disk.hpp"

// Little-endian Ogawa v1, AbcCoreOgawa v0. Only the PolyMesh subset used
// by replay is written. Keep the payload on disk, with 64-bit references
// to the samples in memory. The root is committed after the final sample.
namespace abc {
template<class T> struct Buffer {
 T* p;u32 n,capacity;
 bool reserve(u32 need){
  if(need<=capacity)return true;
  if(need>0x7fffffffu/sizeof(T))return false;
  u32 size=maxv(need,capacity+capacity/2+64);
  T* next=(T*)malloc(usize(size)*sizeof(T));
  if(!next)return false;
  if(n)memcpy(next,p,usize(n)*sizeof(T));
  free(p);p=next;capacity=size;return true;
 }
 bool append(const T* src,u32 count){
  if(!count)return true;
  if(!reserve(n+count))return false;
  memcpy(p+n,src,usize(count)*sizeof(T));n+=count;return true;
 }
 bool add(T v){return append(&v,1);}
 void clear(){free(p);*this={};}
};
struct Bytes:Buffer<byte>{
 bool valid;
 void reset(){n=0;valid=true;}
 void raw(const void* ptr,u32 size){if(!append((const byte*)ptr,size))valid=false;}
 template<class T> void value(T v){raw(&v,sizeof(v));}
 void string(const char* x){
  u32 len=0;while(x[len])++len;value(len);raw(x,len);
 }
 void object(const char* name,const char* meta){
  string(name);value(byte(255));string(meta);
 }
 // Inline metadata (index 255), 32-bit size fields. No implicit
 // leading/trailing repetitions: unchanged samples share a data offset.
 void property(const char* name,const char* meta,u32 flags=0,u32 samples=0,u32 clock=0){
  value(0x0ff00008u|flags|(clock?0x100u:0)|(samples==1?0x800u:0));
  if(samples)value(samples);
  if(clock)value(clock);
  string(name);string(meta);
 }
};

// Alembic numeric array sample key: MurmurHash3 x64 128, seed zero.
// Algorithm by Austin Appleby (public domain).
struct Key {
 u64 a,b;
 static u64 rol(u64 x,int n){return (x<<n)|(x>>(64-n));}
 static u64 finish(u64 x){
  x=(x^(x>>33))*0xff51afd7ed558ccdULL;
  x=(x^(x>>33))*0xc4ceb9fe1a85ec53ULL;
  return x^(x>>33);
 }
 static Key of(const void* ptr,u32 len){
  const byte* data=(const byte*)ptr;
  constexpr u64 c=0x87c37b91114253d5ULL,d=0x4cf5ad432745937fULL;
  u64 a=0,b=0;
  for(u32 at=0;at<len;at+=16){
   u64 x=0,y=0;u32 n=minv(16u,len-at);
   memcpy(&x,data+at,minv(n,8u));if(n>8)memcpy(&y,data+at+8,n-8);
   a^=rol(x*c,31)*d;
   if(n==16)a=(rol(a,27)+b)*5+0x52dce729;
   b^=rol(y*d,33)*c;
   if(n==16)b=(rol(b,31)+a)*5+0x38495ab5;
  }
  a^=len;b^=len;a+=b;b+=a;
  a=finish(a);b=finish(b);a+=b;return {a,a+b};
 }
 bool same(Key k)const{return a==k.a&&b==k.b;}
};

constexpr u64 dataFlag=1ULL<<63;
struct Archive {
 Temp out;u64 offset;bool ok;
 char name[96];
 bool start(){
  int number=0;
  if(!Disk::numbered(out,name,"SimBox-Replay-%03d.abc",number))return false;
  byte header[16]={'O','g','a','w','a',0,0,1};
  offset=0;ok=true;write(header,16);return ok;
 }
 void cancel(){
  if(out.f){out.close();Disk::erase(name);}
 }
 void write(const void* p,u32 n){
  if(ok&&n&&!out.put(p,n))ok=false;
  offset+=n;
 }
 u64 data(const void* p,u32 n,const Key* key=nullptr){
  if(!n)return dataFlag;
  u64 loc=offset|dataFlag,size=n+(key?16u:0u);
  write(&size,8);if(key)write(key,16);write(p,n);return loc;
 }
 u64 group(const u64* refs,u64 n){
  u64 loc=offset;write(&n,8);write(refs,u32(n*8));return loc;
 }
 template<usize N> u64 group(const u64 (&refs)[N]){return group(refs,N);}
 u64 header(const Bytes& b){if(!b.valid)ok=false;return data(b.p,b.n);}
 u64 objectEnd(Bytes& children,Key properties,Key descendants={}){
  children.value(properties);children.value(descendants);return header(children);
 }
 bool seal(u64 top,Bytes& times){
  u32 version=0,library=10808;
  const char meta[]="_ai_Application=SimBox;_ai_Description=Replay in metres";
  u64 root[]={data(&version,4),data(&library,4),top,data(meta,sizeof(meta)-1),header(times),dataFlag};
  u64 at=group(root);
  if(!ok)return false;
  byte head[16]={'O','g','a','w','a',255,0,1};memcpy(head+8,&at,8);
#ifdef _WIN32
  if(!SetFilePointerEx(out.f,0,nullptr,0)||!out.put(head,16)||!FlushFileBuffers(out.f))return false;
#else
  if(fseeko(out.f,0,SEEK_SET)||!out.put(head,16)||fflush(out.f)||fsync(fileno(out.f)))return false;
#endif
  out.close();return true;
 }
};

enum Field {POINTS,INDICES,COUNTS,BOUNDS,IDS,FIELDS};
struct Sample {double time;u64 ref[FIELDS];};
struct Track {
 Buffer<Sample> samples;
 struct Last {Key key;u32 size;bool changed;} last[FIELDS];
 void put(Archive& out,Sample& row,Field f,const void* ptr,u32 size){
  auto& previous=last[f];
  Key key=Key::of(ptr,size);
  if(samples.n&&size==previous.size&&previous.key.same(key))
   row.ref[f]=samples.p[samples.n-1].ref[f];
  else{
   row.ref[f]=out.data(ptr,size,&key);
   previous={key,size,samples.n!=0};
  }
 }
 // Rank-one numeric arrays have an empty dimensions record after each
 // sample. Their lengths are inferred from the payload, including when
 // a fracture changes the topology.
 u64 field(Archive& out,Bytes& h,Buffer<u64>& refs,Field f,const char* name,
           const char* meta,u32 pod,u32 extent,u32 clock){
  bool array=f!=BOUNDS;
  u32 count=last[f].changed||f==POINTS?samples.n:1;
  h.property(name,meta,(array?2:1)|(pod<<4)|(extent<<12)|(array?0:0x400),count,clock);
  refs.n=0;
  if(!refs.reserve(count*(array?2:1))){out.ok=false;return 0;}
  for(u32 i=0;i<count;i++){
   refs.p[refs.n++]=samples.p[i].ref[f];
   if(array)refs.p[refs.n++]=dataFlag;
  }
  return out.group(refs.p,refs.n);
 }
 u64 mesh(Archive& out,Bytes& h,Buffer<u64>& refs,Bytes& times,u32 clock){
  // Acyclic sampling includes exact fracture boundaries between frames.
  times.value(samples.n);times.value(1.7976931348623157e308/32.);
  times.value(samples.n);
  for(u32 i=0;i<samples.n;i++)times.value(samples.p[i].time);
  h.reset();
  u64 ids=field(out,h,refs,IDS,"simbox_id","arrayExtent=1;geoScope=uni;isGeomParam=true;podExtent=1;podName=int32_t",6,1,clock);
  u64 params[]={ids,out.header(h)};
  h.reset();
  u64 properties[6];
  properties[0]=field(out,h,refs,POINTS,"P","geoScope=vtx;interpretation=point",10,3,clock);
  properties[1]=field(out,h,refs,INDICES,".faceIndices","",6,1,clock);
  properties[2]=field(out,h,refs,COUNTS,".faceCounts","",6,1,clock);
  properties[3]=field(out,h,refs,BOUNDS,".selfBnds","interpretation=box",11,6,clock);
  h.property(".arbGeomParams","");
  properties[4]=out.group(params);properties[5]=out.header(h);
  h.reset();h.property(".geom","schema=AbcGeom_PolyMesh_v1;schemaBaseType=AbcGeom_GeomBase_v1");
  u64 schema[]={out.group(properties),out.header(h)};
  h.reset();
  u64 obj[]={out.group(schema),out.objectEnd(h,Key::of(samples.p,samples.n*sizeof(Sample)))};
  return out.group(obj);
 }
};
inline bool finish(Archive& out,Track* tracks,int count){
 Bytes h={},names={},times={};Buffer<u64> refs={};
 names.reset();times.reset();
 times.value(u32(1));times.value(1.);times.value(u32(1));times.value(0.);
 // An identity Xform above each animated mesh is the conventional
 // hierarchy for the Blender Alembic importer.
 byte yes=1;Key key=Key::of(&yes,1);
 u64 value=out.data(&yes,1,&key);
 h.reset();h.property(".inherits","",1|0x400|(1<<12),1);
 u64 props[]={out.group(&value,1),out.header(h)};
 h.reset();h.property(".xform","schema=AbcGeom_Xform_v3");
 u64 transform[]={out.group(props),out.header(h)};
 u64 identity=out.group(transform);
 Buffer<u64> top={};if(!top.add(0))out.ok=false;
 for(int i=0;i<count&&out.ok;i++){
  char title[48];formatText(title,"SimBox_%03d",i+1);
  names.object(title,"schema=AbcGeom_Xform_v3;schemaObjTitle=AbcGeom_Xform_v3:.xform");
  u64 mesh=tracks[i].mesh(out,h,refs,times,i+1);
  h.reset();formatText(title,"SimBox_%03dShape",i+1);
  h.object(title,"schema=AbcGeom_PolyMesh_v1;schemaBaseType=AbcGeom_GeomBase_v1;schemaObjTitle=AbcGeom_PolyMesh_v1:.geom");
  u64 xform[]={identity,mesh,out.objectEnd(h,key,Key::of(&mesh,8))};
  if(!top.add(out.group(xform)))out.ok=false;
 }
 if(out.ok&&!top.add(out.objectEnd(names,{},Key::of(top.p,top.n*8))))out.ok=false;
 bool done=out.ok&&out.seal(out.group(top.p,top.n),times);
 h.clear();names.clear();times.clear();top.clear();refs.clear();
 return done;
}
}
