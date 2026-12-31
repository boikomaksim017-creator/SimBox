#pragma once
#include "map_file.hpp"
#ifdef _WIN32
extern "C" int FlushFileBuffers(void*);
#endif

// All three paths are in the same directory. Publishing the small state
// file is the commit point, never the first write to the frame stream.
struct Disk {
 Temp io;
 static bool numbered(Temp& out,char (&name)[96],const char* pattern,int& number){
  while(++number<=99999){
   formatText(name,pattern,number);
#ifdef _WIN32
   out.f=CreateFileA(name,0x40000000,0,nullptr,1,0x80,nullptr);
   if(out.f!=(void*)-1)break;
   out.f=nullptr;
   void* test=CreateFileA(name,0,7,nullptr,3,0x80,nullptr);
   if(test==(void*)-1)return false;
   CloseHandle(test);
#else
   out.f=fopen(name,"wbx");if(out.f)break;
   if(errno!=EEXIST)return false;
#endif
  }
  if(!out.f)return false;
  return true;
 }
 bool open(const char* name,bool writing,bool fresh=false){
#ifdef _WIN32
  io.f=CreateFileA(name,writing?0xc0000000:0x80000000,0,nullptr,writing?(fresh?2:4):3,0x80,nullptr);
  if(io.f==(void*)-1)io.f=nullptr;
#else
  io.f=fopen(name,writing?(fresh?"w+b":"r+b"):"rb");
  if(!io.f&&writing&&!fresh)io.f=fopen(name,"w+bx");
#endif
  return io.f!=nullptr;
 }
 bool seek(u64 pos){
#ifdef _WIN32
  return SetFilePointerEx(io.f,pos,nullptr,0);
#else
  return !fseeko(io.f,pos,SEEK_SET);
#endif
 }
 bool read(void* data,u32 size){
#ifdef _WIN32
  u32 got;return ReadFile(io.f,data,size,&got,nullptr)&&got==size;
#else
  return fread(data,1,size,io.f)==size;
#endif
 }
 bool flush(){
#ifdef _WIN32
  return FlushFileBuffers(io.f);
#else
  return !fflush(io.f)&&!fsync(fileno(io.f));
#endif
 }
 static void erase(const char* name){
#ifdef _WIN32
  DeleteFileA(name);
#else
  remove(name);
#endif
 }
 static bool publish(const char* from,const char* to){
#ifdef _WIN32
  wchar_t a[128],b[128];
  int i=0;do{a[i]=from[i];}while(from[i++]);
  i=0;do{b[i]=to[i];}while(to[i++]);
  return MoveFileExW(a,b,9);
#else
  return !rename(from,to);
#endif
 }
 ~Disk(){io.close();}
};
