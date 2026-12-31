#pragma once
#include "compute.hpp"
#include "disk.hpp"
#include "impact_audio.hpp"

// Baseline JPEG, 4:2:0. A small canonical table for AC coefficients
// reserves short codes for EOB and the common low-frequency symbols.
// All images are independent and carry their own quantizer and tables.
struct Jpeg {
 byte* output;
 u32 capacity,pos,buffer;
 int bits,dc[3];
 float basis[8][8];byte q[64];
 int ac[256],length[256];
 void put(int b){if(pos<capacity)output[pos++]=byte(b);}
 void word(int n){put(n>>8);put(n);}
 void emit(int x,int n){
  buffer=(buffer<<n)|(u32(x)&((1u<<n)-1));bits+=n;
  while(bits>=8){
   bits-=8;byte c=byte(buffer>>bits);put(c);if(c==255)put(0);
  }
 }
 void symbol(int s){emit(ac[s],length[s]);}
 void coefficient(int value,int run){
  int k=value<0?-value:value,n=0;while(k){n++;k>>=1;}
  if(run<0)emit(n,4);else symbol(16*run+n);
  if(n)emit(value<0?value-1:value,n);
 }
 static constexpr byte zig[64]={
  0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,12,19,26,33,40,48,41,34,27,20,13,6,
  7,14,21,28,35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,58,59,52,45,38,31,
  39,46,53,60,61,54,47,55,62,63
 };
 void block(float* a,int channel){
  float t[64];int val[64];
  for(int row=0;row<8;row++)for(int x=0;x<8;x++){
   float z=0;for(int k=0;k<8;k++)z+=basis[x][k]*a[row*8+k];
   t[x*8+row]=z;
  }
  for(int x=0;x<8;x++)for(int y=0;y<8;y++){
   float z=0;for(int k=0;k<8;k++)z+=basis[y][k]*t[x*8+k];
   z/=q[8*y+x];val[8*y+x]=int(z+(z<0?-.5f:.5f));
  }
  coefficient(val[0]-dc[channel],-1);dc[channel]=val[0];
  int zeros=0;
  for(int j=1;j<64;j++){
   int v=val[zig[j]];
   if(!v){zeros++;continue;}
   while(zeros>=16){symbol(240);zeros-=16;}
   coefficient(v,zeros);zeros=0;
  }
  if(zeros)symbol(0);
 }
 bool encode(const byte* pixels,int w,int h){
  pos=bits=buffer=0;dc[0]=dc[1]=dc[2]=0;
  word(0xffd8);word(0xffe0);word(16);
  put('J');put('F');put('I');put('F');put(0);word(257);put(0);word(1);word(1);word(0);
  for(int i=0;i<8;i++)for(int j=0;j<8;j++){
   basis[i][j]=i?.5f*float(cos((2*j+1)*i*3.141592653589793/16)):.35355339f;
   q[8*i+j]=byte(3+(i*i+j*j)/3);
  }
  word(0xffdb);word(67);put(0);for(int i:zig)put(q[i]);
  word(0xffc0);word(17);put(8);word(h);word(w);put(3);
  for(int i=1;i<=3;i++){put(i);put(i==1?34:17);put(0);}
  word(0xffc4);word(2+17+12+17+162);put(0);
  for(int i=1;i<=16;i++)put(i==4?12:0);
  for(int i=0;i<12;i++)put(i);
  put(16);
  for(int i=1;i<=16;i++)put(i==2?1:i==4?6:i==9?155:0);
  put(0);ac[0]=0;length[0]=2;
  for(int k=1;k<=6;k++){put(k);ac[k]=3+k;length[k]=4;}
  int code=320;
  for(int run=0;run<16;run++)for(int n=1;n<=10;n++){
   int s=16*run+n;if(s<=6)continue;
   put(s);ac[s]=code++;length[s]=9;
  }
  put(240);ac[240]=code;length[240]=9;
  word(0xffda);word(12);put(3);for(int i=1;i<=3;i++){put(i);put(0);}put(0);put(63);put(0);
  for(int y=0;y<h;y+=16)for(int x=0;x<w;x+=16){
   float cb[64]={},cr[64]={};
   for(int sub=0;sub<4;sub++){
    float luma[64];
    for(int j=0;j<8;j++)for(int i=0;i<8;i++){
     int u=i+8*(sub%2),v=j+8*(sub/2);
     const byte* rgb=pixels+3*((h-1-minv(y+v,h-1))*w+minv(x+u,w-1));
     float l=.299f*rgb[0]+.587f*rgb[1]+.114f*rgb[2];
     luma[8*j+i]=l-128;int at=(v/2)*8+u/2;
     cb[at]+=.141f*(rgb[2]-l);cr[at]+=.17825f*(rgb[0]-l);
    }
    block(luma,0);
   }
   block(cb,1);block(cr,2);
  }
  if(bits)emit(255,8-bits);
  word(0xffd9);return pos<capacity;
 }
};

// Little-endian RIFF/AVI with an index for frame-accurate seeking.
struct Movie {
 int width,height,fps,frames,total,number,segment,firstNumber;
 bool sound;
 char name[96];
 Temp out;Jpeg jpeg;
 byte* pixels;
 struct Entry {u32 id,flags,offset,size;} index[7204];
 u32 words[128],at,used,count,base;
 static constexpr u32 tag(const char* p){
  return u32(p[0])|(u32(p[1])<<8)|(u32(p[2])<<16)|(u32(p[3])<<24);
 }
 void n(u32 value){words[at++]=value;}
 void id(const char* p){n(tag(p));}
 u32 list(const char* p){id("LIST");n(0);id(p);return at-2;}
 void done(u32 pos){words[pos]=4*(at-pos-1);}
 void header(int length){
  at=0;id("RIFF");n(used?used+16*count:0);id("AVI ");
  u32 head=list("hdrl");
  id("avih");n(56);n(1000000/fps);n(0);n(0);n(0x10);n(length);n(0);n(sound?2:1);
  n(0);n(width);n(height);for(int i=0;i<4;i++)n(0);
  u32 video=list("strl");id("strh");n(56);id("vids");id("MJPG");n(0);n(0);n(0);
  n(1);n(fps);n(0);n(length);n(width*height*3);n(~0u);n(0);n(0);n(width|(height<<16));
  id("strf");n(40);n(40);n(width);n(height);n(1+(24<<16));id("MJPG");n(width*height*3);
  for(int i=0;i<4;i++)n(0);done(video);
  if(sound){
   u32 audio=list("strl");id("strh");n(56);id("auds");n(0);n(0);n(0);n(0);
   n(4);n(96000);n(0);n(length*(24000/fps));n(4096);n(~0u);n(4);n(0);n(0);
   id("strf");n(16);n(1+(2<<16));n(24000);n(96000);n(4+(16<<16));done(audio);
  }
  done(head);
  u32 m=list("movi");base=4*(at-1);words[m]=used?used-base:4;
 }
 bool openSegment(){
  while(++number<=99999){
   formatText(name,"SimBox-Video-%03d.avi",number);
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
  if(!frames)firstNumber=number;
  segment=frames;used=count=0;header(0);used=4*at;
  return out.put(words,used);
 }
 bool start(int w,int h,int hz,int length,bool audio){
  width=w;height=h;fps=hz;total=length;frames=number=0;sound=audio;
  if(total<1||total>3601||w<16||h<16||w>3840||h>2160||!(hz==24||hz==30||hz==60))return false;
  pixels=(byte*)malloc(w*h*3);jpeg.capacity=w*h*4+65536;
  jpeg.output=(byte*)malloc(jpeg.capacity);
  if(!pixels||!jpeg.output||!openSegment()){cancel();return false;}
  return true;
 }
 bool chunk(const char* key,const void* p,u32 size){
  if(count>=7204)return false;
  u32 row[]={tag(key),size};index[count++]={row[0],16,used-base,size};
  used+=8+size+(size&1u);byte pad=0;
  return out.put(row,8)&&out.put(p,size)&&(!(size&1)||out.put(&pad,1));
 }
 bool finishSegment(){
  u32 row[]={tag("idx1"),16*count};
  if(!out.put(row,8)||!out.put(index,row[1]))return false;
  header(frames-segment);
#ifdef _WIN32
  if(!SetFilePointerEx(out.f,0,nullptr,0)||!out.put(words,4*at)||!FlushFileBuffers(out.f))return false;
#else
  if(fseeko(out.f,0,SEEK_SET)||!out.put(words,4*at)||fflush(out.f))return false;
#endif
  out.close();return true;
 }
 void cancel(){
  if(out.f){out.close();Disk::erase(name);}
  if(pixels)free(pixels);pixels=nullptr;
  if(jpeg.output)free(jpeg.output);jpeg.output=nullptr;
 }
 bool append(const FractureLog& log,V ear,V right){
  if(!jpeg.encode(pixels,width,height))return false;
  if(used>1800000000u&&(!finishSegment()||!openSegment()))return false;
  if(!chunk("00dc",jpeg.output,jpeg.pos))return false;
  if(sound){
   short samples[2000]={};int len=24000/fps;
   for(int i=0;i<len;i+=ImpactAudio::chunk)
    ImpactAudio::mix(samples+2*i,minv(ImpactAudio::chunk,len-i),log,double(frames)/fps+i/24000.,1,ear,right);
   if(!chunk("01wb",samples,4*len))return false;
  }
  if(++frames==total){
   if(!finishSegment())return false;
   cancel();
  }
  return true;
 }
};
