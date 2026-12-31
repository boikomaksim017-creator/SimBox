#pragma once
#include "world_fracture.hpp"

// Procedural impact transients. The source clock is simulation time.
// Re-rendering a range needs only the sorted cue log and the camera.
struct ImpactAudio {
 static constexpr int rate=24000,chunk=480;
 static void mix(short* pcm,int count,const FractureLog& log,double start,float speed,V ear,V right){
  float out[chunk*2]={};
  int voices=0;
  for(int j=log.first(float(start+count*speed/rate))-1;j>=0;j--){
   auto& c=log.cues[j];if(start-c.time>.46)break;
   bool glass=c.kind==4||c.kind==7;
   bool ring=glass||c.kind==3||c.type==SPARK;
   bool scrape=c.type==SCRAPE||c.type==SPARK;
   float life=ring?.36f:scrape?.24f:c.type==CRACK?.075f:.17f;
   if(start-c.time>life)continue;
   V d=c.p-ear;float distance=len(d);
   float pan=clamp(dot(unit(d),right),-.96f,.96f);
   float gain=(.08f+.42f*c.power)/(1+.13f*distance);
   float left=gain*root(.5f-.5f*pan),r=gain*root(.5f+.5f*pan);
   if(++voices>64)break;
   u32 seed=j*23777u+43;
   float freq=(glass?2200.f:c.kind==3?810.f:c.kind==2?310.f:c.kind==5?95.f:152.f)*(.72f+.56f*rnd(seed));
   for(int a=0;a<count;a++){
    float age=float(start-c.time+a*double(speed)/rate);
    if(age<0||age>=life)continue;
    float envelope=1-age/life;
    float cycle=age*freq*6.283185f;
    float tone=float(sin(cycle)+.48*sin(cycle*2.39f));
    float grit=2*rnd(seed+u32(age*(ring?10800:6800)))-1;
    float v=(scrape?grit:ring?.65f*tone+.36f*grit:.45f*tone+.77f*grit)*envelope*envelope;
    if(c.type==CRACK)v=grit*envelope*envelope;
    out[2*a]+=v*left;out[2*a+1]+=v*r;
   }
  }
  for(int k=0;k<count*2;k++)pcm[k]=short(31000*out[k]/(1+ab(out[k])));
 }
 bool tried,ready,active,muteDevice;double cursor;float lastSpeed;
 short samples[4][chunk*2];
#ifdef _WIN32
 struct Format {unsigned short pcm,channels;u32 hz,bps;unsigned short alignment,bits,extra;};
 struct Header {short* data;u32 size,recorded;usize user;volatile u32 flags;u32 loops;void* next;usize reserved;};
 static_assert(sizeof(Header)==48);
 Header headers[4];void* handle;
 u32 (*openWave)(void**,u32,Format*,usize,usize,u32);
 u32 (*prepare)(void*,Header*,u32),(*send)(void*,Header*,u32),(*release)(void*,Header*,u32);
 u32 (*reset)(void*),(*closeWave)(void*);
 bool open(){
  auto dll=lib("winmm.dll");if(!dll)return false;
  openWave=(decltype(openWave))sym(dll,"waveOutOpen");
  prepare=(decltype(prepare))sym(dll,"waveOutPrepareHeader");
  release=(decltype(release))sym(dll,"waveOutUnprepareHeader");
  send=(decltype(send))sym(dll,"waveOutWrite");
  reset=(decltype(reset))sym(dll,"waveOutReset");
  closeWave=(decltype(closeWave))sym(dll,"waveOutClose");
  if(!openWave||!prepare||!release||!send||!reset||!closeWave)return false;
  Format format={1,2,rate,rate*4,4,16,0};
  if(openWave(&handle,0xffffffffu,&format,0,0,0))return false;
  for(int k=0;k<4;k++){
   auto& h=headers[k];h.data=samples[k];h.size=chunk*4;
   if(prepare(handle,&h,sizeof(h))){while(k>0)release(handle,&headers[--k],sizeof(h));closeWave(handle);return false;}
  }
  return true;
 }
 int slot(){for(int k=0;k<4;k++)if(!(headers[k].flags&16))return k;return -1;}
 bool queue(int k){return !send(handle,&headers[k],sizeof(Header));}
 void flush(){reset(handle);}
 void shutdown(){
  if(!ready)return;flush();for(auto& h:headers)release(handle,&h,sizeof(h));closeWave(handle);ready=false;
 }
#else
 struct Spec {int hz;unsigned short format;byte channels,silence;unsigned short frames,pad;u32 size;void* callback,*user;};
 u32 device;
 u32 (*queued)(u32);void (*clearAudio)(u32),(*closeDevice)(u32);
 int (*send)(u32,const void*,u32);
 bool open(){
  auto dll=lib("libSDL2-2.0.so.0");if(!dll)return false;
  auto init=(int(*)(u32))sym(dll,"SDL_InitSubSystem");
  auto start=(u32(*)(const char*,int,Spec*,Spec*,int))sym(dll,"SDL_OpenAudioDevice");
  auto pause=(void(*)(u32,int))sym(dll,"SDL_PauseAudioDevice");
  queued=(decltype(queued))sym(dll,"SDL_GetQueuedAudioSize");
  send=(decltype(send))sym(dll,"SDL_QueueAudio");
  clearAudio=(decltype(clearAudio))sym(dll,"SDL_ClearQueuedAudio");
  closeDevice=(decltype(closeDevice))sym(dll,"SDL_CloseAudioDevice");
  if(!init||!start||!pause||!queued||!send||!clearAudio||!closeDevice||init(16))return false;
  Spec format={rate,0x8010,2,0,512};device=start(nullptr,0,&format,nullptr,0);
  if(!device)return false;
  pause(device,0);return true;
 }
 int slot(){return queued(device)<chunk*12?0:-1;}
 bool queue(int k){return !send(device,samples[k],chunk*4);}
 void flush(){clearAudio(device);}
 void shutdown(){if(ready){closeDevice(device);ready=false;}}
#endif
 void pause(){if(active){flush();active=false;}}
 void tick(const FractureLog& log,double t,float speed,V ear,V right){
  if(muteDevice)return;
  if(!tried){tried=true;ready=open();}
  if(!ready)return;
  if(!active||lastSpeed!=speed||cursor<t-.03*speed||cursor>t+.09*speed){
   if(active)flush();cursor=t;lastSpeed=speed;active=true;
  }
  for(int k=0;k<4&&cursor<t+.052*speed;k++){
   int i=slot();if(i<0)break;
   mix(samples[i],chunk,log,cursor,speed,ear,right);
   if(!queue(i)){pause();return;}
   cursor+=chunk*double(speed)/rate;
  }
 }
};
