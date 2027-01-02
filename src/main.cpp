#include "app.hpp"
#ifdef _WIN32
using L=long long;
struct Rect{int left,top,right,bottom;};
struct Msg{H hwnd;u32 type;usize wp;L lp;u32 time;int x,y;u32 reserved;};
struct WindowClass{
 u32 style;L (*proc)(H,u32,usize,L);int extra,win;H module,icon,cursor,background;
 const wchar_t* menu;const wchar_t* name;
};
struct PixelFormat{
 unsigned short size,version;u32 flags;
 byte type,colorBits,red,rt,green,gt,blue,bt,alpha,at,accum,ar,ag,abits,aa,depth,stencil,aux,layer,res;
 u32 mask,visible,damage;
};
static_assert(sizeof(WindowClass)==72&&sizeof(Msg)==48&&sizeof(PixelFormat)==40);
extern "C" {
H GetModuleHandleA(const char*);void ExitProcess(u32);int SetProcessDPIAware();
unsigned short RegisterClassW(const WindowClass*);H LoadCursorA(H,const char*);
H CreateWindowExW(u32,const wchar_t*,const wchar_t*,u32,int,int,int,int,H,H,H,H);
int GetClientRect(H,Rect*);int PeekMessageW(Msg*,H,u32,u32,u32);
int TranslateMessage(const Msg*);L DispatchMessageW(const Msg*);
L DefWindowProcW(H,u32,usize,L);H GetDC(H);int ShowWindow(H,int);
int MessageBoxA(H,const char*,const char*,u32);H SetCapture(H);int ReleaseCapture();
int ChoosePixelFormat(H,const PixelFormat*);int SetPixelFormat(H,int,const PixelFormat*);
int SwapBuffers(H);H wglCreateContext(H);int wglMakeCurrent(H,H);H wglGetProcAddress(const char*);
}
static H ogl;
void* glAddress(const char* s){H v=GetProcAddress(ogl,s);return v?v:wglGetProcAddress(s);}
#ifndef SIMBOX_CROSS
static bool automated=false;
#endif
void report(const char* msg){
#ifndef SIMBOX_CROSS
 if(automated){fprintf(stderr,"SimBox: %s\n",msg);return;}
#endif
 MessageBoxA(nullptr,msg,"SimBox",16);
}
#ifndef SIMBOX_CROSS
#include "../tests/smoke.hpp"
#endif
static L procedure(H win,u32 msg,usize w,L l){
 switch(msg){
 case 16:app.requestClose();return 0;
 case 2:app.quit=true;return 0;
 case 8:input.blur();return 0;
 case 258:input.character(int(w));return 0;
 case 256:case 257:input.set(int(w),msg==256);return 0;
 case 260:case 261:
  if(w==18||w==16||w==17){input.set(int(w),msg==260);return 0;}
  break;
 case 512:case 513:case 514:case 516:case 517:{
  float x=short(l&65535),y=short((l>>16)&65535);
  if(msg==512&&input.right){input.dx+=x-app.mouseX;input.dy+=y-app.mouseY;}
  app.mouseX=x;app.mouseY=y;
  if(msg==513){SetCapture(win);input.hold=true;input.click=true;}
  if(msg==514){ReleaseCapture();input.hold=false;}
  if(msg==516){SetCapture(win);input.right=true;}
  if(msg==517){ReleaseCapture();input.right=false;}
  return 0;
 }
 case 522:input.wheel+=short(w>>16)/120.f;return 0;
 }
 return DefWindowProcW(win,msg,w,l);
}
static int desktop(bool smoke=false){
 SetProcessDPIAware();H self=GetModuleHandleA(nullptr);ogl=GetModuleHandleA("opengl32.dll");
 WindowClass c={32,procedure,0,0,self,nullptr,LoadCursorA(nullptr,(const char*)32512),nullptr,nullptr,L"SimBox3D"};
 if(!RegisterClassW(&c))return 1;
 H w=CreateWindowExW(0,c.name,L"SimBox   /   Physics sandbox 0.30.0",smoke?0x80000000u:0xcf0000u,smoke?0:int(0x80000000u),smoke?0:int(0x80000000u),1440,smoke?840:900,nullptr,nullptr,self,nullptr);
 if(!w)return 1;
 app.owner=w;
 H dc=GetDC(w);PixelFormat pf={};pf.size=40;pf.version=1;pf.flags=37;pf.colorBits=32;pf.depth=24;
 int fmt=ChoosePixelFormat(dc,&pf);
 if(!fmt||!SetPixelFormat(dc,fmt,&pf)||!wglMakeCurrent(dc,wglCreateContext(dc))){
  report("Could not start OpenGL. Check your graphics driver.");return 1;}
 auto vsync=(int(*)(int))wglGetProcAddress("wglSwapIntervalEXT");if(vsync)vsync(smoke?0:1);
 if(!app.init())return 2;
#ifndef SIMBOX_CROSS
 if(smoke){
  int result=smokeTest();if(result)fprintf(stderr,"Desktop check failed at %d\n",result);app.audio.shutdown();app.sim.stop();return result;
 }
#endif
 app.bootRecovery();ShowWindow(w,3);double prev=seconds();
 while(!app.quit){
  Msg event;while(PeekMessageW(&event,nullptr,0,0,1)){
   if(event.type==18)app.quit=true;
   TranslateMessage(&event);DispatchMessageW(&event);
  }
  if(app.mode==BAKE&&!input.press[27])app.work();
  Rect r;GetClientRect(w,&r);
  double time=seconds();if(r.right>0&&r.bottom>0){
   app.frame(r.right,r.bottom,minv(.15,time-prev));SwapBuffers(dc);
  }else if(app.mode!=BAKE)Sleep(35);
  prev=time;
 }
 app.endSession();return 0;
}
#ifdef SIMBOX_CROSS
extern "C" void start(){ExitProcess(desktop());}
#else
int main(int argc,char** argv){
 automated=argc==2&&!strcmp(argv[1],"--smoke-test");
 return desktop(automated);
}
#endif

#else
// The Linux build uses the stable SDL2 C ABI. On CI the same renderer runs via offscreen Mesa.
extern "C" {
 int SDL_Init(u32);int SDL_GL_SetAttribute(int,int);H SDL_CreateWindow(const char*,int,int,int,int,u32);
 const char* SDL_GetError();H SDL_GL_CreateContext(H);int SDL_GL_SetSwapInterval(int);
 H SDL_GL_GetProcAddress(const char*);void SDL_GL_SwapWindow(H);void SDL_GetWindowSize(H,int*,int*);
 void SDL_GL_DeleteContext(H);void SDL_DestroyWindow(H);void SDL_Quit();
 int SDL_PollEvent(void*);void SDL_Delay(u32);
}
H glAddress(const char*s){return SDL_GL_GetProcAddress(s);}
void report(const char*s){fprintf(stderr,"%s\n",s);}
static void inputEvent(){
 alignas(8) int ev[16];
 while(SDL_PollEvent(ev)){
  switch(ev[0]){
  case 0x100:app.requestClose();break;
  case 0x200:if((ev[3]&255)==13)input.blur();break;
  case 0x303:{
   const char* text=(const char*)(ev+3);while(*text)input.character(readChar(text));break;
  }
  case 0x300:case 0x301:{
   int k=ev[4];int key=(k>=4&&k<=29)?'A'+k-4:(k>=30&&k<=38)?'1'+k-30:k==41?27:k==43?9:k==44?32:
    k==45||k==86?189:k==79?39:k==80?37:k==81?40:k==82?38:k==76?46:k==39?'0':k==42?8:(k==54||k==55||k==56||k==99)?190:(k>=89&&k<=97)?'1'+k-89:k==98?'0':k==88?13:k==75?33:k==78?34:k==40?13:
    (k==224||k==228)?17:(k==225||k==229)?16:(k==226||k==230)?18:0;
   input.set(key,ev[0]==0x300);break;}
  case 0x400:
   app.mouseX=ev[5];app.mouseY=ev[6];if(input.right){input.dx+=ev[7];input.dy+=ev[8];}break;
  case 0x401:case 0x402:
   app.mouseX=ev[5];app.mouseY=ev[6];
   if((ev[4]&255)==1){input.hold=ev[0]==0x401;if(input.hold)input.click=true;}
   if((ev[4]&255)==3)input.right=ev[0]==0x401;break;
  case 0x403:input.wheel+=ev[5];break;
  }
 }
}
#include "../tests/smoke.hpp"
int main(int argc,char**argv){
 bool smoke=argc>1&&!strcmp(argv[1],"--smoke-test");
 if(SDL_Init(32)){report(SDL_GetError());return 1;}
 SDL_GL_SetAttribute(6,24);
 H window=SDL_CreateWindow("SimBox  /  0.30.0",0x2fff0000,0x2fff0000,1440,840,2|32|(smoke?8:4));
 if(!window){report(SDL_GetError());return 1;}
 H ctx=SDL_GL_CreateContext(window);
 if(!ctx){report(SDL_GetError());return 1;}
 if(!app.init())return 1;
 int result=0;
 if(smoke)result=smokeTest();
 else{
  app.bootRecovery();SDL_GL_SetSwapInterval(1);double prev=seconds();
  while(!app.quit){
   inputEvent();if(app.mode==BAKE&&!input.press[27])app.work();
   int w=0,h=0;SDL_GetWindowSize(window,&w,&h);double time=seconds();
   if(w>0&&h>0){app.frame(w,h,minv(.15,time-prev));SDL_GL_SwapWindow(window);}
   else SDL_Delay(20);
   prev=time;
  }
 }
 app.endSession();SDL_GL_DeleteContext(ctx);SDL_DestroyWindow(window);SDL_Quit();return result;
}
#endif
