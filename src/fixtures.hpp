#pragma once
#include "base.hpp"
struct Instance {Pose pose;float half,shade,select,mode;V nodes[8];Q detail;V splits[2];V bend;Q tint;};
// Model a grid cell in local [-.5,.5] coordinates. Evaluate its eight
// deformed corners for each submesh so trims follow the solver in playback.
inline void drawFixture(Instance* solids,int& count,Instance* panes,int& glass,
                        int code,Pose pose,const NodeShape* cell,float highlight,float side=pitch){
 int type=code&15,turns=(code>>4)&3,mask=code>>6;
 bool left=mask&1,right=mask&2,bottom=mask&4,top=mask&8;
 auto piece=[&](V at,V span,int material,u32 rgb,float slope=0.f,bool pane=false){
  auto& v=pane?panes[glass++]:solids[count++];
  v={pose,-1.f,1,highlight,float(material)};
  v.detail.z=1;
  v.tint={(rgb>>16)/255.f,((rgb>>8)&255)/255.f,(rgb&255)/255.f,pane?.38f:1.f};
  for(int j=0;j<8;j++){
   V p=at+V{(j&1?.5f:-.5f)*span.x,(j&2?.5f:-.5f)*span.y,(j&4?.5f:-.5f)*span.z};
   p.x+=slope*(p.y-at.y);
   for(int r=0;r<turns;r++)p={-p.z,p.y,p.x};
   if(!cell)v.nodes[j]=pose.p+rotate(pose.q,p*side);
   else{
    V q={};
    for(int k=0;k<8;k++)q+=cell->p[k]*((.5f+(k&1?p.x:-p.x))*(.5f+(k&2?p.y:-p.y))*(.5f+(k&4?p.z:-p.z)));
    v.nodes[j]=q;
   }
  }
 };
 constexpr u32 steel=0x354352,oak=0xb47642,birch=0xd6ac75,whiteOak=0xd4c8ad;
 if(type==PANEL||type==WINDOW_PANE){
  bool window=type==WINDOW_PANE;
  piece({},{.999f,.999f,.04f},4,0x68b4ce,0,true);
  for(int j=0;j<2;j++){
   float sign=j?1.f:-1.f;
   float w=window?((j?right:left)?.084f:.029f):.012f;
   piece({sign*(.5f-w*.5f),0,0},{w,1,window?.165f:.05f},3,window?whiteOak:steel);
   w=window?((j?top:bottom)?.082f:.024f):.012f;
   piece({0,sign*(.5f-w*.5f),0},{.997f,w,window?.16f:.05f},3,window?whiteOak:steel);
  }
  if(window&&bottom)piece({0,-.441f,.045f},{1,.062f,.34f},0,0xd1c5ae);
 }else if(type==DOOR_LEAF){
  piece({},{1,1,.087f},2,0x8c512e);
  if(left)piece({-.45f,0,0},{.1f,1,.22f},2,0x543726);
  if(right)piece({.45f,0,0},{.1f,1,.22f},2,0x543726);
  if(top)piece({0,.45f,0},{.998f,.1f,.211f},2,0x543726);
  if(bottom)piece({0,-.467f,0},{.999f,.065f,.12f},3,steel);
  for(float sign=-1;sign<=1;sign+=2){
   piece({left?.04f:right?-.04f:0,top?-.04f:bottom?.04f:0,sign*.05f},
    {left&&right?.63f:left||right?.81f:.92f,top||bottom?.79f:.92f,.022f},2,oak);
   if(mask&16){
    piece({.27f,.25f,sign*.09f},{.097f,.18f,.079f},3,steel);
    piece({.18f,.275f,sign*.15f},{.26f,.049f,.052f},3,0xe6bc72);
   }
  }
 }else if(type==DESK||type==CHAIR){
  bool seat=type==CHAIR;float r=seat?.275f:.38f,h=seat?.035f:.394f;
  for(int j=0;j<4;j++)piece({j&1?r:-r,(h-.51f)*.5f,j&2?r:-r},{.067f,h+.49f,.067f},3,steel);
  piece({0,h,0},{seat?.72f:.97f,.088f,seat?.72f:.95f},2,birch);
  if(seat){
   piece({0,.31f,-r},{.69f,.29f,.07f},2,oak);
   for(int j=0;j<2;j++)piece({j?r:-r,.26f,-r},{.057f,.44f,.083f},3,steel);
  }
 }else if(type==PLANT){
  piece({0,-.34f,0},{.42f,.32f,.42f},1,0xc26c49);
  piece({0,-.177f,0},{.48f,.069f,.48f},1,0xe79964);
  piece({0,-.139f,0},{.405f,.02f,.405f},2,0x352d23);
  piece({0,.134f,0},{.06f,.55f,.06f},2,0x647742);
  for(int j=0;j<6;j++){
   float sign=j%2?1.f:-1.f;
   piece({sign*(.17f-.017f*j),.025f+j*.059f,(j%3-1)*.075f},
    {.158f,.22f,.12f},5,j%3?0x488652:0x84a953,sign*.72f);
  }
 }else if(type==LAMP){
  piece({0,-.46f,0},{.45f,.08f,.45f},3,steel);
  piece({0,-.087f,0},{.053f,.69f,.053f},3,steel);
  piece({0,.266f,0},{.58f,.33f,.58f},0,0xffdb94);
  piece({0,.44f,0},{.585f,.025f,.585f},3,steel);
 }else if(type==SHELVES){
  for(int j=0;j<2;j++)piece({j?.452f:-.452f,0,0},{.077f,1,.49f},2,oak);
  for(int j=0;j<3;j++)piece({0,(j-1)*.46f,0},{.83f,.075f,.48f},2,birch);
  u32 colors[]={0x976247,0xb48854,0x51746c,0x344860};
  for(int j=0;j<4;j++)piece({-.32f+j*.113f,.185f,.033f},{.099f,.292f,.302f},2,colors[j]);
  piece({.139f,-.265f,0},{.42f,.28f,.42f},0,0xbcb3a6);
 }
}
