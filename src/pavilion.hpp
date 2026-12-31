#pragma once
#include "editor.hpp"

// A fully editable two-storey pavilion, assembled with the same cells and
// materials as the brush. Floor slabs, columns, glazing and roof pergola.
inline void pavilion(Scene& s,MapEditor& m){
 s.make(3);m.reset(s);
 auto box=[&](int mat,int x1,int x2,int y1,int y2,int z1,int z2){
  for(int y=y1;y<=y2;y++)for(int x=x1;x<=x2;x++)for(int z=z1;z<=z2;z++)
   if(mat<0){int i=m.at({x,y,z});if(i>=0)m.erase(s,i);}
   else m.put(s,{x,y,z},palette[mat].paint);
 };
 box(6,-15,14,0,0,-8,10);
 box(0,-14,13,1,1,-7,8);
 box(0,-14,13,2,2,-7,6);
 for(int z=-6;z<=5;z+=11){
  box(1,-13,12,3,9,z,z);
  for(int x=-11;x<=10;x+=6){
   box(4,x,x+3,4,8,z,z);
   box(3,x+2,x+2,4,8,z,z);
   box(3,x,x+3,6,6,z,z);
  }
 }
 for(int x=-13;x<=12;x+=25){
  box(1,x,x,3,9,-6,5);
  box(4,x,x,4,8,-4,3);
  for(int z=-5;z<=4;z+=3)box(3,x,x,3,9,z,z);
  box(3,x,x,6,6,-5,4);
 }
 box(2,-1,2,3,8,5,5);
 box(5,0,1,3,7,5,5);
 box(3,-2,3,8,8,5,8); // steel lintel carries the canopy
 box(0,-14,13,10,10,-7,7);
 box(3,-14,13,11,11,-7,7);
 box(2,-13,12,11,11,-6,6);
 for(int z=-5;z<=4;z+=9){
  box(2,-12,4,12,17,z,z);
  box(4,-9,3,12,16,z,z);
  for(int x=-10;x<=4;x+=2)box(3,x,x,12,16,z,z);
 }
 box(1,-12,-12,12,17,-5,4);
 box(4,4,4,12,16,-4,3);
 for(int z=-4;z<=3;z+=3)box(3,4,4,12,17,z,z);
 box(0,-13,5,18,18,-6,5);
 box(3,-13,5,19,19,-6,5);
 box(6,-12,4,19,19,-5,4);
 for(int x=6;x<=12;x+=6)for(int z=-5;z<=5;z+=10)box(3,x,x,12,17,z,z);
 for(int z=-5;z<=5;z+=10)box(3,5,12,17,17,z,z);
 for(int x=6;x<=14;x+=2)box(2,x,x,18,18,-6,6);
 // Projecting slats rest on the outer pair of edge beams.
 box(3,13,14,17,17,-5,-5);box(3,13,14,17,17,5,5);
 for(int x=-13;x<=11;x+=4)box(3,x,x,12,13,7,7);
 box(3,-13,13,14,14,7,7);
 box(3,13,13,14,14,-6,7);
 for(int z=-6;z<=6;z+=4)box(3,13,13,12,13,z,z);
 for(int x=-13;x<-9;x+=2)box(2,x,x,3,17,6,6);
 // Reinforced glazing in the load-bearing curtain walls.
 for(int i=0;i<s.n;i++)if(s.surface[i].kind==4){
  s.surface[i].hardness=1.f;s.surface[i].bond=1.4f;
 }
 // These joints were sized for the old lightweight blocks. Reinforce
 // the support frame when using solid, full-density panels.
 for(int i=0;i<s.n;i++){
  s.fromDensity(i);
  auto& r=s.surface[i];
  r.bond=minv(10.f,r.bond*5.5f);
  r.hardness=minv(10.f,r.hardness*3.5f);
 }
 m.reset(s);
}
