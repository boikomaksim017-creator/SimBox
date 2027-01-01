#pragma once
#include "world_loads.hpp"

// Explain a missing reaction using the same bearing patches as LoadPath.
// Only query a focused part or a visible tag, not every pair every frame.
struct BearingGap {
 int below;
 float distance;
 bool touching;
 static BearingGap find(const LoadPath& loads,int count,int id){
  const auto& a=loads.shapes[id];
  BearingGap result={-1,maxv(0.f,a.bottom),false};
  for(int j=0;j<count;j++){
   if(j==id||!loads.item[j].eligible)continue;
   const auto& b=loads.shapes[j];
   if(a.inclined||b.inclined){
    float drop=result.distance;
    a.stock.patches(b.stock,[&](const FacePatch&){result={j,drop,drop==0};},&drop);
    if(result.touching)break;
    continue;
   }
   float gap=a.bottom-b.top;
   if(gap<-.001f||gap>result.distance)continue;
   bool overlaps=false;
   loads.patches(id,j,[&](const FacePatch&){overlaps=true;});
   if(!overlaps)continue;
   bool mortar=a.gridCube&&b.gridCube&&ab(gap-(pitch-blockSide))<=.001f;
   result={j,maxv(0.f,gap),gap<=.001f||mortar};
   if(result.touching)break;
  }
  return result;
 }
};
