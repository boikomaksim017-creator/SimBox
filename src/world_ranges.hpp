#pragma once
// Bounds for stable colour scales. Feed only successfully written snapshots,
// including the ones reloaded by recovery. No extra reads of a disk/GPU cache.
struct ReplayBounds {
 V low,high,step,first[MAX_N],previous[MAX_N];
 float speed2,travel2,joules,pascals;
 void append(int frame,int count,const Pose* poses,const Probe* info){
  if(!count)return;
  if(!frame){
   low=high=poses[0].p;step={};
   speed2=travel2=joules=pascals=0;
  }
  for(int i=0;i<count;i++){
   V p=poses[i].p;
   if(!frame)first[i]=previous[i]=p;
   V delta=p-previous[i],travel=p-first[i];
   previous[i]=p;
   speed2=maxv(speed2,dot(delta,delta));travel2=maxv(travel2,dot(travel,travel));
   step={maxv(step.x,ab(delta.x)),maxv(step.y,ab(delta.y)),maxv(step.z,ab(delta.z))};
   low={minv(low.x,p.x),minv(low.y,p.y),minv(low.z,p.z)};
   high={maxv(high.x,p.x),maxv(high.y,p.y),maxv(high.z,p.z)};
   joules=maxv(joules,info[i].joules);pascals=maxv(pascals,info[i].pascals);
  }
 }
};
