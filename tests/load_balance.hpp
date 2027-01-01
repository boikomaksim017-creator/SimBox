#pragma once
static void checkLoadBalance(){
 // The first least-squares pass releases both of the last two columns.
 // A valid compressive solution still exists, e.g. .85, .10, .05, 0.
 s.make(3);
 const V feet[]={{0,1.004f,0},{2,1.004f,1},{4,1.004f,0},{5,1.004f,5}};
 for(V p:feet)member(COLUMN,p,{.1f,2,.1f},2,10);
 int slab=member(SLAB,{.4f,2.104f,.1f},{11,.2f,11},2,100);
 loads.solve(s,pose,10);
 assert(!loads.overflow&&!loads.unbalanced&&loads.item[slab].balanced);
 double x=0,z=0;
 for(int i=0;i<slab;i++){
  const auto& r=loads.item[i];
  assert(r.incoming>=0);x+=r.mx;z+=r.mz;
 }
 check(x,400);check(z,100);check(loads.item[slab].sent,1000);
 check(loads.ground,1400);
 // Just outside every bearing patch even though the slab still covers them.
 pose[slab].p.x=-.06f;
 loads.solve(s,pose,10);
 assert(loads.item[slab].connected&&!loads.item[slab].balanced);
 check(loads.item[slab].sent,0);check(loads.ground,400);

 // Two faces tangent to the slab edges can round into a sub-micron overlap.
 s.make(3);
 member(COLUMN,{-13*pitch,1.004f,0},{pitch,2,pitch},2,10);
 member(COLUMN,{-11*pitch,1.004f,0},{pitch,2,pitch},2,10);
 slab=member(SLAB,{-12*pitch,2.104f,0},{pitch,.2f,pitch},2,100);
 loads.solve(s,pose,10);
 assert(!loads.item[slab].connected&&!loads.item[slab].balanced);
 check(loads.ground,200);
 s.span[slab].x+=.002f;
 loads.solve(s,pose,10);
 assert(loads.item[slab].balanced&&loads.item[slab].supports==2);
 check(loads.ground,1200);
}
