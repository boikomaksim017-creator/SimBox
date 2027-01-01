// Part of MapEditor. The pivot belongs to the physical group, independent
// of the chosen anchor cells and asymmetric cross-section centroids.
 const char* rotateSelection(Scene& s){
  clearPlan();
  V low={},high={};bool any=false;
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   auto box=envelope(s.home[i],s.paint(i));
   V a=box.center-box.half,b=box.center+box.half;
   low=any?V{minv(low.x,a.x),0,minv(low.z,a.z)}:a;
   high=any?V{maxv(high.x,b.x),0,maxv(high.z,b.z)}:b;
   any=true;
  }
  if(!any)return "Выберите детали для поворота";
  V pivot=(low+high)*.5f;
  beginGeometry(s);Scene& draft=history.temp;
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint p=s.paint(i);
   V c=envelope(s.home[i],p).center;
   p.yaw();p.part=rotatedPart(p.part,1);p.shift={};
   // Keep the desired envelope centre until addresses have been assigned.
   draft.home[i]={pivot.x-(c.z-pivot.z),c.y,pivot.z+(c.x-pivot.x)};
   draft.set(i,p);indices[i]=1;
  }
  // Give exact lattice placements first choice so bonded cubes remain
  // bonded. The group may reuse its own cells, including cyclic swaps.
  bool changed=false;
  for(int pass=0;pass<2;pass++)for(int i=0;i<s.n;i++)if(indices[i]==1){
   Paint p=draft.paint(i);V center=draft.home[i];
   Cell dst=gridCell(center-envelope({},p).center,s.phase);
   V delta=center-envelope(position(dst,s.phase),p).center;
   bool exact=ab(delta.x)<=fitTolerance&&ab(delta.y)<=fitTolerance&&ab(delta.z)<=fitTolerance;
   if(!pass&&!exact)continue;
   int owner=ownerAt(dst);
   if(inside(dst)&&(owner<0||indices[owner])&&!planned[address(dst)]){
    if(!exact)p.shift=delta;
   }else{
    if(!pass)continue;
    if(!freePosition(s,center,p,dst)){clearPlan();return "Поворот выходит за границы карты";}
   }
   V home=position(dst,s.phase);
   if(home.y==s.home[i].y)p.shift.y=s.shift[i].y;
   if(!fitsMap(s,home,p)){clearPlan();return "Поворот выходит за границы карты";}
   changed|=!equal(dst,gridCell(s.home[i],s.phase))||!samePaint(p,s.paint(i));
   add(dst,p);draft.home[i]=home;draft.set(i,p);indices[i]=2;
  }
  clearPlan();
  if(!changed)return nullptr;
  if(!checkGeometry(s.n))return "Нельзя повернуть выделение. Детали пересекутся";
  markSelection(s);
  for(int i=0;i<s.n;i++)if(indices[i]){
   s.home[i]=draft.home[i];s.set(i,draft.paint(i));
  }
  for(int k=0;k<s.jointCount;k++){
   auto& c=s.joints[k];
   if(tetherJoint(c.kind)){
    if(indices[c.a])yawTether(c.u,c.pointA,1);
    if(indices[c.b])yawTether(c.v,c.pointB,1);
   }else if(indices[c.a])yawFastener(s,c,1);
  }
  reindex(s);pruneJoints(s);
  int ref=reference;
  selectMatching(s,[&](int i){return indices[i]!=0;});
  reference=ref;s.preset=3;dirty=true;
  return nullptr;
 }
