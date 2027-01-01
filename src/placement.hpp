// Physical face and height placement. All distances below use solver units.
// The nominal floor is the same plane used by contacts and map dimensions.
 bool autoHeight,atHeight;
 float heightM;
 static constexpr float floorPlane=(pitch-blockSide)*.5f;
 static bool horizontalSlab(Paint p){return p.member.kind==SLAB&&p.member.axis()==2;}

 // Tangential coordinates follow the mouse between the centre and the
 // two flush edges. Keep the magnetic zone local even on long spans.
 float faceCoordinate(float mouse,float center,float size,float radius,float zone,bool inset)const{
  if(alignMode==2)return mouse;
  if(alignMode==1)return center;
  float diff=mouse-center,d=ab(diff);
  float snap=minv(zone,size*.24f);
  if(d<=snap)return center;
  if(inset&&size>=radius&&size-d<=snap)return center+(diff>0?size-radius:radius-size);
  float edge=ab(size-radius);
  if(ab(d-edge)<=snap)return center+(diff>0?edge:-edge);
  return mouse;
 }

 // The normal coordinate always comes from the actual face (for
 // example the web inside a steel channel), never from a grid cell.
 V facePosition(const Scene& s,int hit,int axis,int side,V cursor,Paint ink,bool inset=false)const{
  Paint base=s.paint(hit);
  auto ref=envelope(s.home[hit],base);
  V half=ink.span*.5f,desired={};
  for(int j=1;j<=3;j++){
   float center=component(ref.center,j),a=component(ref.half,j),b=component(half,j);
   float mouse=component(cursor,j),value;
   if(j==axis+1){
    float plane=base.member.profile()?mouse:center+a*side;
    value=plane+side*b;
   }else value=faceCoordinate(mouse,center,a,b,.065f/s.dims.unit(),inset||ink.member.kind==COLUMN);
   desired+=directionOf(j)*value;
  }
  if(axis!=1&&alignMode==0&&desired.y-half.y<floorPlane)
   desired.y=ref.center.y-ref.half.y+half.y;
  return desired;
 }

 static bool crossesFootprint(V center,V half,ProfileBox box){
  return ab(center.x-box.center.x)<half.x+box.half.x-.00001f&&
         ab(center.z-box.center.z)<half.z+box.half.z-.00001f;
 }

 // Only lift a slab onto supports starting below its intended level.
 // Do not jump to suspended objects or unrelated storeys overhead.
 float supportTop(const Scene& s,V p,V half,float bottom)const{
  float level=bottom;
  for(int i=0;i<s.n;i++){
   Paint other=s.paint(i);
   auto bounds=envelope(s.home[i],other);
   if(bounds.center.y-bounds.half.y>bottom+.001f||
      bounds.center.y+bounds.half.y<=level||!crossesFootprint(p,half,bounds))continue;
   // A neighbouring floor at the current level is a potential lateral
   // joint, not a way to silently stack the new floor above it. Stacking
   // is still available by pointing at that floor's actual top face.
   if(horizontalSlab(other)&&ab(bounds.center.y-bounds.half.y-bottom)<=.001f)continue;
   Profile parts=occupiedBoxes(s.home[i],other);
   for(int j=0;j<parts.count;j++){
    auto box=parts.boxes[j];
    if(box.center.y-box.half.y<=bottom+.001f&&crossesFootprint(p,half,box))
     level=maxv(level,box.center.y+box.half.y);
   }
  }
  return level;
 }

 // In an open bay, the cursor often hits the floor or a wall rather
 // than the edge of the adjacent roof. Close a small gap or overlap
 // with a coplanar neighbour before rejecting the actual geometry.
 void dockSlab(const Scene& s,V& p,V half)const{
  float level=p.y-half.y,zone=.065f/s.dims.unit();
  float dx=0,dz=0,xBest=zone,zBest=zone;
  for(int i=0;i<s.n;i++){
   if(!horizontalSlab(s.paint(i)))continue;
   auto r=envelope(s.home[i],s.paint(i));
   if(ab(r.center.y-r.half.y-level)>.001f)continue;
   V delta=p-r.center,range=half+r.half;
   float x=ab(delta.x)-range.x,z=ab(delta.z)-range.z;
   if(z<-.00001f&&ab(x)<xBest){xBest=ab(x);dx=delta.x>0?-x:x;}
   if(x<-.00001f&&ab(z)<zBest){zBest=ab(z);dz=delta.z>0?-z:z;}
  }
  p.x+=dx;p.z+=dz;
 }

 bool placeFree(const Scene& s,int hit,int axis,int side,V cursor,Cell& target,Paint& ink){
  aligned=false;
  V half=ink.span*.5f;
  bool face=!atHeight&&hit>=0&&hit<s.n;
  bool slab=horizontalSlab(ink)&&autoHeight&&!atHeight;
  bool sideSlab=false;
  V p={cursor.x,floorPlane+half.y,cursor.z};
  if(atHeight)p.y+=heightM/s.dims.unit();
  else if(face){
   auto base=s.paint(hit);
   auto r=envelope(s.home[hit],base);
   if(slab&&axis!=1&&!horizontalSlab(base)&&(base.form==BLOCK||base.form==CUBOID)){
    // Pointing at the inside face of a wall places the slab *across*
    // the opening, seated on the wall's cap.
    cursor.y=r.center.y+r.half.y;
    p=facePosition(s,hit,1,1,cursor,ink);
   }else{
    p=facePosition(s,hit,axis,side,cursor,ink);
    sideSlab=slab&&axis!=1&&horizontalSlab(base);
    if(sideSlab)p.y=r.center.y-r.half.y+half.y;
   }
  }
  if(slab&&!sideSlab&&!(face&&axis==1&&side<0)){
   // The top of a column can carry a beam, and that beam in turn
   // another course. Never cross an air gap to reach a higher level.
   for(int step=0;step<8;step++){
    float bottom=p.y-half.y,top=supportTop(s,p,half,bottom);
    if(top<=bottom+.000001f)break;
    p.y=top+half.y;
   }
   if(!alignMode)dockSlab(s,p,half);
  }
  if(!freePosition(s,p,ink,target))return false;
  V home=position(target,s.phase);
  for(int i=0;i<s.n;i++){
   Paint other=s.paint(i);
   auto box=envelope(s.home[i],other);
   V d=box.center-p,h=box.half+half;
   if(ab(d.x)>h.x+.0011f||ab(d.y)>h.y+.0011f||ab(d.z)>h.z+.0011f)continue;
   if(solidsOverlap(home,ink,s.home[i],other)){aligned=false;return false;}
   if(!aligned||i==hit){
    other.part=0;
    V contact;
    if(faceCentroid(home,ink,s.home[i],other,contact)){snapMark=contact;aligned=true;}
   }
  }
  return true;
 }
