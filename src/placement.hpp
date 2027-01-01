// Physical face and height placement. All distances below use solver units.
// The nominal floor is the same plane used by contacts and map dimensions.
 bool autoHeight,atHeight,keepAxes;
 float heightM;
 bool flushRow;
 V seamA,seamB;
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

 bool followsFace(Paint base)const{
  return !keepAxes&&base.turned()&&(base.form==CUBOID||base.form==BLOCK);
 }
 static void worldFace(Q q,int& axis,int& side){
  V n=rotate(q,directionOf(axis+1)*float(side));
  axis=ab(n.y)>=maxv(ab(n.x),ab(n.z))?1:ab(n.x)>ab(n.z)?0:2;
  side=component(n,axis+1)<0?-1:1;
 }
 // Pick and align in the stock's own frame. For profiles use the
 // material plane hit by the ray, including recessed webs and flanges.
 V orientedPosition(const Scene& s,int hit,int axis,int side,V cursor,Paint& ink,bool inset)const{
  Paint base=s.paint(hit);
  ink.orientation=base.orientation;
  V center=envelope(s.home[hit],base).center;
  V local=rotate(unturn(base.rotation()),cursor-center);
  V h=s.halfSize(hit);
  int normalAxis=axis+1;
  float plane=component(h,normalAxis)*side;
  ProfileBox ref={{},h};
  if(base.member.profile()){
   auto g=base.profile();
   float best=1.e6f;
   plane=component(local,normalAxis);
   for(int k=0;k<g.count;k++){
    auto b=g.boxes[k];b.center+=g.centroid;
    V d=local-b.center;
    int u=normalAxis%3+1,v=u%3+1;
    if(ab(component(d,u))>component(b.half,u)+fitTolerance||
       ab(component(d,v))>component(b.half,v)+fitTolerance)continue;
    float face=component(b.center,normalAxis)+component(b.half,normalAxis)*side;
    float dist=ab(component(local,normalAxis)-face);
    if(dist>=best)continue;
    best=dist;plane=face;
    // Keep the full section as a reference at either end so matching
    // profiles can be continued without an offset between their webs.
    if(normalAxis!=base.member.axis())ref=b;
   }
  }
  V desired={};
  for(int j=1;j<=3;j++){
   float radius=component(ink.span,j)*.5f;
   float value=j==normalAxis?plane+side*radius:
     faceCoordinate(component(local,j),component(ref.center,j),component(ref.half,j),
                    radius,.065f/s.dims.unit(),inset||ink.member.kind==COLUMN);
   desired+=directionOf(j)*value;
  }
  return center+rotate(base.rotation(),desired);
 }

 V facePosition(const Scene& s,int hit,int axis,int side,V cursor,Paint& ink,bool inset=false)const{
  Paint base=s.paint(hit);
  if(followsFace(base))return orientedPosition(s,hit,axis,side,cursor,ink,inset);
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

 // Ignore a support cap without hiding its sides, changing picking for
 // selection, or removing any solid from the final overlap test.
 bool ignoreCap(const Scene& s,int hit,int axis,int side)const{
  if(autoHeight||!placingBar()||hit<0||hit>=s.n||atHeight||replace)return false;
  Paint base=s.paint(hit);
  if(base.form!=CUBOID&&base.form!=BLOCK)return false;
  V n=rotate(base.rotation(),directionOf(axis+1)*float(side));
  if(n.y<.99999f)return false;
  if(base.member.kind==SLAB)return base.member.axis()!=axis+1;
  if(base.member.kind==COLUMN)return true;
  if(base.member.kind)return base.member.axis()==axis+1;
  V h=s.halfSize(hit);
  return component(h,axis+1)>minv(component(h,(axis+1)%3+1),component(h,(axis+2)%3+1));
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

 // Touching is not the same as continuing a row. A side-face pick
 // explicitly requests a continuation. A nearby floor pick must also be
 // close to the matching lateral edge before we constrain the other axis.
 void markSeam(V center,Q q,int crossAxis,float extent){
  V reach=rotate(q,directionOf(crossAxis)*extent);
  seamA=center-reach;seamB=center+reach;flushRow=true;
 }
 bool extendSlab(const Scene& s,int hit,int axis,int side,V cursor,Paint& ink,V& p){
  if(alignMode||ink.member.kind!=SLAB||s.member[hit].kind!=SLAB||
     ink.member.axis()!=s.member[hit].axis()||(keepAxes&&s.turned(hit)))return false;
  int thin=ink.member.axis(),normal=axis+1;
  if(thin==normal)return false;
  int along=6-thin-normal;
  Q q=s.rotation(hit);
  V base=envelope(s.home[hit],s.paint(hit)).center;
  V h=s.halfSize(hit),r=ink.span*.5f;
  float mouse=component(rotate(unturn(q),cursor-base),along);
  float inset=component(h,along)-component(r,along);
  // For unequal widths, the centre and the two edges remain distinct.
  float diff=ab(mouse)<=.5f*ab(inset)?0:mouse>0?inset:-inset;
  float bottom=component(r,thin)-component(h,thin);
  V seam=directionOf(normal)*(side*component(h,normal));
  ink.orientation=s.paint(hit).orientation;
  p=base+rotate(q,seam+directionOf(normal)*(side*component(r,normal))+
                 directionOf(thin)*bottom+directionOf(along)*diff);
  markSeam(base+rotate(q,seam+directionOf(thin)*(component(h,thin)+minv(0.f,2*bottom))+
          directionOf(along)*(inset>0?diff:0)),q,along,minv(component(r,along),component(h,along)));
  return true;
 }

 // In an open bay, the cursor often hits the floor or a wall rather
 // than the edge of the adjacent roof. Close a small gap or overlap
 // with a coplanar neighbour before rejecting the actual geometry.
 void dockSlab(const Scene& s,V& p,V half,Paint& ink){
  float level=p.y-half.y,zone=.065f/s.dims.unit();
  float dx=0,dz=0,xBest=zone,zBest=zone;
  float best=1.e6f;V row={},mark={};int along=0;Q basis={};
  for(int i=0;i<s.n;i++){
   auto other=s.paint(i);
   if(!horizontalSlab(other)||(other.turned()&&(keepAxes||ab(rotate(other.rotation(),{0,1,0}).y-1.f)>1.e-6f)))continue;
   auto r=envelope(s.home[i],other);
   if(ab(r.center.y-r.half.y-level)>(atHeight?.000002f:.001f))continue;
   Q q=other.rotation();
   V local=rotate(unturn(q),p-r.center),h=s.halfSize(i);
   for(int axis=1;axis<=3;axis+=2){
    int tangent=4-axis;
    float width=component(h,tangent);
    if(ab(width-component(half,tangent))>fitTolerance)continue;
    float offset=ab(component(local,tangent)),distance=component(local,axis);
    float gap=ab(distance)-component(h,axis)-component(half,axis);
    float band=minv(.18f/s.dims.unit(),.24f*minv(component(half,axis),component(h,axis)));
    if(ab(gap)>band||offset>minv(.40f/s.dims.unit(),.45f*width))continue;
    float score=offset*offset+gap*gap;
    if(score>=best)continue;
    best=score;along=tangent;basis=q;
    V n=directionOf(axis)*(distance<0?-1.f:1.f);
    row=r.center+rotate(q,n*(component(h,axis)+component(half,axis)));
    row.y=atHeight?p.y:r.center.y-h.y+half.y;
    mark=r.center+rotate(q,n*component(h,axis));mark.y=minv(row.y+half.y,r.center.y+h.y);
   }
   if(other.turned())continue;
   V delta=p-r.center,range=half+r.half;
   float x=ab(delta.x)-range.x,z=ab(delta.z)-range.z;
   if(z<-.00001f&&ab(x)<xBest){xBest=ab(x);dx=delta.x>0?-x:x;}
   if(x<-.00001f&&ab(z)<zBest){zBest=ab(z);dz=delta.z>0?-z:z;}
  }
  if(along){
   p=row;ink.orientation=storedRotation(basis);markSeam(mark,basis,along,component(half,along));
  }else{p.x+=dx;p.z+=dz;}
 }

 bool placeFree(const Scene& s,int hit,int axis,int side,V cursor,Cell& target,Paint& ink,bool allowEdges=true){
  flushRow=aligned=false;
  V half=ink.span*.5f;
  bool face=!atHeight&&hit>=0&&hit<s.n;
  bool oriented=face&&followsFace(s.paint(hit));
  if(face&&s.turned(hit)&&!oriented)worldFace(s.rotation(hit),axis,side);
  // Automatic roof lifting operates in world Y and would separate a
  // tilted slab from the exact plane that the user just picked.
  bool slab=horizontalSlab(ink)&&autoHeight&&!atHeight&&!oriented;
  bool sideSlab=false;
  V p={cursor.x,floorPlane+half.y,cursor.z};
  if(atHeight)p.y+=heightM/s.dims.unit();
  else if(face){
   auto base=s.paint(hit);
   auto r=envelope(s.home[hit],base);
   if(extendSlab(s,hit,axis,side,cursor,ink,p))sideSlab=true;
   else if(slab&&axis!=1&&!horizontalSlab(base)&&(base.form==BLOCK||base.form==CUBOID)){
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
  }
  // With the height locked, only attract edges in X/Z. In particular
  // never correct a 1 mm penetration by raising a manually set level.
  if(!alignMode&&horizontalSlab(ink)&&!sideSlab&&!oriented&&
     (atHeight||!face||(axis==1&&side>0)||(slab&&axis!=1)))
   dockSlab(s,p,half,ink);
  if(allowEdges&&!alignMode&&!flushRow){
   int axes=5;
   if(face&&axis!=1&&!slab)axes=axis==0?4:1;
   p+=snapEdges(s,ink,p,axes);
  }else edgeSnap={};
  if(!freePosition(s,p,ink,target))return false;
  V home=position(target,s.phase);
  if(ink.turned())half=envelope(home,ink).half;
  for(int i=0;i<s.n;i++){
   Paint other=s.paint(i);
   auto box=envelope(s.home[i],other);
   V d=box.center-p,h=box.half+half;
   if(ab(d.x)>h.x+.0011f||ab(d.y)>h.y+.0011f||ab(d.z)>h.z+.0011f)continue;
   if(solidsOverlap(home,ink,s.home[i],other)){aligned=false;return false;}
   if(i==hit||(!oriented&&!aligned)){
    other.part=0;
    V contact;
    if(faceCentroid(home,ink,s.home[i],other,contact)){snapMark=contact;aligned=true;}
   }
  }
  // A hollow section may surround the cursor without any shared face.
  return !oriented||aligned;
 }
