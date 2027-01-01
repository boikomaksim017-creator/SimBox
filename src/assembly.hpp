// Part of MapEditor. Precise placement leaves the cell reservation intact so
// old tools (layers, stamps, flood fill) still have an unambiguous owner.
 int alignMode;
 float limitKN,fineMM;
 bool aligned;
 V snapMark;
 bool freeAnchor(Cell c,Cell size)const{
  return visitCells(c,size,[&](Cell atCell){return at(atCell)<0;});
 }
 // Draw and install the very same paint. A rounded cell envelope can overlap
 // a neighbour even when the real solids meet exactly. Find a nearby free
 // reservation without displacing the part on screen.
 Cell reserveNear(Cell base,Cell size)const{
  if(freeAnchor(base,size))return base;
  for(int r=1;r<=4;r++)for(int dy=-2;dy<=2;dy++)
   for(int dz=-2;dz<=2;dz++)for(int dx=-2;dx<=2;dx++){
    if(dx*dx+dy*dy+dz*dz!=r)continue;
    Cell c={base.x+dx,base.y+dy,base.z+dz};
    if(freeAnchor(c,size))return c;
   }
  return base;
 }
 // axis = 0,1,2. A picked profile may have recessed surfaces, so its
 // actual ray intersection takes precedence over its outer dimensions.
 bool snapToFace(const Scene& s,int hit,int axis,int side,V cursor,Cell& target,Paint& ink){
  Paint base=s.paint(hit);
  if((base.form!=CUBOID&&base.form!=BLOCK)||ink.form!=CUBOID)return false;
  base.part=0; // placing on an object's physical collider creates no weld
  auto ref=envelope(s.home[hit],base);
  V half=ink.span*.5f,desired={};
  for(int j=1;j<=3;j++){
   float center=component(ref.center,j),a=component(ref.half,j),b=component(half,j);
   float mouse=component(cursor,j),value=center;
   if(j==axis+1){
    float plane=base.member.profile()?mouse:center+a*side;
    value=plane+side*b;
   }else if(alignMode==2)value=mouse;
   else if(!alignMode){
    // Magnetic edges and centre lines. Between these use centimetre
    // increments relative to the reference face, independent of cell pitch.
    float diff=mouse-center;
    if(ab(diff)>.22f*a){
     if(a>b&&a-ab(diff)<=b+.12f)value=center+(diff>0?a-b:b-a);
     else if(a<=b&&ab(diff)>.76f*a)value=center+(diff>0?a-b:b-a);
     else if(a>b+.12f){
      float step=.01f/s.dims.unit();
      value=center+rounded(diff/step)*step;
     }
    }
   }
   desired+=directionOf(j)*value;
  }
  // An upright wall or column next to an existing one should share the
  // floor even when the two heights differ.
  if(axis!=1&&alignMode==0&&desired.y<half.y)desired.y=ref.center.y-ref.half.y+half.y;
  Cell size=footprint(ink);
  V anchor=desired-envelope({},ink).center;
  Cell atFace=gridCell(anchor,s.phase);
  // For a stack of thin parts prefer successive indexed layers.
  if(axis==0)atFace.x=target.x;
  if(axis==1)atFace.y=target.y;
  if(axis==2)atFace.z=target.z;
  target=reserveNear(atFace,size);
  if(!inside(target))return false;
  ink.shift+=desired-envelope(position(target,s.phase),ink).center;
  return faceCentroid(s.home[hit],base,position(target,s.phase),ink,snapMark);
 }
 bool fineMove(Scene& s,V delta){
  if(!selection.active||dot(delta,delta)<1.e-12f)return false;
  gatherObstacles(s,true);
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint ink=s.paint(i);ink.shift+=delta;
   if(ink.form!=CUBOID||!physicallyFree(s,gridCell(s.home[i],s.phase),ink))return false;
  }
  history.mark(s);
  for(int i=0;i<s.n;i++)if(selected(s,i))s.shift[i]+=delta;
  pruneJoints(s);s.preset=3;dirty=true;return true;
 }
 // Repair a gap in an older map. Move the upper part for a vertical gap,
 // or the later placed part for a horizontal gap.
 bool closeGap(Scene& s){
  int i=-1,j=-1;
  for(int k=0;k<s.n;k++)if(selected(s,k)){
   if(j>=0)return false;
   if(i<0)i=k;else j=k;
  }
  if(j<0)return false;
  auto a=envelope(s.home[i],s.paint(i)),b=envelope(s.home[j],s.paint(j));
  V separation=b.center-a.center,extent=b.half+a.half,delta={};
  for(int axis=1;axis<=3;axis++){
   float d=component(separation,axis),gap=ab(d)-component(extent,axis);
   if(gap>pitch+.00001f)return false;
   if(gap>.00001f)delta+=directionOf(axis)*(d<0?gap:-gap);
  }
  if(dot(delta,delta)==0)return false;
  int moving=j;
  if(delta.y>0||(!delta.y&&s.form[j]!=CUBOID&&s.form[i]==CUBOID)){moving=i;delta=delta*(-1);}
  int other=moving==i?j:i;
  Paint ink=s.paint(moving);ink.shift+=delta;
  if(!fitsMap(s,s.home[moving],ink))return false;
  Paint ref=s.paint(other),body=ink;
  if(ref.form!=CUBOID&&ref.form!=BLOCK)return false;
  ref.part=body.part=0;
  if(body.form!=CUBOID){body.form=CUBOID;body.span=V{1,1,1}*blockSide;}
  V point;
  if(!faceCentroid(s.home[moving],body,s.home[other],ref,point))return false;
  for(int k=0;k<s.n;k++)if(k!=moving&&solidsOverlap(s.home[moving],ink,s.home[k],s.paint(k)))return false;
  history.mark(s);s.shift[moving]=ink.shift;pruneJoints(s);s.preset=3;dirty=true;return true;
 }
 SolidSweep sweep;
 int firstJoint[MAX_N],nextJoint[MAX_CONNECTIONS];
 Connection draftJoints[MAX_CONNECTIONS];
 // Work on a draft: exceeding the connection budget must not leave a
 // partially welded assembly, or take an undo slot.
 int connectSelected(Scene& s,bool detach=false){
  if(!selection.active||(!detach&&!(limitKN>=.01f&&limitKN<=1.e8f)))return 0;
  int n=0,affected=0;bool changed=false;
  for(int i=0;i<s.n;i++)firstJoint[i]=-1;
  for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];
   if(selected(s,c.a)&&selected(s,c.b)){
    affected++;
    if(detach){changed=true;continue;}
    if(c.limit!=limitKN){c.limit=limitKN;changed=true;}
   }
   int i=minv(c.a,c.b);
   nextJoint[n]=firstJoint[i];firstJoint[i]=n;
   draftJoints[n++]=c;
  }
  if(!detach&&!sweep.pairs(s,[&](int a,int b){
   if(!selected(s,a)||!selected(s,b))return true;
   V point;
   if(!jointContact(s,a,b,point))return true;
   for(int k=firstJoint[a];k!=-1;k=nextJoint[k]){
    auto c=draftJoints[k];if(maxv(c.a,c.b)==b)return true;
   }
   if(n==MAX_CONNECTIONS)return false;
   draftJoints[n++]={a,b,limitKN};changed=true;affected++;return true;
  }))return -1;
  if(changed){
   history.mark(s);
   s.jointCount=n;for(int k=0;k<n;k++)s.joints[k]=draftJoints[k];
   s.preset=3;dirty=true;
  }
  return affected;
 }
