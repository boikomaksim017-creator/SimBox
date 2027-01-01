// Part of MapEditor. Use real dimensions in a horizontal frame shared
// by the moving part and its neighbours. Never snap to a rotated AABB.
 struct EdgeSnap {
  int mask; // 1 = X, 4 = Z in the plane of the part
  int sides[2]; // negative and positive edges, independently highlighted
  V center,half,correction;
  Q frame;
 } edgeSnap;

 bool showEdges()const{
  return edgeSnap.mask&&!blocked&&!overflow&&(movingXZ||(placingBar()&&freePlan&&amount));
 }

 static bool squareAxes(Q q){
  for(int j=1;j<=3;j++){
   V n=rotate(q,directionOf(j));
   if(minv(n.x*n.x+n.z*n.z,minv(n.x*n.x+n.y*n.y,n.y*n.y+n.z*n.z))>1.e-12f)return false;
  }
  return true;
 }

 // The correction is a preview only. A blocked candidate must not make
 // a legal cursor position unusable or detach existing fasteners.
 bool edgeFits(const Scene& s,int moving,Paint p,V center)const{
  V home=moving<0?V{}:s.home[moving];
  p.shift+=center-envelope(home,p).center;
  if(!fitsMap(s,home,p))return false;
  for(int i=0;i<s.n;i++)if(i!=moving&&solidsOverlap(home,p,s.home[i],s.paint(i)))return false;
  if(moving>=0)for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];if(c.a!=moving&&c.b!=moving)continue;
   Paint a=c.a==moving?p:s.paint(c.a),b=c.b==moving?p:s.paint(c.b);
   JointSite site;V point;
   if(!fastenerSite(s.home[c.a],a,s.home[c.b],b,c,site)||
      (c.kind==WELD&&!faceCentroid(s.home[c.a],a,s.home[c.b],b,point)))return false;
  }
  return true;
 }

 V snapEdges(const Scene& s,Paint p,V raw,int axes,int moving=-1){
  EdgeSnap old=edgeSnap;edgeSnap={};
  if(!axes||p.form!=CUBOID||p.part||p.member.profile())return {};
  Q frame={0,0,0,1};
  V h=p.span*.5f;
  if(p.turned()){
   Q q=p.rotation();
   if(squareAxes(q))h=fitExtents(q,h);
   else{
    V up=rotate(q,{0,1,0});
    if(axes!=5||up.y<0||up.x*up.x+up.z*up.z>1.e-12f)return {};
    frame=q;
   }
  }
  Q inverse=unturn(frame);
  V prior=rotate(inverse,old.center-raw);
  const float capture=.025f/s.dims.unit(),release=.035f/s.dims.unit();
  struct Match {float delta,mate;int sides;bool held;};
  Match best[2]={};
  auto offer=[&](int axis,float d,int side,float mate=0){
   int bit=1<<(axis-1);
   if(!(axes&bit)||ab(d)>release)return;
   bool held=(placingFree||movingXZ)&&(old.mask&bit)&&ab(component(prior,axis)-d)<fitTolerance;
   if(!held&&ab(d)>capture)return;
   Match& b=best[axis/2];
   if(b.sides&&ab(b.delta-d)<=fitTolerance){
    b.sides|=side;if(!mate)b.mate=0;return;
   }
   if(!b.sides||(held!=b.held?held:ab(d)<ab(b.delta)))b={d,mate,side,held};
  };
  for(int i=0;i<s.n;i++){
   if(i==moving||!inSlice(s,i))continue;
   Paint q=s.paint(i);
   if(q.part||q.member.profile()||(q.form!=CUBOID&&q.form!=BLOCK))continue;
   V delta=rotate(inverse,s.center(i)-raw),half=s.halfSize(i);
   if(q.turned()||frame.w!=1.f||frame.y!=0){
    Q relative=spin(inverse,q.rotation());
    if(!squareAxes(relative))continue;
    half=fitExtents(relative,half);
   }
   V range=h+half;
   float vertical=ab(delta.y)-range.y;
   if(vertical>fitTolerance||ab(delta.x)>range.x+release||ab(delta.z)>range.z+release)continue;
   for(int axis=1;axis<=3;axis+=2){
    int other=4-axis;
    float d=component(delta,axis),gap=ab(d)-component(range,axis);
    float across=ab(component(delta,other))-component(range,other);
    // Opposite faces close a seam. Matching faces on a support or on
    // either side of that seam put both outside edges in one plane.
    if(vertical< -fitTolerance&&across< -fitTolerance)
     offer(axis,d<0?-gap:gap,d<0?1:2);
    bool support=ab(vertical)<=fitTolerance&&across< -fitTolerance;
    // A seam and its tangential edge can be reached in the same
    // gesture. Only engage the second guide if the seam actually closes.
    bool neighbour=vertical< -fitTolerance&&ab(across)<=release;
    if((support||neighbour)&&gap< -fitTolerance){
     float diff=component(half,axis)-component(h,axis);
     float mate=neighbour&&ab(across)>fitTolerance?(component(delta,other)<0?-across:across):0;
     offer(axis,d-diff,1,mate);offer(axis,d+diff,2,mate);
    }
   }
  }
  int mask=(best[0].sides?1:0)|(best[1].sides?4:0);
  auto accept=[&](int use){
   V local={use&1?best[0].delta:0,0,use&4?best[1].delta:0};
   if((use&1)&&best[0].mate&&ab(best[0].mate-local.z)>fitTolerance)return false;
   if((use&4)&&best[1].mate&&ab(best[1].mate-local.x)>fitTolerance)return false;
   V correction=rotate(frame,local);correction.y=0;
   if(!edgeFits(s,moving,p,raw+correction))return false;
   edgeSnap={use,{use&1?best[0].sides:0,use&4?best[1].sides:0},raw+correction,h,local,frame};
   return true;
  };
  if(mask&&!accept(mask)&&mask==5){
   int nearest=ab(best[0].delta)<ab(best[1].delta)?1:4;
   if(!accept(nearest))accept(5-nearest);
  }
  return edgeSnap.mask?edgeSnap.center-raw:V{};
 }

 void snapMove(const Scene& s,bool bypass){
  if(bypass||moveAxis==2||selectionCount(s)!=1||dot(moveDelta,moveDelta)<1.e-12f){
   edgeSnap={};return;
  }
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint p=s.paint(i);V start=envelope(s.home[i],p).center;
   moveDelta+=snapEdges(s,p,start+moveDelta,moveAxis?1<<(moveAxis-1):5,i);
   break;
  }
 }
