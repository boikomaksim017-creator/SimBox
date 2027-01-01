// Part of MapEditor. Use the same non-destructive preview for numeric
// input and dragging. The committed scene remains the source of every
// sample so a reversal never accumulates changes in shape, mass or angle.
 enum {MOVE_TOOL,TURN_TOOL,SIZE_TOOL};
 struct TransformFrame {
  Q basis;
  V center,half;
  bool proportional;
  int count;
  V direction(int axis)const{return rotate(basis,directionOf(axis));}
 };
 struct TransformDrag {
  TransformFrame frame;
  int mode,axis;
  bool active,uniform,changed;
  float angle,factor,lift;
  const char* error;
 } transform;
 int handleMode;
 float dragRadians,dragPhase;
 V previousDir,tangent;
 bool edgeOn;
 float degrees,percent;
 TransformFrame transformFrame(const Scene& s,int mode)const{
  TransformFrame f={};f.basis={0,0,0,1};
  V low={},high={};
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint p=s.paint(i);
   if(mode==SIZE_TOOL&&!f.count&&p.form!=SPHERE)f.basis=p.rotation();
   V center=rotate(unturn(f.basis),envelope(s.home[i],p).center);
   Q q=spin(unturn(f.basis),p.rotation());
   V half=p.form==SPHERE?s.halfSize(i):fitExtents(q,s.halfSize(i));
   // An affine stretch through dissimilar local axes would shear the
   // members. Preserve the cross-sections by scaling that group uniformly.
   if(p.form==SPHERE||prismForm(p.form)||p.part)f.proportional=true;
   if(mode==SIZE_TOOL&&!f.proportional)for(int j=1;j<=3;j++){
    V a=rotate(q,directionOf(j));
    if(maxv(ab(a.x),maxv(ab(a.y),ab(a.z)))<.999999f)f.proportional=true;
   }
   V a=center-half,b=center+half;
   low=f.count?V{minv(low.x,a.x),minv(low.y,a.y),minv(low.z,a.z)}:a;
   high=f.count?V{maxv(high.x,b.x),maxv(high.y,b.y),maxv(high.z,b.z)}:b;
   f.count++;
  }
  f.center=rotate(f.basis,(low+high)*.5f);f.half=(high-low)*.5f;
  return f;
 }
 bool beginTransform(const Scene& s,int mode,int axis,bool uniform=false){
  if(tool!=SELECT||!selection.active||axisIndex(axis)<1||axisIndex(axis)>3||
     (mode!=TURN_TOOL&&mode!=SIZE_TOOL))return false;
  cancel();
  auto& t=transform;t={};t.frame=transformFrame(s,mode);
  if(!t.frame.count)return false;
  t.active=true;t.mode=mode;t.axis=axis;t.factor=1;
  t.uniform=uniform||t.frame.proportional;
  history.temp=s;
  return true;
 }
 bool rejectTransform(const char* why){
  transform.error=why;blocked=true;return false;
 }
 bool previewTransform(const Scene& s,float value,bool proportional=false){
  auto& t=transform;
  if(!t.active)return false;
  Scene& d=history.temp;
  t.error=nullptr;t.lift=0;blocked=false;obstruction=-1;
  const bool turn=t.mode==TURN_TOOL;
  bool uniform=t.uniform||proportional;
  if(turn)t.angle=value;else t.factor=value;
  V dir=t.frame.direction(t.axis);
  Q rotation=axisTurn(dir,t.angle);
  t.changed=turn?ab(float(sin(t.angle*.5f)))>1.e-6f:ab(t.factor-1)>1.e-6f;
  if(!t.changed)return true;
  if(!(t.factor>0&&t.factor<1.e5f))return rejectTransform("Тяните ручку от противоположной грани");
  float bottom=1.e6f;
  for(int i=0;i<s.n;i++){
   indices[i]=selected(s,i);
   if(!indices[i])continue;
   Paint p=s.paint(i);
   V offset=envelope(s.home[i],p).center-t.frame.center;
   V desired;
   if(turn){
    desired=t.frame.center+rotate(rotation,offset);
    p.orientation=storedRotation(spin(rotation,p.rotation()));
   }else{
    V along=uniform?offset:dir*dot(offset,dir);
    desired=t.frame.center+offset+(along+dir*component(t.frame.half,t.axis))*(t.factor-1);
    if(p.form==CUBOID||(p.form==BLOCK&&!p.part)){
     if(p.form==BLOCK){p.span=s.halfSize(i)*2;p.diameter=0;p.form=CUBOID;}
     if(uniform){
      p.span=p.span*t.factor;
      if(p.member.profile())p.member.wall*=t.factor;
     }else{
      V local=rotate(unturn(p.rotation()),dir);
      int axis=ab(local.x)>.5f?1:ab(local.y)>.5f?2:3;
      p.span+=directionOf(axis)*(component(p.span,axis)*(t.factor-1));
     }
    }else p.diameter=p.side()*t.factor;
    if(!p.validSpan())return rejectTransform("Проверьте размер и толщину стенок");
    p.kg=s.density(i)*paintVolume(p,s.dims.edge);
    if(!(p.kg>=.000001f&&p.kg<=1.e9f))return rejectTransform("Масса вне диапазона");
   }
   p.shift+=desired-envelope(s.home[i],p).center;
   auto b=fitBounds(s.home[i],p);
   bottom=minv(bottom,b.center.y-b.half.y);
   d.set(i,p);
  }
  // A beam on the floor can tilt without burying its lower end. This
  // correction never lifts through neighbours or hides an intersection.
  if(bottom<floorPlane-fitTolerance&&(turn||uniform))t.lift=floorPlane-bottom;
  bool outside=false;
  for(int i=0;i<s.n;i++)if(indices[i]){
   d.shift[i].y+=t.lift;
   if(!fitsMap(d,i))outside=true;
  }
  if(outside)return rejectTransform("За границами карты");
  if(!checkGeometry(s.n))return rejectTransform("Детали пересекаются");
  return true;
 }
 bool showTransform()const{
  return transform.active&&transform.changed&&(!transform.error||obstruction>=0);
 }
 bool finishTransform(Scene& s){
  auto& t=transform;
  if(!t.active)return false;
  t.active=false;
  if(!t.changed||blocked||t.error)return false;
  markSelection(s);
  for(int i=0;i<s.n;i++)if(indices[i])s.set(i,history.temp.paint(i));
  int ref=reference;
  selectMatching(s,[&](int i){return indices[i]!=0;});reference=ref;
  reindex(s);pruneJoints(s);s.preset=3;dirty=true;
  return true;
 }
