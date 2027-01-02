// Part of MapEditor. Use an actual picked flat face, including a web or
// flange within a profile. Its signed axis is local to the stock.
 struct PickFace {
  int id,axis,part;
  V center,normal,u,v,point;
  bool valid()const{return axis!=0;}
  bool ground()const{return id==-1&&axis==2;}
 };
 static PickFace pickedFace(const Scene& s,int i,int axis,int part,V cursor){
  if(i<0||i>=s.n||!axis||axisIndex(axis)>3)return {};
  Paint p=s.paint(i);
  if(p.part||(p.form!=CUBOID&&p.form!=BLOCK))return {};
  Profile pieces=orientedBoxes(s.home[i],p);
  if(part<0||part>=pieces.count)return {};
  auto box=pieces.boxes[part];Q q=p.rotation();
  int a=axisIndex(axis)%3+1,b=a%3+1;
  if(p.mitre.any()){
   // The end plane can be tilted relative to the stock's length axis.
   // Use its real normal and project the click in that plane.
   int base=axis>0?1<<(axis-1):0,da=1<<(a-1),db=1<<(b-1);
   V p00=p.corner(base),p10=p.corner(base|da),p01=p.corner(base|db),p11=p.corner(base|da|db);
   V center=p.stock(s.home[i])+rotate(q,(p00+p10+p01+p11)*.25f);
   V u=rotate(q,(p10-p00+p11-p01)*.25f),v=rotate(q,(p01-p00+p11-p10)*.25f);
   V n=unit(cross(u,v))*(axis<0?-1.f:1.f);
   return {i,axis,part,center,n,u,v,cursor-n*dot(cursor-center,n)};
  }
  V n=rotate(q,directionOf(axis)),x=rotate(q,directionOf(a)),y=rotate(q,directionOf(b));
  V center=box.center+n*component(box.half,axis);
  float hx=component(box.half,a),hy=component(box.half,b);
  V grab=center+x*clamp(dot(cursor-center,x),-hx,hx)+y*clamp(dot(cursor-center,y),-hy,hy);
  return {i,axis,part,center,n,x*hx,y*hy,grab};
 }
 static PickFace groundFace(V point){
  point.y=floorPlane;
  return {-1,2,0,point,{0,1,0},{.12f,0,0},{0,0,-.12f},point};
 }
 enum {NO_DOCK,FACE_DOCK,SPAN_DOCK,BRACE_DOCK,CUT_DOCK,INSERT_DOCK};
 int insertJoint; // 0 = free contact, otherwise a native fastener type
 bool addingMember()const{return dock.mode==BRACE_DOCK||dock.mode==INSERT_DOCK;}
 struct Dock {
  int mode;
  PickFace source,hover;
  bool show,ready;
  const char* error;
  int beam;
  V firstPoint,lastPoint;
 } dock;
 bool dockPoint,dockWeld,cutBolt;
 float braceHeightM,braceWidthM;
 bool spanTool()const{return framing()&&(brush.member.kind==BEAM||brush.member.profile());}
 void toggleDock(int mode){
  bool stop=dock.mode==mode;
  cancel();
  if(!stop)dock.mode=mode;
 }
 // Half-angle quaternion mapping one unit vector to another. At a half
 // turn choose a repeatable hinge in the picked face. Prefer world up
 // for side faces so bringing two column sides together keeps them upright.
 static Q faceTurn(PickFace a,PickFace b){
  V from=a.normal,to=b.normal*(-1.f);
  V hinge=cross(from,to);float sn=len(hinge),cs=clamp(dot(from,to),-1.f,1.f);
  if(sn<.0000005f){
   if(cs>0)return {0,0,0,1};
   hinge=unit(ab(from.y)<.99f?V{0,1,0}-from*from.y:a.u);
   return {hinge.x,hinge.y,hinge.z,0};
  }
  if(cs>=0)return normalized({hinge.x,hinge.y,hinge.z,1+cs});
  // Avoid cancellation of 1+cos near 180 degrees.
  hinge=hinge*((1-cs)/sn);
  return normalized({hinge.x,hinge.y,hinge.z,sn});
 }
 // Always rebuild from the original scene. An invalid position leaves
 // geometry, external links, selection and the undo stack untouched.
 const char* previewDock(const Scene& s,PickFace target){
  dock.ready=dock.show=false;blocked=false;obstruction=-1;
  PickFace a=dock.source;
  if(!a.valid()||!target.valid()||a.id<0||a.id>=s.n||target.id<0||target.id>=s.n||
     !selected(s,a.id)||selected(s,target.id))return "Укажите грань за пределами выделения";
  Q q=faceTurn(a,target);
  V from=dockPoint?a.point:a.center,to=dockPoint?target.point:target.center;
  Scene& d=history.temp;d=s;
  for(int i=0;i<s.n;i++){
   indices[i]=selected(s,i);
   if(!indices[i])continue;
   Paint p=s.paint(i);
   V center=to+rotate(q,envelope(s.home[i],p).center-from);
   p.orientation=storedRotation(spin(q,p.rotation()));
   p.shift+=center-envelope(s.home[i],p).center;
   d.set(i,p);
   if(!fitsMap(d,i))return "Выделение выходит за границы карты";
  }
  dock.show=true;
  if(!checkGeometry(s.n))return "Детали пересекаются";
  // A positive contact area is needed on the two picked patches, even
  // if another pair of faces would also permit a joint.
  V x=unit(target.u),y=unit(target.v);
  V center=to+rotate(q,a.center-from);
  FacePatch patch;
  if(!patch.clip(x,y,len(target.u),len(target.v),center-target.center,rotate(q,a.u),rotate(q,a.v)))
   return "Грани касаются только краем";
  snapMark=target.center+patch.center;
  if(dockWeld){
   V point;
   if(!jointContact(d,a.id,target.id,point))return "Для соединения нужен брус или каркас";
   if(!(limitKN>=.01f&&limitKN<=1.e8f))return "Проверьте прочность соединения";
  }
  pruneJoints(d);
  if(dockWeld){
   int i=minv(a.id,target.id),j=maxv(a.id,target.id),k=0;
   for(;k<d.jointCount;k++){
    auto c=d.joints[k];
    if(minv(c.a,c.b)==i&&maxv(c.a,c.b)==j)break;
   }
   if(k==MAX_CONNECTIONS)return "Превышен лимит соединений";
   if(k==d.jointCount)d.joints[d.jointCount++]={i,j,limitKN};
   else if(d.joints[k].kind==WELD)d.joints[k].limit=limitKN;
   else return "У пары уже есть крепёж. Отключите «Создать стык»";
  }
  dock.ready=true;return nullptr;
 }
 bool commitDock(Scene& s){
  if(dock.mode!=FACE_DOCK||!dock.ready||blocked)return false;
  markSelection(s);s=history.temp;
  reindex(s);s.preset=3;dirty=true;cancel();
  return true;
 }

 // Repair a small gap between already parallel faces without changing
 // the orientation. Bounding boxes are not the surfaces of a tilted body.
 bool closeOrientedGap(Scene& s,int i,int j){
  Paint a=s.paint(i),b=s.paint(j);
  V contact;
  Profile p=orientedBoxes(s.home[i],a),q=orientedBoxes(s.home[j],b);
  FitBasis u(a.rotation(),a.form),v(b.rotation(),b.form);
  float best=pitch+fitTolerance;V shift={};
  for(int k=0;k<p.count;k++)for(int l=0;l<q.count;l++){
   auto first=p.boxes[k],second=q.boxes[l];
   for(int axis=0;axis<3;axis++)for(int other=0;other<3;other++){
    V n=u.axis(axis);
    if(len(cross(n,v.axis(other)))>1.e-6f)continue;
    float dist=dot(second.center-first.center,n);
    float gap=ab(dist)-component(first.half,axis+1)-component(second.half,other+1);
    if(gap<=fitTolerance||gap>best)continue;
    V delta=n*(dist<0?gap:-gap);
    ProfileBox moved=second;moved.center+=delta;
    if(!orientedContact(first,u,moved,v,contact))continue;
    best=gap;shift=delta;
   }
  }
  if(!dot(shift,shift))return false;
  if(shift.y>fitTolerance||(ab(shift.y)<=fitTolerance&&b.form!=CUBOID&&a.form==CUBOID)){
   shift=shift*(-1);j=i;
  }
  Paint ink=s.paint(j);ink.shift+=shift;
  if(!fitsMap(s,s.home[j],ink))return false;
  for(int k=0;k<s.n;k++)if(k!=j&&solidsOverlap(s.home[j],ink,s.home[k],s.paint(k)))return false;
  markSelection(s);s.set(j,ink);reindex(s);pruneJoints(s);s.preset=3;dirty=true;return true;
 }

 // For an already laid row use the last selected slab as a fixed datum.
 // Match the broad planes and the ends, including rows on a slope.
 const char* lineUpSlabs(Scene& s,int fixed){
  int i=-1;
  for(int j=0;j<s.n;j++)if(j!=fixed&&selected(s,j)){if(i>=0)return "Выберите две плиты";i=j;}
  if(i<0||fixed<0||fixed>=s.n||!selected(s,fixed)||s.member[i].kind!=SLAB||
     s.member[fixed].kind!=SLAB)return "Выберите две плиты";
  Q frame=s.rotation(fixed);
  V a=s.halfSize(fixed),b=s.halfSize(i);
  int thin=s.member[fixed].axis();
  if(thin!=s.member[i].axis())return "Для разных осей выберите стыковку по граням";
  V offset=rotate(unturn(frame),s.center(i)-s.center(fixed));
  int x=thin%3+1,y=x%3+1;
  auto distance=[&](int axis){return ab(component(offset,axis))/component(a+b,axis);};
  int normal=distance(x)>distance(y)?x:y;
  V delta=directionOf(normal)*(component(a+b,normal)*(component(offset,normal)<0?-1.f:1.f))+
          directionOf(thin)*component(b-a,thin);
  Paint ink=s.paint(i);ink.orientation=s.orientation[fixed];
  ink.shift+=s.center(fixed)+rotate(frame,delta)-s.center(i);
  if(!fitsMap(s,s.home[i],ink))return "Плита выходит за границы карты";
  for(int j=0;j<s.n;j++)if(j!=i&&solidsOverlap(s.home[i],ink,s.home[j],s.paint(j)))return "Плите мешает другая деталь";
  if(samePaint(ink,s.paint(i)))return "Кромки уже выровнены";
  markSelection(s);s.set(i,ink);reindex(s);pruneJoints(s);s.preset=3;dirty=true;
  return nullptr;
 }
