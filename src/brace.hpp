// Part of MapEditor. Use the same candidate for the outline and final edit.
// One history entry owns the geometry and all newly installed bolts.
 struct BracePlan {
  int beam;
  PickFace from,to;
  Paint ink;
  Cell cell;
  const char* error;
  int bolts;
  bool insert;int fastening;
 };
 static bool braceTarget(const Scene& s,PickFace f){
  if(f.ground())return true;
  return f.valid()&&f.id>=0&&f.id<s.n&&!s.part[f.id]&&
   (s.form[f.id]==CUBOID||s.form[f.id]==BLOCK);
 }
 static V endSlope(Q q,int axis,V normal){
  V n=rotate(unturn(q),normal);
  V slope=directionOf(axis)-n*(1.f/component(n,axis));
  (axis==1?slope.x:axis==2?slope.y:slope.z)=0;
  return dot(slope,slope)<1.e-12f?V{}:slope;
 }
 const char* checkBrace(const Scene& s,BracePlan& plan,V stock,float rho)const{
  Paint& p=plan.ink;
  const int beam=plan.beam;
  if(!p.validSpan()||(!plan.insert&&p.mitre.any()&&
      component(p.span,p.member.axis())-Mitre::extent(p.mitre.hi-p.mitre.lo,p.span)<.0099f))return "Торцы пересеклись или слишком острый угол запила";
  p.kg=rho*paintVolume(p,s.dims.edge);
  if(!(p.kg>=.000001f&&p.kg<=1.e9f))return "Масса вне диапазона";
  if(beam<0){
   if(s.n>=s.limits.blocks)return "Достигнут лимит деталей";
   if(!freePosition(s,stock,p,plan.cell))return "Нет места для подкоса";
  }else{
   plan.cell=gridCell(s.home[beam],s.phase);
   p.shift+=stock-p.stock(s.home[beam]);
   if(!fitsMap(s,s.home[beam],p))return "Балка выйдет за границы карты";
  }
  V home=position(plan.cell,s.phase);
  if(colliding(s,plan.cell,p,beam)>=0)return "Запилу мешает другая деталь";
  int id=beam<0?s.n:beam;
  int bolts=0;
  if(!plan.insert)plan.fastening=beam<0||cutBolt?BOLT:0;
  JointSite site={};V center;
  for(int t=0;t<(beam<0?2:1);t++){
   auto f=t?plan.from:plan.to;
   if(f.ground()){
    auto bottom=fitBounds(home,p);
    if(ab(bottom.center.y-bottom.half.y-floorPlane)>fitTolerance)
     return "Торец должен лежать на земле";
    continue;
   }
   if(plan.fastening)++bolts;
   Connection c={id,f.id,limitKN,byte(plan.fastening),2,50,50};
   if(!fastenerSite(home,p,s.home[f.id],s.paint(f.id),c,site)||
      ab(dot(site.normal,f.normal))<.99999f||ab(dot(site.point-f.center,f.normal))>.0001f)
    return "Торец не попал на выбранную грань";
  }
  if(beam>=0)for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];if(c.a!=id&&c.b!=id)continue;
   Paint a=c.a==id?p:s.paint(c.a),b=c.b==id?p:s.paint(c.b);
   if(!fastenerSite(s.home[c.a],a,s.home[c.b],b,c,site)||
      (c.kind==WELD&&!faceCentroid(s.home[c.a],a,s.home[c.b],b,center)))
    return "Запил нарушит существующее крепление";
   if((c.a==plan.to.id||c.b==plan.to.id)&&
      (c.kind==WELD||(pointJoint(c.kind)&&c.u==50&&c.v==50)))bolts=0;
  }
  if(bolts&&(s.jointCount+bolts>MAX_CONNECTIONS||!(limitKN>=.01f&&limitKN<=1.e8f)))
   return "Проверьте прочность и лимит креплений";
  plan.bolts=bolts;
  return nullptr;
 }
 // Front-view picks may fall on coplanar faces. Keep the two elevations
 // and lateral stations, moving each point to the side facing its partner.
 static PickFace innerFace(const Scene& s,PickFace f,V toward){
  float best=0;PickFace out={};
  auto box=orientedBoxes(s.home[f.id],s.paint(f.id)).boxes[f.part];
  for(int axis=1;axis<=3;axis++)if(axis!=axisIndex(f.axis)){
   V n=rotate(s.rotation(f.id),directionOf(axis));
   float d=dot(toward-box.center,n),reach=component(box.half,axis);
   if(ab(d)-reach<=best)continue;
   best=ab(d)-reach;
   V mid=f.point-f.normal*dot(f.point-box.center,f.normal);
   out=pickedFace(s,f.id,d>0?axis:-axis,f.part,mid);
  }
  return out;
 }
 BracePlan bracePreview(const Scene& s,PickFace from,PickFace to,const Paint* section=nullptr)const{
  BracePlan plan={};plan.beam=-1;
  auto reject=[&](const char* reason){plan.error=reason;return plan;};
  if(!braceTarget(s,from)||!braceTarget(s,to)||from.id==to.id)
   return reject("Укажите две разные опоры с плоскими гранями");
  if(!from.ground()&&!to.ground()&&dot(from.normal,to.normal)>.99999f){
   PickFace a=innerFace(s,from,to.point),b=innerFace(s,to,from.point);
   if(!a.valid()||!b.valid())return reject("Укажите внутренние грани опор");
   from=a;to=b;
  }
  plan.from=from;plan.to=to;
  V delta=to.point-from.point;float length=len(delta);
  if(length<.01f)return reject("Слишком близкие точки");
  V along=delta*(1.f/length);
  if(dot(from.normal,along)<.1f||dot(to.normal,along)>-.1f)
   return reject("Выберите обращённые друг к другу грани");
  Paint p=section?*section:brush;
  bool useBeam=p.form==CUBOID&&p.member.kind==BEAM;
  if(!useBeam)p=palette[2].paint;
  float size=.16f/s.dims.unit();
  float height=useBeam?component(p.span,p.member.v):size;
  float width=useBeam?component(p.span,p.member.u):size;
  float rho=s.recipes.has(p.recipe)?s.recipes.get(p.recipe).rho:densities[p.surface.kind];
  p.form=CUBOID;p.span={length,height,width};p.member={BEAM};p.member.align(1);
  p.shift={};p.part=0;p.diameter=0;
  V up=ab(along.y)<.9999f?V{0,1,0}:V{0,0,1};
  up=unit(up-along*dot(up,along));
  p.orientation=spanRotation(1,along,up);
  p.mitre={endSlope(p.rotation(),1,from.normal),endSlope(p.rotation(),1,to.normal)};
  plan.ink=p;plan.error=checkBrace(s,plan,(from.point+to.point)*.5f,rho);
  return plan;
 }
 BracePlan cutPreview(const Scene& s,int beam,PickFace to)const{
  BracePlan plan={};plan.beam=beam;
  auto reject=[&](const char* reason){plan.error=reason;return plan;};
  if(beam<0||beam>=s.n||s.form[beam]!=CUBOID||s.member[beam].kind>BEAM)
   return reject("Выберите одну балку или брус");
  if(!braceTarget(s,to)||beam==to.id)return reject("Укажите плоскую грань другой детали");
  Paint p=s.paint(beam);
  if(!p.member.kind){
   int a=p.span.x>=p.span.y&&p.span.x>=p.span.z?1:p.span.y>=p.span.z?2:3;
   p.member.kind=BEAM;p.member.align(a);
  }
  int a=p.member.axis();V axis=directionOf(a),along=rotate(p.rotation(),axis),stock=p.stock(s.home[beam]);
  float old=component(p.span,a),speed=dot(along,to.normal);
  // From a front view the desired face can be edge-on. Intersect the
  // centreline with the nearest visible entrance plane of that support.
  if(to.ground()&&ab(speed)<.1f)return reject("Ось балки почти параллельна земле");
  if(ab(speed)<.1f){
   float nearest=1.e10f;PickFace target={};
   for(int k=1;k<=3;k++){
    V n=rotate(s.rotation(to.id),directionOf(k));float d=dot(along,n);
    if(ab(d)<.1f)continue;
    int side=dot(to.point-stock,along)<0?-1:1;
    auto f=pickedFace(s,to.id,d*side>0?-k:k,to.part,to.point);
    float t=dot(f.center-stock,f.normal)/dot(along,f.normal);
    V point=stock+along*t;
    f=pickedFace(s,to.id,f.axis,f.part,point);
    if(t*side>0&&len(f.point-point)<.0001f&&ab(t)<nearest){target=f;nearest=ab(t);}
   }
   if(!target.valid())return reject("Направьте ось балки к опоре");
   to=target;speed=dot(along,to.normal);
  }
  int side=speed<0?1:-1;
  float dist=dot(to.center-stock,to.normal)/speed;
  if(side*dist<=0)return reject("Укажите ближнюю грань опоры");
  float grow=side*dist-old*.5f;
  V slope=endSlope(p.rotation(),a,to.normal);
  if(ab(grow)<fitTolerance&&len((side<0?p.mitre.lo:p.mitre.hi)-slope)<.000001f)
   return reject("Торец уже подогнан");
  (side<0?p.mitre.lo:p.mitre.hi)=slope;
  p.span+=axis*grow;to.point=stock+along*dist;
  plan.to=to;plan.ink=p;
  plan.error=checkBrace(s,plan,stock+along*(.5f*side*grow),s.density(beam));
  return plan;
 }
 const char* applyBrace(Scene& s,const BracePlan& plan,bool preview=false){
  if(plan.error)return plan.error;
  bool fresh=plan.beam<0;int id=fresh?s.n:plan.beam;
  if(id>=s.limits.blocks||!plan.ink.validSpan()||!braceTarget(s,plan.to)||
    (fresh&&!braceTarget(s,plan.from))||(!fresh&&id>=s.n)||s.jointCount+plan.bolts>MAX_CONNECTIONS)
   return "Обновите выбор опор";
  if(!preview)markSelection(s);
  if(fresh){
   s.home[id]=position(plan.cell,s.phase);s.name[id]=plan.insert?ObjectName{"Вставка"}:ObjectName{"Подкос"};++s.n;
  }
  s.set(id,plan.ink);
  if(plan.bolts)for(int k=fresh?0:1;k<2;k++){
   PickFace f=k?plan.to:plan.from;
   if(!f.ground())s.joints[s.jointCount++]={id,f.id,limitKN,byte(plan.fastening),2,50,50};
  }
  if(!preview){
   reindex(s);selectMatching(s,[&](int i){return i==id;});
   reference=id+1;dirty=true;s.preset=3;
  }
  return nullptr;
 }
