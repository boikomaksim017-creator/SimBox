// Part of MapEditor. The second pick is the datum, independent of object
// IDs. Project real web/flange rectangles onto each other, not world AABBs.
 struct Extension {
  int first,second,axis;
  float gap;
  Paint ink;
  PickFace from,to;
  V contact;
  const char* error;
 };
 Extension extendPreview(const Scene& s)const{
  Extension out={};
  auto reject=[&](const char* reason){out.error=reason;return out;};
  int a=-1,b=reference-1;
  if(!explicitSet||b<0||b>=s.n||!selected(s,b))
   return reject("Сначала щёлкните по первой детали, затем с Shift по второй");
  for(int i=0;i<s.n;i++)if(i!=b&&selected(s,i)){
   if(a>=0)return reject("Выберите только две детали");
   a=i;
  }
  if(a<0)return reject("Выберите вторую деталь с Shift");
  out.first=a;out.second=b;
  Paint p=s.paint(a),q=s.paint(b);
  if(p.mitre.any()||q.mitre.any())return reject("Для косого торца используйте Запил");
  if(p.form!=CUBOID||p.part)return reject("Сначала выберите брус, плиту, балку, колонну или профиль");
  if(q.part||(q.form!=CUBOID&&q.form!=BLOCK))return reject("Нужна плоская грань второй детали");
  Profile src=orientedBoxes(s.home[a],p),dst=orientedBoxes(s.home[b],q);
  FitBasis u(p.rotation(),p.form),v(q.rotation(),q.form);
  V stock=envelope(s.home[a],p).center;
  float largest=0;
  bool ambiguous=false;
  for(int i=0;i<3;i++)for(int j=0;j<3;j++){
   V n=u.axis(i),other=v.axis(j),tilt=cross(n,other);
   if(dot(tilt,tilt)>1.e-12f)continue;
   int x=(i+1)%3,y=(i+2)%3,r=(j+1)%3,t=(j+2)%3;
   for(int k=0;k<src.count;k++)for(int l=0;l<dst.count;l++){
    auto left=src.boxes[k],right=dst.boxes[l];
    V delta=right.center-left.center;
    float d=dot(delta,n);
    int sign=d<0?-1:1,axis=sign*(i+1);
    float h=component(left.half,axis),otherH=component(right.half,j+1);
    float gap=ab(d)-h-otherH;
    if(gap< -fitTolerance||(out.axis&&gap>out.gap+fitTolerance))continue;
    int targetAxis=(dot(n,other)<0?sign:-sign)*(j+1);
    V offset=delta+v.axis(j)*(targetAxis<0?-otherH:otherH);
    FacePatch patch;
    if(!patch.clip(u.axis(x),u.axis(y),component(left.half,x+1),component(left.half,y+1),
                   offset,v.axis(r)*component(right.half,r+1),v.axis(t)*component(right.half,t+1)))continue;
    if(gap<=fitTolerance)return reject("Грани уже соприкасаются");
    // A recessed surface inside a profile is not an end of the stock.
    if(ab(dot(left.center-stock,n)*sign+h-component(p.span,axis)*.5f)>fitTolerance)continue;
    if(out.axis&&ab(gap-out.gap)<=fitTolerance){
     if(axis!=out.axis){ambiguous=true;continue;}
     if(patch.area<=largest)continue;
    }else ambiguous=false;
    largest=patch.area;out.gap=gap;out.axis=axis;
    out.contact=left.center+n*(sign*h)+patch.center;
    out.from=pickedFace(s,a,axis,k,out.contact);
    out.to=pickedFace(s,b,targetAxis,l,out.contact+n*(sign*gap));
   }
  }
  if(!out.axis)return reject("Нет встречных параллельных граней с общей площадью");
  if(ambiguous)return reject("Подходят несколько граней. Уточните положение деталей");

  // Compensate for footprint rounding, including growth across a cell
  // boundary. The opposite face stays fixed in world coordinates.
  V center=stock+out.from.normal*(out.gap*.5f);
  p.span+=directionOf(axisIndex(out.axis))*out.gap;
  if(!p.validSpan())return reject("Новый размер выходит за допустимые пределы");
  p.shift+=center-envelope(s.home[a],p).center;
  p.kg=s.density(a)*paintVolume(p,s.dims.edge);
  if(!(p.kg>=.000001f&&p.kg<=1.e9f))return reject("Масса вне диапазона");
  if(!fitsMap(s,s.home[a],p))return reject("Деталь выйдет за границы карты");
  out.ink=p;
  for(int i=0;i<s.n;i++)if(i!=a&&solidsOverlap(s.home[a],p,s.home[i],s.paint(i)))
   return reject("Удлинению мешает другая деталь");
  JointSite site;V point;
  if(!fastenerSite(s.home[a],p,s.home[b],q,{a,b,1,GLUE,2,50,50},site)||
     !faceCentroid(s.home[a],p,s.home[b],q,point))
   return reject("Не удалось получить общую площадку для крепежа");
  // Never prune a joint as a side effect of growing a member.
  for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];if(c.a!=a&&c.b!=a)continue;
   Paint pa=c.a==a?p:s.paint(c.a),pb=c.b==a?p:s.paint(c.b);
   if(!fastenerSite(s.home[c.a],pa,s.home[c.b],pb,c,site)||
      (c.kind==WELD&&!faceCentroid(s.home[c.a],pa,s.home[c.b],pb,point)))
    return reject("Удлинение нарушит существующее крепление");
  }
  return out;
 }
 const char* extendToFace(Scene& s,Extension* result=nullptr){
  Extension e=extendPreview(s);
  if(result)*result=e;
  if(e.error)return e.error;
  markSelection(s);
  s.set(e.first,e.ink);
  selectMatching(s,[&](int i){return i==e.first||i==e.second;});
  reference=e.second+1;reindex(s);s.preset=3;dirty=true;
  return nullptr;
 }
