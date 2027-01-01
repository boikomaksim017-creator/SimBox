// Part of MapEditor. Draft edits never touch the live scene. The modal
// inspector borrows the history swap buffer for a full geometry preview.
 struct ObjectEdit {
  bool open,typing,replaceText,material,lockMass;
  int id,collision,links,lost;
  ObjectName name;
  Paint ink;
  V location,size;
  float wallMM,rho,mass;
  // Orient the span with the material axes, including asymmetric profiles.
  void orient(int axis,bool turn){
   Member& m=ink.member;
   float l=component(size,m.axis()),w=component(size,m.u),h=component(size,m.v);
   if(turn){int prev=m.u;m.u=m.v;m.v=-prev;}
   else m.align(axis);
   size=directionOf(m.axis())*l+directionOf(axisIndex(m.u))*w+directionOf(axisIndex(m.v))*h;
  }
  void setMaterial(const Scene& s,int slot){
   if(slot<materialCount){
    ink.surface=palette[slot].paint.surface;
    ink.recipe=0;rho=densities[slot];
   }else{
    ink.recipe=slot-materialCount+1;
    auto& r=s.recipes.get(ink.recipe);
    ink.surface=r.surface;rho=r.rho;
   }
   lockMass=false;
  }
  void rename(int c){
   auto& text=name.value;int n=maxv(name.length(),0);
   if(replaceText||c==127)n=0;
   replaceText=false;
   if(c==8&&n)do{--n;}while(n&&(byte(text[n])&192)==128);
   if(c>=32&&c!=127&&n+(c>127?2:1)<=47){
    if(c>127){text[n++]=char(192|(c>>6));c=128|(c&63);}
    text[n++]=char(c);
   }
   memset(text+n,0,sizeof(text)-n);
  }
  bool renamed(const ObjectName& before)const{
   for(int i=0;i<48;i++){
    if(name.value[i]!=before.value[i])return true;
    if(!name.value[i])break;
   }
   return false;
  }
 } itemEdit;
 static V objectPosition(const Scene& s,int i){
  auto b=fitBounds(s.home[i],s.paint(i));
  V p=b.center;p.y-=b.half.y+(pitch-blockSide)*.5f;
  if(ab(p.y)<.000001f)p.y=0;
  return p*s.dims.unit();
 }
 void beginObject(const Scene& s,int i){
  if(i<0||i>=s.n)return;
  cancel();history.temp=s;itemEdit={};
  auto& d=itemEdit;
  d.open=true;d.id=i;d.name=s.name[i];d.ink=s.paint(i);
  d.location=objectPosition(s,i);d.size=s.halfSize(i)*(2*s.dims.unit());
  d.wallMM=d.ink.member.wall*(1000*s.dims.unit());d.rho=s.density(i);d.mass=s.kg[i];
 }
 // Preserve exact dimensions and offsets when the user edits only a name
 // or material. Even a tiny unintended shift would turn a bonded cube loose.
 const char* inspectObject(const Scene& s){
  auto& d=itemEdit;int i=d.id;
  if(!d.open||i<0||i>=s.n)return "Выберите деталь";
  auto& draft=history.temp;
  d.links=d.lost=0;d.collision=-1;
  float unit=s.dims.unit();
  Paint p=d.ink;
  if(p.form==CUBOID){
   auto span=[&](float v,float old){return v==old*unit?old:v/unit;};
   V old=s.span[i];p.span={span(d.size.x,old.x),span(d.size.y,old.y),span(d.size.z,old.z)};
   if(p.member.profile()){
    float wall=s.member[i].wall;
    p.member.wall=d.wallMM==wall*(1000*unit)?wall:d.wallMM/(1000*unit);
    if(!(p.member.wall>=.0005f&&p.member.wall<=p.member.maxWall(p.span)))return "Проверьте толщину стенок";
   }
  }else if((p.form!=BLOCK||p.part)&&d.size.x!=s.side(i)*unit){
   // Spheres, prisms and fixtures have a single size. Zero in the map
   // means the unscaled primitive, never a zero-width object.
   if(!(d.size.x>0))return "Проверьте размер детали";
   p.diameter=d.size.x==s.dims.edge?0:d.size.x/unit;
  }
  if(!p.validSpan())return "Проверьте размеры детали";
  float volume=paintVolume(p,s.dims.edge);
  if(d.lockMass)d.rho=d.mass/volume;
  else if(d.rho==s.density(i)&&volume==paintVolume(s.paint(i),s.dims.edge))d.mass=s.kg[i];
  else d.mass=d.rho*volume;
  if(!(d.mass>=.000001f&&d.mass<=1.e9f))return "Масса вне диапазона";
  p.kg=d.mass;
  V displacement=(d.location-objectPosition(s,i))*(1.f/unit);
  auto a=fitBounds(s.home[i],s.paint(i)),b=fitBounds(s.home[i],p);
  displacement.x+=a.center.x-b.center.x;
  displacement.z+=a.center.z-b.center.z;
  displacement.y+=(a.center.y-a.half.y)-(b.center.y-b.half.y);
  p.shift+=displacement;
  draft.set(i,p);
  if(!d.name.valid())return "Проверьте название";
  if(!fitsMap(s,s.home[i],p))return "За границами карты";
  for(int j=0;j<s.n;j++)if(i!=j&&solidsOverlap(draft,i,j)){
   d.collision=j;return "Пересечение деталей";
  }
  for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];
   if(c.a==i||c.b==i){
    V at;d.links++;
    if(!jointContact(draft,c.a,c.b,at))d.lost++;
   }
  }
  return nullptr;
 }
 const char* applyObject(Scene& s){
  if(const char* error=inspectObject(s))return error;
  auto& d=itemEdit;int i=d.id;
  Paint ink=history.temp.paint(i);
  bool changed=!samePaint(ink,s.paint(i));
  if(changed||d.renamed(s.name[i])){
   Cell dst=gridCell(s.home[i],s.phase);
   if(changed){
    if(!retarget(s,i,ink,dst))return "Нет места для детали";
    V anchor=position(dst,s.phase);
    if(!fitsMap(s,anchor,ink))return "За границами карты";
    for(int j=0;j<s.n;j++)if(i!=j&&solidsOverlap(anchor,ink,s.home[j],s.paint(j)))return "Пересечение деталей";
   }
   markSelection(s);
   if(changed){
    s.home[i]=position(dst,s.phase);s.set(i,ink);reindex(s);
    if(s.jointCount)pruneJoints(s);
   }
   s.name[i]=d.name;s.preset=3;dirty=true;
   selectMatching(s,[&](int j){return j==i;});
  }
  d.open=false;return nullptr;
 }
 // mode -1 aligns bases, 0 centres and +1 tops. Check the completed
 // arrangement, including collisions *between* selected objects, before
 // recording any history or removing connections.
 bool alignY(Scene& s,int mode,int reference=-1){
  if(!selection.active||mode< -1||mode>1)return false;
  if(reference<0)for(int i=s.n-1;i>=0;i--)if(selected(s,i)){reference=i;break;}
  if(reference<0||reference>=s.n||!selected(s,reference))return false;
  auto heightAt=[&](int i){
   auto b=fitBounds(s.home[i],s.paint(i));return b.center.y+mode*b.half.y;
  };
  auto& draft=history.temp;draft=s;
  float target=heightAt(reference);bool changed=false;
  for(int i=0;i<s.n;i++)if(i!=reference&&selected(s,i)){
   float delta=target-heightAt(i);if(ab(delta)<=.000001f)continue;
   draft.shift[i].y+=delta;
   if(!fitsMap(draft,i))return false;
   changed=true;
  }
  if(!changed||!sweep.pairs(draft,[&](int i,int j){
   return (s.shift[i].y==draft.shift[i].y&&s.shift[j].y==draft.shift[j].y)||!solidsOverlap(draft,i,j);
  }))return false;
  markSelection(s);s=draft;
  if(s.jointCount)pruneJoints(s);
  reindex(s);s.preset=3;dirty=true;return true;
 }
