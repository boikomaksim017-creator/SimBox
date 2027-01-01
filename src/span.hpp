// Part of MapEditor. A span is a normal member. Its length and pose are
// solved against two real cap faces before committing a single brush stroke.
 struct SpanCap {
  V mid,n,u,v; // u and v are the two half-edges
  int face;
  float extent(V d)const{return ab(dot(d,u))+ab(dot(d,v));}
 };
 static SpanCap spanCap(const Scene& s,int i,int axis){
  V half=s.halfSize(i);
  Q q=s.rotation(i);
  auto edge=[&](int a){return rotate(q,directionOf(a)*component(half,a));};
  V n=rotate(q,directionOf(axis));
  int sign=n.y<0?-1:1;
  n=n*float(sign);
  V center=envelope(s.home[i],s.paint(i)).center;
  return {center+n*component(half,axis),n,edge(axis%3+1),edge((axis+1)%3+1),axis*sign};
 }
 // Use the largest quaternion component to avoid the singularity at 180°.
 static Q spanRotation(int axis,V along,V up){
  V side=unit(cross(along,up));
  V x=axis==1?along:axis==2?side:side*(-1.f);
  V y=axis==2?along:up,z=axis==1?side:axis==2?up:along;
  float trace=x.x+y.y+z.z;
  if(trace>0)return storedRotation({y.z-z.y,z.x-x.z,x.y-y.x,1+trace});
  if(x.x>=y.y&&x.x>=z.z)return storedRotation({1+x.x-y.y-z.z,x.y+y.x,x.z+z.x,y.z-z.y});
  if(y.y>=z.z)return storedRotation({x.y+y.x,1+y.y-x.x-z.z,y.z+z.y,z.x-x.z});
  return storedRotation({x.z+z.x,y.z+z.y,1+z.z-x.x-y.y,x.y-y.x});
 }

 // Verify an actual bearing line under a pitched member, including flange
 // edges of rolled sections. Their bounding boxes alone could span a void.
 static bool spanEdge(const Scene& s,int i,V home,Paint p,V up,V side){
  Profile feet=orientedBoxes(home,p),cap=orientedBoxes(s.home[i],s.paint(i));
  auto reach=[](V h,V n){return ab(h.x*n.x)+ab(h.y*n.y)+ab(h.z*n.z);};
  V a=rotate(unturn(p.rotation()),up),b=rotate(unturn(s.rotation(i)),up);
  V x=rotate(unturn(p.rotation()),side),y=rotate(unturn(s.rotation(i)),side);
  for(int j=0;j<feet.count;j++)for(int k=0;k<cap.count;k++){
   auto f=feet.boxes[j],c=cap.boxes[k];V delta=f.center-c.center;
   if(ab(dot(delta,up)-reach(f.half,a)-reach(c.half,b))>fitTolerance)continue;
   if(ab(dot(delta,side))<reach(f.half,x)+reach(c.half,y)-fitTolerance)return true;
  }
  return false;
 }

 const char* spanBeam(const Scene& s,int first,int second,Paint& ink,Cell& target,
                      int* firstFace=nullptr,int* secondFace=nullptr)const{
  if(first<0||second<0||first>=s.n||second>=s.n||first==second)return "Выберите две разные опоры";
  if(ink.form!=CUBOID||!ink.validSpan()||!(ink.member.kind==BEAM||ink.member.profile()))
   return "Выберите балку или профиль";
  auto valid=[&](int i){return (s.form[i]==BLOCK||s.form[i]==CUBOID)&&!s.part[i];};
  if(!valid(first)||!valid(second))return "Нужны опоры с плоскими гранями";

  SpanCap a={},b={},flatA={},flatB={};
  // Prefer broad, coplanar faces at any pitch or yaw. Search all axes:
  // a steeply banked slab need not have its largest normal along world Y.
  for(int j=1;j<=3;j++)for(int k=1;k<=3;k++){
   auto r=spanCap(s,first,j),t=spanCap(s,second,k);
   if(r.n.y>flatA.n.y)flatA=r;
   if(t.n.y>flatB.n.y)flatB=t;
   if(r.n.y<=maxv(a.n.y,.0001f)||len(r.n-t.n)>1.e-6f)continue;
   if(ab(dot(r.mid-t.mid,r.n))<=fitTolerance){a=r;b=t;}
  }
  const bool stepped=!a.n.y;
  V start,end,up;
  if(!stepped){
   up=a.n;
   start=a.mid;end=b.mid-up*dot(b.mid-a.mid,up);
  }else{
   // A tilted underside must touch both caps on their downhill edges.
   // Joining cap centres instead would bury half of each edge in the beam.
   a=flatA;b=flatB;
   V vertical={0,1,0};
   if(len(a.n-vertical)>1.e-6f||len(b.n-vertical)>1.e-6f)
    return "Наклонные грани должны лежать в одной плоскости";
   V delta=b.mid-a.mid;
   V along=unit(ab(dot(delta,unit(a.u)))>ab(dot(delta,unit(a.v)))?a.u:a.v);
   if(dot(along,delta)<0)along=along*(-1.f);
   V side=unit(cross(along,vertical));
   if(minv(ab(dot(unit(b.u),side)),ab(dot(unit(b.v),side)))>1.e-6f)
    return "Разверните опоры параллельно друг другу";
   float offset=dot(delta,side),lo=maxv(-a.extent(side),offset-b.extent(side));
   float hi=minv(a.extent(side),offset+b.extent(side));
   if(hi-lo<=fitTolerance)return "Выровняйте опоры, чтобы балка легла на оба ребра";
   float sign=delta.y>0?-1.f:1.f;
   start=a.mid+side*((lo+hi)*.5f)+along*(sign*a.extent(along));
   end=b.mid+side*((lo+hi)*.5f-offset)+along*(sign*b.extent(along));
   if(dot(end-start,along)<=fitTolerance)return "Раздвиньте опоры";
   up=unit(cross(side,end-start));
  }
  V along=unit(end-start);
  if(len(end-start)<.01f)return "Раздвиньте опоры";
  float margin=.05f/s.dims.unit();
  float left=margin+a.extent(along)-dot(a.mid-start,along);
  float right=margin+b.extent(along)+dot(b.mid-end,along);
  float length=len(end-start)+left+right;
  int axis=ink.member.axis(),height=axis==2?3:2;
  Paint p=ink;
  float prior=component(ink.span,axis);
  p.span+=directionOf(axis)*(length-prior);
  p.orientation=spanRotation(axis,along,up);p.shift={};
  if(!p.validSpan())return "Пролёт слишком длинный";
  p.kg=ink.kg*(length/prior);
  if(!(p.kg>=.000001f&&p.kg<=1.e9f))return "Проверьте массу балки";
  V center=(start+end+along*(right-left)+up*component(p.span,height))*.5f;
  Cell cell;
  if(!freePosition(s,center,p,cell))return "Пролёт выходит за границы карты";
  if(colliding(s,cell,p)>=0)return "Балка пересекает другую деталь";
  V home=position(cell,s.phase);
  auto touches=[&](int i){
   V contact;
   if(stepped)return spanEdge(s,i,home,p,up,unit(cross(along,up)));
   return faceCentroid(home,p,s.home[i],s.paint(i),contact);
  };
  if(!touches(first)||!touches(second))return "Нет контакта с одной из опор";
  if(firstFace)*firstFace=a.face;
  if(secondFace)*secondFace=b.face;
  ink=p;target=cell;
  return nullptr;
 }
