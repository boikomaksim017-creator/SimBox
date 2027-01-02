// A floor pick is a point, not an infinite cap. The lower edge must end
// exactly there. The ordinary 5 cm extension would go underground.
 const char* groundSpan(const Scene& s,PickFace a,PickFace b,Paint& ink,Cell& target)const{
  if(!a.ground()&&!b.ground())return "Укажите землю";
  if(ink.form!=CUBOID||!ink.validSpan()||!(ink.member.kind==BEAM||ink.member.profile()))
   return "Выберите балку или профиль";
  bool reverse=!a.ground();
  auto base=reverse?b:a,top=reverse?a:b;
  V start=base.point,end=top.point,vertical={0,1,0};
  float extra=0;
  if(!top.ground()){
   if(!braceTarget(s,top)||len(top.normal-vertical)>fitTolerance||s.mitre[top.id].any())
    return "Выберите горизонтальную верхнюю грань";
   // Align with one pair of cap edges so the high seat bears on a line.
   V d=top.center-start;
   V u=unit(top.u),v=unit(top.v);
   if(ab(dot(d,v))>len(top.v)&&ab(dot(d,u))<len(top.u)){V swap=u;u=v;v=swap;}
   if(dot(d,u)<0)u=u*(-1.f);
   float half=ab(dot(top.u,u))+ab(dot(top.v,u));
   float width=ab(dot(top.u,v))+ab(dot(top.v,v));
   if(dot(d,u)<=half+fitTolerance)return "Отодвиньте нижнюю точку от опоры";
   if(ab(dot(d,v))>=width-fitTolerance)return "Выберите землю напротив ребра опоры";
   end=top.center-u*half-v*dot(d,v);
   extra=2*half*dot(u,unit(end-start))+.05f/s.dims.unit();
  }
  float run=len(end-start);
  if(run<.01f)return "Раздвиньте точки опоры";
  V along=unit(end-start),up=unit(vertical-along*along.y);
  if(up.y<.001f)return "Слишком крутой пролёт";
  int axis=ink.member.axis(),height=axis==2?3:2;
  Paint p=ink;float prior=component(p.span,axis),length=run+extra;
  p.span+=directionOf(axis)*(length-prior);
  p.orientation=spanRotation(axis,reverse?along*(-1.f):along,up);
  p.shift={};p.mitre={};p.kg*=length/prior;
  if(!p.validSpan()||!(p.kg>=.000001f&&p.kg<=1.e9f))return "Проверьте длину и массу пролёта";
  V center=start+(along*length+up*component(p.span,height))*.5f;
  Cell cell;
  if(!freePosition(s,center,p,cell))return "Пролёт выходит за границы карты";
  if(colliding(s,cell,p)>=0)return "Балка пересекает другую деталь";
  V home=position(cell,s.phase);
  auto box=fitBounds(home,p);
  if(ab(box.center.y-box.half.y-floorPlane)>fitTolerance||
    (!top.ground()&&!spanEdge(s,top.id,home,p,up,unit(cross(along,up)))))
   return "Нет контакта с одной из опор";
  ink=p;target=cell;return nullptr;
 }
