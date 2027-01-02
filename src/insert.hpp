// Part of MapEditor. Work in a plane perpendicular to the extrusion.
// The two *finite* seat polygons constrain the footprint. A world-space
// bounding box of either stock would grow past its edges on a slope.
 struct Footprint {
  V p[12];int n;
  bool clip(V at,V inward){
   if(len(inward)<1.e-7f)return true;
   V tmp[12];int count=0;
   inward=unit(inward);
   for(int i=0;i<n;i++){
    V a=p[i],b=p[(i+1)%n];
    float da=dot(a-at,inward),db=dot(b-at,inward);
    if(ab(da)<1.e-6f)da=0;
    if(ab(db)<1.e-6f)db=0;
    bool crossing=(da<0&&db>0)||(da>0&&db<0);
    if(count+(da>=0)+crossing>12){n=0;return false;}
    if(da>=0)tmp[count++]=a;
    if(crossing)tmp[count++]=a+(b-a)*(da/(da-db));
   }
   n=count;for(int k=0;k<n;k++)p[k]=tmp[k];
   return n>=3;
  }
  // An exact rectangle may contain redundant collinear vertices after
  // clipping. All four corners must be inside every polygon half-plane.
  bool rectangle(V x,V& y,V& center,V& size)const{
   for(int k=0;k<n;k++){
    V edge=p[(k+1)%n]-p[k];
    if(len(edge)<.00001f)continue;
    V z=unit(cross(x,edge));y=unit(cross(z,x));
    float l=1.e9f,r=-l,b=l,t=-l;
    for(int j=0;j<n;j++){
     float u=dot(p[j],y),v=dot(p[j],z);
     l=minv(l,u);r=maxv(r,u);b=minv(b,v);t=maxv(t,v);
    }
    if(r-l<.0099f||t-b<.0099f)continue;
    center=(y*(l+r)+z*(b+t))*.5f;
    size={0,r-l,t-b};
    bool ok=true;
    for(int j=0;j<n;j++){
     V side=cross(x,p[(j+1)%n]-p[j]);
     if(len(side)<1.e-6f)continue;
     side=unit(side);
     float reach=.5f*(ab(dot(y,side))*size.y+ab(dot(z,side))*size.z);
     if(ab(dot(center-p[j],side))+fitTolerance<reach){ok=false;break;}
    }
    if(ok)return true;
   }
   return false;
  }
 };
 static void seatCorners(const Scene& s,PickFace f,V* out){
  Paint p=s.paint(f.id);
  auto box=orientedBoxes(s.home[f.id],p).boxes[f.part];
  auto h=MitreHull::box(p,box);
  h.face(2*(axisIndex(f.axis)-1)+(f.axis>0),out);
  for(int j=0;j<4;j++)out[j]+=box.center;
 }
 BracePlan insertPreview(const Scene& s,PickFace first,PickFace second)const{
  BracePlan plan={};plan.beam=-1;plan.insert=true;plan.fastening=insertJoint;
  auto reject=[&](const char* reason){plan.error=reason;return plan;};
  if(!braceTarget(s,first)||!braceTarget(s,second)||first.id==second.id)
   return reject("Укажите две разные грани или грань и землю");
  // Canonical order keeps the piece, including its material axes, stable.
  bool swap=first.id>second.id;
  PickFace a=swap?second:first,b=swap?first:second;
  V origin=b.center,ca[4],cb[4];
  if(!a.ground())seatCorners(s,a,ca);
  seatCorners(s,b,cb);
  V ridge=cross(a.normal,b.normal);
  V bisector=a.normal-b.normal;
  if(len(bisector)<.0001f)return reject("Грани должны смотреть друг на друга");
  V direct=b.point-a.point;
  if(len(ridge)>.0001f)direct=direct-unit(ridge)*dot(direct,unit(ridge));
  // Try the symmetric cut first. Oblique gaps can require a projection
  // along one seat normal or along the line selected by the player.
  V axes[]={a.ground()?a.normal:bisector,a.normal,b.normal*(-1.f),direct};
  const char* error="Нет общего участка между выбранными гранями";
  int count=a.ground()||len(ridge)<.0001f?1:4;
  for(int trial=0;trial<count;trial++){
   V x=unit(axes[trial]);
   float da=dot(a.normal,x),db=dot(b.normal,x);
   if(da<.1f||db>-.1f)continue;
   auto project=[&](V v){V d=v-origin;return d-x*dot(d,x);};
   Footprint poly={};poly.n=4;
   for(int i=0;i<4;i++)poly.p[i]=project(cb[i]);
   if(!a.ground())for(int i=0;i<4;i++){
    V start=project(ca[i]),end=project(ca[(i+1)%4]);
    if(!poly.clip(start,cross(x,end-start)))break;
   }
   if(poly.n<3)continue;
   // Restrict to the half-plane of positive thickness, including
   // wedges where both ends meet along one common edge.
   V slope=a.normal*(1.f/da)-b.normal*(1.f/db);
   slope=slope-x*dot(slope,x);
   float gap=dot(origin-a.center,a.normal)/da;
   if(len(slope)>1.e-5f&&!poly.clip(slope*(-gap/dot(slope,slope)),slope))continue;
   V y,mid,size;
   if(!poly.rectangle(x,y,mid,size)){
    error="Контур зазора не прямоугольный или слишком узкий";continue;
   }
   V center=origin+mid;
   V start=center+x*(dot(a.center-center,a.normal)/da);
   V end=center+x*(dot(b.center-center,b.normal)/db);
   size.x=dot(end-start,x);
   if(size.x<.0099f){error="Зазор слишком мал или грани отвёрнуты";continue;}
   Paint p=brush;p.form=CUBOID;p.member={BEAM};p.member.align(1);
   p.span=size;p.part=0;p.shift={};p.diameter=0;
   p.orientation=spanRotation(1,x,y);
   p.mitre={endSlope(p.rotation(),1,a.normal),endSlope(p.rotation(),1,b.normal)};
   float rho=s.recipes.has(p.recipe)?s.recipes.get(p.recipe).rho:densities[p.surface.kind];
   a.point=start;b.point=end;
   plan.from=swap?b:a;plan.to=swap?a:b;plan.ink=p;
   error=checkBrace(s,plan,(start+end)*.5f,rho);
   if(!error)return plan;
  }
  return reject(error);
 }
