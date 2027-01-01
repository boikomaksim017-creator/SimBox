// Part of LoadPath. Unlike a horizontal seat, an inclined seat can be
// anywhere between the minimum and maximum Y of either member. Clip each
// pair of actual solids. All coordinates here come from the current pose.
struct Stock {
 V axis[3];
 ProfileBox part[4];
 int count;
 Q rotation;
 Mitre mitre;
 int along;
 static constexpr float parallel=1.e-6f;
 void build(Profile g,Pose p,const Paint& paint){
  count=g.count;rotation=p.q;mitre=paint.mitre;
  along=mitre.any()?paint.member.axis():0;
  if(along)g.boxes[0].center=paint.centroid()*(-1.f);
  for(int d=0;d<3;d++)axis[d]=rotate(p.q,directionOf(d+1));
  for(int k=0;k<count;k++)part[k]={p.p+rotate(p.q,g.boxes[k].center),g.boxes[k].half};
 }
 MitreHull hull(int k)const{
  Paint p={};p.form=CUBOID;p.span=part[k].half*2;p.orientation=rotation;
  if(along){p.member.kind=BEAM;p.member.align(along);p.mitre=mitre;}
  return MitreHull::box(p,part[k]);
 }
 // Support feature in the given unit direction. Zero free axes gives a
 // point, one an edge, two a face. Do not invent a seat at an isolated tip.
 int extreme(ProfileBox b,V dir,V& center,V* sides)const{
  center=b.center;int n=0;
  for(int k=0;k<3;k++){
   float w=dot(dir,axis[k]);
   V side=axis[k]*component(b.half,k+1);
   if(ab(w)<=parallel)sides[n++]=side;
   else center+=w>0?side:side*(-1);
  }
  return n;
 }
 static bool line(FacePatch& t,V a,V b){
  if(len(b-a)<=fitTolerance)return false;
  t.count=2;t.area=0;t.p[0]=a;t.p[1]=b;t.center=(a+b)*.5f;return true;
 }
 // Extreme feature of a clipped beam in direction d: face index, -1
 // for a finite bearing edge or -2 for a tip with no usable width.
 static int feature(const MitreHull& h,V d,V& p,V& q){
  for(int i=0;i<6;i++)if(len(h.normal[i]-d)<2*parallel){
   p=h.vertex[h.first(i)];return i;
  }
  int k=0;
  for(int i=1;i<8;i++)if(dot(h.vertex[i]-h.vertex[k],d)>0)k=i;
  p=h.vertex[k];
  for(int mask=1;mask<=4;mask*=2){
   q=h.vertex[k^mask];
   if(ab(dot(q-p,d))<=parallel*len(q-p))return -1;
  }
  return -2;
 }
 // Test the actual supporting plane, including an oblique end or a
 // trapezoidal side. Preserve the unloaded edge and gap semantics below.
 static bool cutContact(const MitreHull& a,const MitreHull& b,bool top,FacePatch& t,float* drop,float* slope2){
  for(int i=0;i<6;i++){
   V n=a.normal[i];
   if(ab(n.y)<=parallel||(n.y>0)!=top)continue;
   V p,q;
   int face=feature(b,n*(-1.f),p,q);
   if(face==-2)continue;
   float gap=dot((b.center-a.center)+(p-a.vertex[a.first(i)]),n);
   float travel=gap>.001f?gap/ab(n.y):0.f;
   if(gap<-.001f||(travel&&(!drop||travel>*drop)))continue;
   // Work relative to the tested face. Diagnostics lower the load
   // vertically, whereas sub-millimetre gaps project along the normal.
   V delta=travel?V{0,top?-travel:travel,0}:n*(-gap);
   V shift=top?V{}:V{0,-travel,0};
   V corners[4];a.face(i,corners);
   if(face>=0){
    MitreHull moved=b;moved.center+=delta;
    V u=unit(corners[1]-corners[0]),v=unit(cross(n,u)),origin;
    if(!mitrePatch(a,i,moved,face,origin,u,v,t))continue;
    origin+=shift;t.center+=origin;for(int k=0;k<t.count;k++)t.p[k]+=origin;
   }else{
    V d=q-p;p+=b.center-a.center+delta;
    float lo=0,hi=1;
    for(int k=0;k<4;k++){
     V x=corners[k],axis=unit(cross(n,corners[(k+1)%4]-x));
     float s=dot(p-x,axis),v=dot(d,axis);
     if(ab(v)<1.e-7f){if(s< -fitTolerance)hi=-1;continue;}
     if(v>0)lo=maxv(lo,-s/v);else hi=minv(hi,-s/v);
    }
    p+=a.center+shift;
    if(lo>=hi||!line(t,p+d*lo,p+d*hi))continue;
   }
   if(drop)*drop=travel;
   if(slope2)*slope2=maxv(*slope2,(n.x*n.x+n.z*n.z)/(n.y*n.y));
   return true;
  }
  return false;
 }
 // Clip an edge to a face rectangle. A line has zero area. Its length
 // controls relative weighting only, never the stress or the patch area.
 static bool clipLine(FacePatch& t,V x,V y,float hx,float hy,V c,V d){
  float lo=-1,hi=1;
  for(int k=0;k<2;k++){
   V axis=k?y:x;
   float h=k?hy:hx,p=dot(axis,c),v=dot(axis,d);
   if(ab(v)<1.e-7f){
    if(ab(p)>h+fitTolerance)return false;
   }else{
    float a=(-h-p)/v,b=(h-p)/v;
    lo=maxv(lo,minv(a,b));hi=minv(hi,maxv(a,b));
   }
  }
  return lo<hi&&line(t,c+d*lo,c+d*hi);
 }
 // Test downward faces of the load, then upward faces of the support.
 // For each face use the other box's extreme feature facing the plane.
 // A diagnostic query may also translate the load vertically to locate
 // a gap, without applying that hypothetical shift to the force solve.
 bool contact(ProfileBox a,const Stock& other,ProfileBox b,bool top,FacePatch& t,float* drop,float* slope2)const{
  for(int k=0;k<3;k++){
   V normal=axis[k];
   if(ab(normal.y)<=parallel)continue; // a vertical face needs a weld
   if((normal.y>0)!=top)normal=normal*(-1);
   V origin=a.center+normal*component(a.half,k+1);
   V nearest,side[3];
   int feature=other.extreme(b,normal*(-1),nearest,side);
   if(!feature)continue;
   V delta=nearest-origin;
   float gap=dot(delta,normal);
   if(gap<-.001f)continue;
   float travel=gap/ab(normal.y);
   if(gap>.001f){
    if(!drop||travel>*drop)continue;
    if(top)delta.y-=travel;
    else{origin.y-=travel;delta.y+=travel;}
   }
   V x=axis[(k+1)%3],y=axis[(k+2)%3];
   float hx=component(a.half,(k+1)%3+1),hy=component(a.half,(k+2)%3+1);
   if(feature==2){
    if(!t.clip(x,y,hx,hy,delta,side[0],side[1]))continue;
   }else if(!clipLine(t,x,y,hx,hy,delta,side[0]))continue;
   if(drop)*drop=gap>.001f?travel:0;
   if(slope2)*slope2=maxv(*slope2,(normal.x*normal.x+normal.z*normal.z)/(normal.y*normal.y));
   t.center+=origin;for(int n=0;n<t.count;n++)t.p[n]+=origin;
   return true;
  }
  return false;
 }
 template<class Visit> void floor(float bottom,Visit visit)const{
  if(along){
   auto h=hull(0);V p,q;FacePatch t={};
   int face=feature(h,{0,-1,0},p,q);
   if(face>=0){
    h.face(face,t.p);t.count=4;
    if(!t.finish({1,0,0},{0,0,1}))return;
    V origin={h.center.x,bottom,h.center.z};
    t.center+=origin;for(int k=0;k<t.count;k++)t.p[k]+=origin;
    visit(t);
   }else if(face==-1&&line(t,h.center+p,h.center+q))visit(t);
   return;
  }
  for(int k=0;k<count;k++){
   V p,d[3];FacePatch t;
   if(extreme(part[k],{0,-1,0},p,d)==1&&p.y<=bottom+fitTolerance&&line(t,p-d[0],p+d[0]))visit(t);
  }
 }
 template<class Visit> void patches(const Stock& b,Visit visit,float* drop=nullptr,float* slope2=nullptr)const{
  for(int k=0;k<count;k++)for(int f=0;f<b.count;f++){
   FacePatch t;
   if(along||b.along){
    auto x=hull(k),y=b.hull(f);
    if(cutContact(x,y,false,t,drop,slope2)||cutContact(y,x,true,t,drop,slope2))visit(t);
    continue;
   }
   if(contact(part[k],b,b.part[f],false,t,drop,slope2)||
      b.contact(b.part[f],*this,part[k],true,t,drop,slope2))visit(t);
  }
 }
};
