// Part of LoadPath. Unlike a horizontal seat, an inclined seat can be
// anywhere between the minimum and maximum Y of either member. Clip each
// pair of actual solids. All coordinates here come from the current pose.
struct Stock {
 V axis[3];
 ProfileBox part[4];
 int count;
 static constexpr float parallel=1.e-6f;
 void build(Profile g,Pose p){
  count=g.count;
  for(int d=0;d<3;d++)axis[d]=rotate(p.q,directionOf(d+1));
  for(int k=0;k<count;k++)part[k]={p.p+rotate(p.q,g.boxes[k].center),g.boxes[k].half};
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
  for(int k=0;k<count;k++){
   V p,d[3];FacePatch t;
   if(extreme(part[k],{0,-1,0},p,d)==1&&p.y<=bottom+fitTolerance&&line(t,p-d[0],p+d[0]))visit(t);
  }
 }
 template<class Visit> void patches(const Stock& b,Visit visit,float* drop=nullptr,float* slope2=nullptr)const{
  for(int k=0;k<count;k++)for(int f=0;f<b.count;f++){
   FacePatch t;
   if(contact(part[k],b,b.part[f],false,t,drop,slope2)||
      b.contact(b.part[f],*this,part[k],true,t,drop,slope2))visit(t);
  }
 }
};
