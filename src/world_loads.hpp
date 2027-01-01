#pragma once
#include "base.hpp"

// Vertical, compression-only statics of bearing faces and inclined seats.
// Coordinates use solver lengths. Forces are in N, irrespective of map scale.
struct LoadPath {
 struct Reading {
  double own,incoming,sent,ground,mx,mz;
  int begin,end,supports;
  bool eligible,connected,balanced,jointSupport;
 };
 struct Link {
  int below;
  float x,z,area;
  double force;
  float jointY,weight; // contact elevation and force-distribution weight
 };
 Reading item[MAX_N];
 static constexpr int limit=8*MAX_N;
 Link links[limit];
 int count,unbalanced,excluded;
 double weight,ground;
 bool overflow;
 static bool available(const Scene& scene){
  if(scene.jointCount)return true;
  for(int i=0;i<scene.n;i++)if(scene.form[i]==CUBOID||scene.shifted(i))return true;
  return false;
 }

 // Split a profile into its actual end/bearing surfaces. Internal web ends
 // must not turn a tube opening or the space between flanges into a support.
 struct Rect {
  float x0,x1,z0,z1;
  Rect overlap(Rect b)const{
   return {maxv(x0,b.x0),minv(x1,b.x1),maxv(z0,b.z0),minv(z1,b.z1)};
  }
  float area()const{return x1>x0&&z1>z0?(x1-x0)*(z1-z0):0;}
  float hx()const{return .5f*(x1-x0);}
  float hz()const{return .5f*(z1-z0);}
 };
#include "world_inclined.hpp"
 struct Shape {
  Rect bounds,face[4];float bottom,top;
  int base,cap;
  bool gridCube,point,inclined,floorEdge,floorFace;
  Stock stock;
  // Faces are rectangles in a horizontal basis. Only the spatial index
  // uses world-aligned bounds, never the contact area or lever arm.
  V x,z;
  V local(V p)const{return {dot(x,p),p.y,dot(z,p)};}
  V center(Rect r)const{return x*(.5f*(r.x0+r.x1))+z*(.5f*(r.z0+r.z1));}
  void worldBounds(){
   if(x.x==1&&x.z==0)return;
   V mid=center(bounds);
   float dx=ab(x.x)*bounds.hx()+ab(z.x)*bounds.hz();
   float dz=ab(x.z)*bounds.hx()+ab(z.z)*bounds.hz();
   bounds={mid.x-dx,mid.x+dx,mid.z-dz,mid.z+dz};
  }
  void patch(Rect r,FacePatch& t)const{
   t.center=center(r);t.count=4;t.area=r.area();
   for(int k=0;k<4;k++)t.p[k]=x*(k&1?r.x1:r.x0)+z*(k&2?r.z1:r.z0);
  }
  bool floor()const{return (!inclined||floorEdge)&&bottom>=-.001f&&bottom<=.005f;}
 };
 Shape shapes[MAX_N];
 static V cardinal(V a){
  // Ignore sub-milliradian solver noise, not visibly tilted members.
  if(ab(a.x)>.999999f)return {a.x<0?-1.f:1.f,0,0};
  if(ab(a.y)>.999999f)return {0,a.y<0?-1.f:1.f,0};
  if(ab(a.z)>.999999f)return {0,0,a.z<0?-1.f:1.f};
  return {};
 }
 static V absolute(V a){return {ab(a.x),ab(a.y),ab(a.z)};}
 static bool shape(Shape& out,const Scene& s,int i,Pose p){
  out.inclined=out.floorEdge=out.floorFace=false;out.stock.count=0;
  out.gridCube=false;out.point=s.form[i]==SPHERE;out.x={1,0,0};out.z={0,0,1};
  if(out.point){
   // A sphere transmits weight through its bottom pole, independent of
   // rotation. A small symmetric patch gives the force solver nonzero area.
   constexpr float h=.0001f;
   out.face[0]=out.bounds={p.p.x-h,p.p.x+h,p.p.z-h,p.p.z+h};
   out.base=1;out.cap=0;
   out.bottom=p.p.y-.5f*s.side(i);out.top=p.p.y+.5f*s.side(i);
   return true;
  }
  V offset=p.p-s.home[i];
  V u=rotate(p.q,{1,0,0}),v=rotate(p.q,{0,1,0}),w=rotate(p.q,{0,0,1});
  Paint paint=s.paint(i);Profile g=paint.profile();
  if(!g.count){g.count=1;g.boxes[0]={{},s.halfSize(i)};}
  if(s.form[i]==BLOCK||s.form[i]==CUBOID){
   out.stock.build(g,p,paint);
   auto vertical=[](V d){return d.x*d.x+d.z*d.z<=1.e-12f;};
   if(out.stock.along||(!vertical(u)&&!vertical(v)&&!vertical(w))){
    out.inclined=true;out.cap=out.base=0;
    out.bottom=1.e30f;out.top=-1.e30f;
    for(int k=0;k<g.count;k++){
     const auto& b=out.stock.part[k];V h=fitExtents(p.q,b.half);
     V lo=b.center-h,hi=b.center+h;
     if(out.stock.along){
      auto bounds=out.stock.hull(k).bounds();
      lo=bounds.center-bounds.half;hi=bounds.center+bounds.half;
     }
     out.bottom=minv(out.bottom,lo.y);out.top=maxv(out.top,hi.y);
     auto& r=out.bounds;
     if(!k)r={lo.x,hi.x,lo.z,hi.z};
     else r={minv(r.x0,lo.x),maxv(r.x1,hi.x),minv(r.z0,lo.z),maxv(r.z1,hi.z)};
    }
    out.stock.floor(out.bottom,[&](const FacePatch& t){out.floorEdge=true;out.floorFace|=t.area>0;});
    return true;
   }
  }
  V a=cardinal(u),b=cardinal(v),c=cardinal(w);
  if(dot(a,a)*dot(b,b)*dot(c,c)==0){
   // A yaw preserves horizontal bearings.
   if(!a.y&&!b.y&&!c.y)return false;
   V along=a.y?v:u;
   out.x=unit({along.x,0,along.z});out.z={-out.x.z,0,out.x.x};
   a=cardinal(out.local(u));b=cardinal(out.local(v));c=cardinal(out.local(w));
   if(dot(a,a)*dot(b,b)*dot(c,c)==0)return false;
   p.p=out.local(p.p);
  }
  if(prismForm(s.form[i])){
   // PRISM and PRISM_X both have a square base. Their centroid is a
   // third of the way up. The top ridge is not a bearing surface.
   if(b.y!=1)return false;
   float h=.5f*s.side(i);
   out.face[0]=out.bounds={p.p.x-h,p.p.x+h,p.p.z-h,p.p.z+h};
   out.base=1;out.cap=0;
   out.bottom=p.p.y-s.side(i)/3;out.top=p.p.y+2*s.side(i)/3;out.worldBounds();
   return true;
  }
  if(s.form[i]!=BLOCK&&s.form[i]!=CUBOID)return false;
  // Interior pieces use the exact same cube collider and their own mass.
  // Reserve the legacy mortar clearance for stationary lattice cubes.
  out.gridCube=s.form[i]==BLOCK&&!s.shifted(i)&&dot(offset,offset)<1.e-10f;
  float low[4],high[4];
  out.bottom=1.e30f;out.top=-1.e30f;out.cap=out.base=0;
  for(int k=0;k<g.count;k++){
   V r=g.boxes[k].center,h=g.boxes[k].half;
   V mid=p.p+a*r.x+b*r.y+c*r.z;
   h=absolute(a)*h.x+absolute(b)*h.y+absolute(c)*h.z;
   low[k]=mid.y-h.y;high[k]=mid.y+h.y;
   out.bottom=minv(out.bottom,low[k]);out.top=maxv(out.top,high[k]);
   Rect t={mid.x-h.x,mid.x+h.x,mid.z-h.z,mid.z+h.z};
   out.face[k]=t;Rect& d=out.bounds;
   if(!k)d=t;else d={minv(d.x0,t.x0),maxv(d.x1,t.x1),minv(d.z0,t.z0),maxv(d.z1,t.z1)};
  }
  for(int k=0;k<g.count;k++){
   if(low[k]-out.bottom<.00002f)out.base|=1<<k;
   if(out.top-high[k]<.00002f)out.cap|=1<<k;
  }
  out.worldBounds();
  return true;
 }
 template<class Visit> void patches(int i,int j,Visit fn)const{
  const auto& a=shapes[i];
  if(a.inclined||(j>=0&&shapes[j].inclined)){
   if(j<0)a.stock.floor(a.bottom,fn);
   else a.stock.patches(shapes[j].stock,fn);
   return;
  }
  for(int k=0;k<4;k++)if(a.base&(1<<k)){
   FacePatch t;Rect u=a.face[k];
   if(j<0){a.patch(u,t);fn(t);continue;}
   const auto& b=shapes[j];
   for(int f=0;f<4;f++)if(b.cap&(1<<f)){
    Rect v=b.face[f];
    if(a.point){
     V p=b.local(a.center(u));
     if(p.x>v.x0&&p.x<v.x1&&p.z>v.z0&&p.z<v.z1){a.patch(u,t);fn(t);}
    }else if(a.x.x==b.x.x&&a.x.z==b.x.z){
     // Adjacent faces can overlap by a few float ulps at grid boundaries.
     Rect r=u.overlap(v);
     if(r.x1-r.x0>fitTolerance&&r.z1-r.z0>fitTolerance){a.patch(r,t);fn(t);}
    }else{
     V origin=a.center(u);
     if(!t.clip(a.x,a.z,u.hx(),u.hz(),b.center(v)-origin,b.x*v.hx(),b.z*v.hz()))continue;
     t.center+=origin;for(int q=0;q<t.count;q++)t.p[q]+=origin;
     fn(t);
    }
   }
  }
 }

 // Spatial index of top faces, and an ascending order by height. Bucket
 // collisions are filtered by the exact contact tests and a per-body stamp.
 struct Entry {int id,next;};
 static constexpr int buckets=65536;
 Entry entries[limit];
 int head[buckets],seen[MAX_N],order[MAX_N],used;
 static int key(int x,int y,int z){return int((u32(x)*73856093u^u32(y)*19349663u^u32(z)*83492791u)&(buckets-1));}
 template<class Visit> static void bins(Rect r,Visit fn){
  for(int x=fl(r.x0/2.4f);x<=fl(r.x1/2.4f);x++)
   for(int z=fl(r.z0/2.4f);z<=fl(r.z1/2.4f);z++)fn(x,z);
 }
 void sift(int root,int n){
  int value=order[root];
  for(int child=root*2+1;child<n;child=root*2+1){
   if(child+1<n&&shapes[order[child]].bottom<shapes[order[child+1]].bottom)child++;
   if(shapes[order[child]].bottom<=shapes[value].bottom)break;
   order[root]=order[child];root=child;
  }
  order[root]=value;
 }
 static float patchWeight(const FacePatch& t){
  // Use one tolerance-width strip to weight line contacts. Keep zero
  // geometric area for a line, including in the public reading.
  return t.count==2?len(t.p[1]-t.p[0])*.001f:t.area;
 }
 void addContact(int i,int j){
  double area=0,x=0,y=0,z=0,weight=0;
  patches(i,j,[&](const FacePatch& r){
   double w=patchWeight(r);area+=r.area;weight+=w;
   x+=w*r.center.x;y+=w*r.center.y;z+=w*r.center.z;
  });
  if(weight<=0)return;
  if(count==limit){overflow=true;return;}
  float height=shapes[i].inclined||shapes[j].inclined?float(y/weight):shapes[i].bottom;
  links[count++]={j,float(x/weight),float(z/weight),float(area),0,height,float(weight)};
  item[i].connected=true;
 }
 static bool horizontalSeat(const Shape& a,const Shape& b){
  float gap=a.bottom-b.top;
  return ab(gap)<=.001f||(a.gridCube&&b.gridCube&&ab(gap-(pitch-blockSide))<.00001f&&
      ab(a.bounds.x0-b.bounds.x0)<.00001f&&ab(a.bounds.z0-b.bounds.z0)<.00001f);
 }
 void index(int i){
  Shape& a=shapes[i];Reading& r=item[i];
  r.begin=count;
  if(a.floor())r.connected=true;
  bins(a.bounds,[&](int x,int z){
   constexpr float clearance=pitch-blockSide;
   float lowest=a.bottom-.001f-(a.gridCube?clearance:0);
   for(int y=fl(lowest*10);y<=fl((a.bottom+.001f)*10);y++)
    for(int k=head[key(x,y,z)];k!=-1;k=entries[k].next){
     int j=entries[k].id;if(j==i||seen[j]==i)continue;
     seen[j]=i;
     if(a.floor()||!item[j].connected)continue;
     if(horizontalSeat(a,shapes[j]))addContact(i,j);
    }
   if(!a.cap)return;
   if(used==limit){overflow=true;return;}
   int& h=head[key(x,fl(a.top*10),z)];entries[used]={i,h};h=used++;
  });
  r.end=count;
 }

 // First solve at the centroids of the bearing patches. With two piers
 // this is the lever rule. With redundant supports minimize sum(F²/area)
 // subject to force and both horizontal moment balances. Release supports
 // in tension. If needed, allow the resultant to move across each face.
 struct PointLoad {float x,z,area;int link;double fraction;float y;};
 static constexpr int pointLimit=4*MAX_N;
 PointLoad points[pointLimit];

 // Releasing several tensile reactions at once can discard a necessary
 // support. Recover a feasible triangle in linear time using all points.
 // Take the load centre as the origin and a far point A as the +u axis.
 // A segment between opposite sides of this axis crosses it at u <= 0
 // iff its two u/|v| ratios sum to <= 0. Only the minimum on each side
 // is needed. The segment and A then bracket the load centre.
 bool feasible(int n,double x,double z){
  int a=0;
  double dx=0,dz=0,d2=0;
  for(int k=0;k<n;k++){
   auto& p=points[k];p.fraction=0;
   double px=p.x-x,pz=p.z-z,r=px*px+pz*pz;
   if(r>d2){a=k;dx=px;dz=pz;d2=r;}
  }
  if(d2<=1.e-20){points[a].fraction=1;return true;}
  int side[2]={-1,-1};
  double u[2]={},v[2]={};
  for(int k=0;k<n;k++){
   double px=points[k].x-x,pz=points[k].z-z;
   double along=dx*px+dz*pz,crossing=dx*pz-dz*px;
   if(crossing*crossing<=1.e-20*d2){
    if(along>0)continue;
    points[k].fraction=d2/(d2-along);
    points[a].fraction=1-points[k].fraction;
    return true;
   }
   int j=crossing<0;
   double distance=j?-crossing:crossing;
   if(side[j]<0||along*v[j]<u[j]*distance){
    side[j]=k;u[j]=along;v[j]=distance;
   }
  }
  if(side[0]<0||side[1]<0)return false;
  double width=v[0]+v[1],hit=(u[0]*v[1]+u[1]*v[0])/width;
  if(hit>0&&hit*hit>1.e-20*d2)return false;
  double fraction=d2/(d2-minv(0.,hit));
  points[a].fraction=1-fraction;
  points[side[0]].fraction=fraction*v[1]/width;
  points[side[1]].fraction=fraction*v[0]/width;
  return true;
 }
 bool distribute(int n,double x,double z){
  if(n<=0)return false;
  for(int pass=0;pass<32;pass++){
   double sum=0,cx=0,cz=0;
   for(int k=0;k<n;k++){
    const auto& p=points[k];sum+=p.area;cx+=double(p.area)*p.x;cz+=double(p.area)*p.z;
   }
   if(sum<=0)break;
   cx/=sum;cz/=sum;
   double xx=0,xz=0,zz=0;
   for(int k=0;k<n;k++){
    const auto& p=points[k];double a=p.x-cx,b=p.z-cz;
    xx+=p.area*a*a;xz+=p.area*a*b;zz+=p.area*b*b;
   }
   double det=xx*zz-xz*xz,trace=xx+zz,dx=x-cx,dz=z-cz,u=0,v=0;
   if(det>trace*trace*1.e-12){
    u=(zz*dx-xz*dz)/det;v=(xx*dz-xz*dx)/det;
   }else if(trace>1.e-18*sum){
    // Collinear reactions have only one independent moment equation.
    u=dx/trace;v=dz/trace;
   }
   bool released=false;
   double rx=0,rz=0,total=0;
   for(int k=0;k<n;k++){
    auto& p=points[k];
    double f=p.area*(1/sum+u*(p.x-cx)+v*(p.z-cz));
    if(f< -1.e-10){p.area=0;released=true;}
    p.fraction=maxv(0.,f);total+=p.fraction;
    rx+=p.fraction*(p.x-x);rz+=p.fraction*(p.z-z);
   }
   if(released)continue;
   if(!(total>.999999&&total<1.000001&&rx*rx+rz*rz<1.e-10))break;
   for(int k=0;k<n;k++)points[k].fraction/=total;
   return true;
  }
  return feasible(n,x,z);
 }
 void transfer(int i,const Pose* poses){
  auto& r=item[i];
  double force=r.own+r.incoming;
  if(force==0){r.balanced=true;return;}
  if(!r.connected)return;
  double x=(r.own*poses[i].p.x+r.mx)/force,z=(r.own*poses[i].p.z+r.mz)/force;
  int n=0;
  bool onFloor=shapes[i].floor(),ramp=onFloor&&shapes[i].inclined;
  if(ramp)patches(i,-1,[&](const FacePatch& t){
   points[n++]={t.center.x,t.center.z,patchWeight(t),-1,0,t.center.y};
  });
  for(int k=r.begin;k<r.end;k++){
   if(n==pointLimit){overflow=true;return;}
   const auto& e=links[k];points[n++]={e.x,e.z,e.weight,k,0,e.jointY};
  }
  if(!n||!distribute(n,x,z)){
   n=0;
   auto face=[&](int k,const FacePatch& t){
    if(n>pointLimit-t.count){overflow=true;return;}
    bool inclined=shapes[i].inclined||(k>=0&&shapes[links[k].below].inclined);
    float weight=patchWeight(t)/t.count;
    for(int j=0;j<t.count;j++)points[n++]={t.p[j].x,t.p[j].z,weight,k,0,inclined?t.p[j].y:shapes[i].bottom};
   };
   if(onFloor)patches(i,-1,[&](const FacePatch& t){face(-1,t);});
   if(!onFloor||ramp)for(int k=r.begin;k<r.end;k++)patches(i,links[k].below,[&](const FacePatch& t){face(k,t);});
   if(overflow||!distribute(n,x,z))return;
  }
  r.balanced=true;
  if(onFloor&&!ramp){r.ground=force;ground+=force;return;}
  for(int k=r.begin;k<r.end;k++){links[k].x=0;links[k].z=0;links[k].jointY=0;}
  for(int k=0;k<n;k++){
   const auto& point=points[k];
   double f=point.fraction*force;
   if(!f)continue;
   if(point.link<0){r.ground+=f;ground+=f;continue;}
   auto& e=links[point.link];r.sent+=f;e.jointY+=float(f*point.y);
   auto& b=item[e.below];b.incoming+=f;b.mx+=f*point.x;b.mz+=f*point.z;
   // Show one arrow per receiving part, even for four separate tube walls.
   e.force+=f;e.x+=float(f*point.x);e.z+=float(f*point.z);
  }
  for(int k=r.begin;k<r.end;k++)if(links[k].force>0){
   auto& e=links[k];e.x=float(e.x/e.force);e.z=float(e.z/e.force);e.jointY=float(e.jointY/e.force);r.supports++;
  }
 }
#include "world_inclined_graph.hpp"
 void solve(const Scene& s,const Pose* poses,float gravity){
  hasIncline=false;
  weight=ground=0;count=used=excluded=unbalanced=0;overflow=false;
  memset(head,255,sizeof(head));memset(seen,255,s.n*sizeof(int));
  int n=0;
  for(int i=0;i<s.n;i++){
   auto& r=item[i];r={};
   if(!shape(shapes[i],s,i,poses[i])){excluded++;continue;}
   hasIncline|=shapes[i].inclined;
   r.eligible=true;r.own=double(s.kg[i])*gravity;weight+=r.own;order[n++]=i;
  }
  for(int k=n/2;k>0;k--)sift(k-1,n);
  for(int k=n-1;k>0;k--){int t=order[k];order[k]=order[0];order[0]=t;sift(0,k);}
  contacts(n,false);
  for(int k=n-1;k>=0&&!overflow;k--)transfer(order[k],poses);
  for(int k=0;k<n;k++){
   Reading& r=item[order[k]];
   for(int j=r.begin;j<r.end;j++)
    if(links[j].force>0&&!item[links[j].below].balanced)r.balanced=false;
   if(!r.balanced)unbalanced++;
  }
 }
#include "world_attached_loads.hpp"
};

// Start a balanced frame under its own weight without making its members
// pinned or welded. Any movement releases that contact component to the
// ordinary impulse solver. Re-evaluating the guard from restored particles
// keeps checkpoint playback deterministic without persisting scratch arrays.
struct FrameRest {
 int group[MAX_N];
 bool frame[MAX_N],invalid[MAX_N],moving[MAX_N],enabled;
 V origin[MAX_N],initialX[MAX_N],initialY[MAX_N];
 float force[MAX_N],residual[MAX_N];
 int root(int i){
  while(group[i]!=i){group[i]=group[group[i]];i=group[i];}
  return i;
 }
 void prepare(LoadPath& loads,const Scene& s,const Options& opt,const Pose* pose,const float* degree){
  enabled=false;
  if(opt.nodes||opt.gravity<=0||!LoadPath::available(s))return;
  loads.solve(s,pose,opt.gravity*opt.unitScale);
  if(loads.overflow)return;
  for(int i=0;i<s.n;i++){
   group[i]=i;frame[i]=invalid[i]=moving[i]=false;origin[i]=pose[i].p;
   initialX[i]=rotate(pose[i].q,{1,0,0});initialY[i]=rotate(pose[i].q,{0,1,0});
  }
  for(int i=0;i<s.n;i++){
   const auto& r=loads.item[i];
   for(int k=r.begin;k<r.end;k++)group[root(i)]=root(loads.links[k].below);
  }
  // Plain cuboids can also be welded without an explicit profile.
  // Leave unrelated loose cuboids on their original contact solver.
  if(s.jointCount<=MAX_CONNECTIONS)for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];
   if(c.a>=0&&c.a<s.n&&c.b>=0&&c.b<s.n)frame[root(c.a)]=frame[root(c.b)]=true;
  }
  for(int i=0;i<s.n;i++){
   const auto& r=loads.item[i];int g=group[i]=root(i);
   frame[g]|=s.member[i].kind!=0;
   // Bonded masonry has its own preload solver.
   invalid[g]|=!r.balanced||!r.eligible||degree[i]>0;
   // A vertical reaction requires shear/normal = tan(slope). Use the
   // contact solver's pair friction. All loaded seats must fit their
   // friction cones, and a lone knife edge cannot prevent tipping.
   const auto& a=loads.shapes[i];
   if(a.inclined&&!a.floorFace&&r.ground>0&&!r.supports)invalid[g]=true;
   for(int k=r.begin;k<r.end&&!invalid[g];k++){
    const auto& e=loads.links[k];
    const auto& b=loads.shapes[e.below];
    if(!e.force||(!a.inclined&&!b.inclined))continue;
    float slope2=0,mu=opt.friction*((s.surface[i].friction+s.surface[e.below].friction)/1.16f);
    a.stock.patches(b.stock,[](const FacePatch&){},nullptr,&slope2);
    invalid[g]=slope2>mu*mu||(!e.area&&r.supports==1&&!r.ground);
   }
   double support=r.ground+r.sent;
   force[i]=float(support/opt.unitScale);
   double net=(r.own+r.incoming-support)/(s.kg[i]*double(opt.unitScale));
   residual[i]=ab(float(net))<.000001f?0.f:float(net);
  }
  for(int i=0;i<s.n;i++){
   frame[i]=frame[i]&&!invalid[i];enabled|=frame[i];
  }
 }
 bool active(int i)const{return enabled&&frame[group[i]]&&!moving[group[i]];}
 template<class Body> void update(const Body* body,int n){
  if(!enabled)return;
  memset(moving,0,n*sizeof(bool));
  for(int i=0;i<n;i++)if(frame[group[i]]){
   const auto& a=body[i];V d=V{a.x,a.y,a.z}-origin[i];
   if(dot(d,d)>1.e-10f||a.vx||a.vy||a.vz||a.omega.x||a.omega.y||a.omega.z||
      dot(initialX[i],{a.axis[0].x,a.axis[0].y,a.axis[0].z})<.999999f||
      dot(initialY[i],{a.axis[1].x,a.axis[1].y,a.axis[1].z})<.999999f)moving[group[i]]=true;
  }
 }
};
