#pragma once
#include "world_projectile.hpp"

// Bake-only mesh. Keep one body at each map ID and append the other
// pieces. The editor still owns one solid and one mass per member.
struct MemberMesh {
 int originalN,originalJoints,firstJoint;
 // The solver and replay share the very same material attachment point.
 // Keeping coordinates here avoids rounding a second time to whole %.
 V anchors[MAX_CONNECTIONS],otherEnd[MAX_CONNECTIONS];
 Connection draft[MAX_CONNECTIONS];
 bool site(const Scene& s,int k,JointSite& out)const{
  if(k<0||k>=firstJoint)return false;
  if(tetherJoint(s.joints[k].kind)){
   V a=anchors[k],b=otherEnd[k];
   out={(a+b)*.5f,{},{},unit(b-a),0};return true;
  }
  if(!jointSite(s,s.joints[k],out))return false;
  out.point=anchors[k];return true;
 }
 int source[MAX_N],axis[MAX_CONNECTIONS]; // 0 for manual joints, 1..3 for internal cuts
 int firstExtra[MAX_N];

 struct Cut {
  int u,v,nx,ny; // positive local axes. v=0 for a one-dimensional member.
  int count()const{return nx*ny;}
  int links()const{return (nx-1)*ny+(ny-1)*nx;}
  static int pieces(float length,bool slab){
   // Resolve the span in lattice units. Rescaling the whole map does
   // not change the mesh. Keep even a very short child a valid solid.
   int target=slab?clamp(-fl(-length/.75f+.00001f),2,6):clamp(cellsFor(length),3,10);
   while(target>1&&length/target<.0099f)--target;
   return target;
  }
  static Cut of(Paint p,int refine=0){
   if(refine==255||p.form!=CUBOID||!p.member.kind)return {0,0,1,1};
   if(p.member.kind==SLAB){
    int u=axisIndex(p.member.u),v=axisIndex(p.member.v);
    auto count=[&](int a){
     float length=component(p.span,a);int n=pieces(length,true);
     int factor=1+refine;
     while(factor>1&&length/n<.01f*factor)--factor;
     return factor*n;
    };
    return {u,v,count(u),count(v)};
   }
   int u=p.member.axis();
   float length=component(p.span,u);int n=pieces(length,false);
   while(refine&&length/n<.01f*(1+refine))--refine;
   n*=1+refine;
   if(p.mitre.any()){
    // Only the two terminal sections carry a bevel. Keep internal cuts
    // normal to the axis, reducing resolution if a plane would cross one.
    float overhang=maxv(Mitre::extent(p.mitre.lo,p.span),Mitre::extent(p.mitre.hi,p.span));
    while(n>1&&length/n-overhang<.0099f)--n;
   }
   return {u,0,n,1};
  }
 };

 // All pieces of one member have identical cross-sections and equal
 // volume. Anchor them by their exact centre of mass, not rounded cells.
 struct Tiles {
  Cut cut;
  Paint paint;
  V start,du,dv;
  Tiles(const Scene& s,int i,int fine=0):cut(Cut::of(s.paint(i),fine)),paint(s.paint(i)),start(s.home[i]),du{},dv{}{
   if(cut.count()==1)return;
   auto divide=[&](int along,int n){
    float& span=along==1?paint.span.x:along==2?paint.span.y:paint.span.z;
    span/=n;
    return rotate(paint.rotation(),directionOf(along)*span);
   };
   du=divide(cut.u,cut.nx);
   if(cut.v)dv=divide(cut.v,cut.ny);
   paint.kg/=cut.count();
   paint.shift={};
   V base=s.center(i)-solidCenter({},paint);
   if(paint.mitre.any())base=s.paint(i).stock(s.home[i])-paint.stock({});
   start=base-(du*(cut.nx-1)+dv*(cut.ny-1))*.5f;
  }
  Paint tile(int k)const{
   Paint p=paint;
   if(k)p.mitre.lo={};
   if(k+1<cut.count())p.mitre.hi={};
   return p;
  }
  V home(int k)const{return start+du*(k%cut.nx)+dv*(k/cut.nx);}
 };

 // Predict only the first intersected stock on the unperturbed arc.
 // The real CCD still uses moving bodies. Keep the subdivision immutable
 // through replay, impulses, changes of trajectory and checkpoint reload.
 byte refined[MAX_N];
 static void forecast(const Scene& s,const Options& settings,byte* fine){
  Options o=s.inWorld(settings);
  for(int k=0;k<s.count;k++)if(s.events[k].projectile){
   Event e=s.inWorld(s.events[k]);
   auto key=launch(e);V a=key.p;
   for(int step=1;step<=96;step++){
    V b=key.at(e.delay+step*.03125,o).p;
    BallHit hit;
    for(int i=0;i<s.n;i++){
     BallSweep sweep{a,b-a,{},e.ballRadius(),i,-1,-1,&hit};
     V center=s.center(i),r=s.halfSize(i);
     if(!sweep.near(center,len(r)))continue;
     if(s.form[i]==CUBOID)sweep.box(center,s.rotation(i),r);
     else sweep.solid(center,s.rotation(i),s.form[i],r.x);
    }
    if(hit.id>=0){fine[hit.id]=true;break;}
    if(b.y<e.ballRadius()&&b.y<a.y)break;
    a=b;
   }
  }
 }
 static int estimate(const Scene& s,const Options* settings=nullptr,byte* plan=nullptr){
  int bodies=s.n,links=s.jointCount;
  if(s.count<0||s.count>MAX_SHOTS||bodies<0||bodies>MAX_N||links<0||links>MAX_CONNECTIONS)return -1;
  byte localPlan[MAX_N];
  if(!plan)plan=localPlan;
  memset(plan,0,s.n*sizeof(byte));
  int level=settings?settings->subdivision():0;
  if(level<0||level>4)return -1;
  if(settings&&(settings->waves()||level==1||level==2))forecast(s,*settings,plan);
  for(int i=0;i<s.n;i++){
   Paint p=s.paint(i);
   if(!p.validSpan())return -1;
   if((level==1||level==2)&&plan[i])plan[i]=byte(1+level);
   if(level>=3&&p.member.kind==SLAB)plan[i]=byte(level-2);
   // A pane stays whole until impact. The hit point, not the editor
   // grid, defines every boundary of its eventual fragments.
   if(settings&&settings->slabChips()&&p.member.kind==SLAB&&glazing(p.surface.kind))plan[i]=255;
   Cut c=Cut::of(p,plan[i]);
   bodies+=c.count()-1;links+=c.links();
   if(bodies>MAX_N||links>MAX_CONNECTIONS)return -1;
  }
  return bodies;
 }
 int id(int i,int local)const{return local?firstExtra[i]+local-1:i;}

 // The original face coordinates identify a point on the unsplit object.
 // Pick the child containing that point, not the one with nearest centre.
 // A bonded area instead distributes its total kN over all touching pairs.
 bool remap(const Scene& s,Connection link,int budget){
  int a=link.a,b=link.b;JointSite original;
  if(!jointSite(s,link,original)||firstJoint>=budget)return false;
  Tiles x(s,a,refined[a]),y(s,b,refined[b]);
  int start=firstJoint;
  if(tetherJoint(link.kind)){
   // The two attachment points are independent. Retain the uncut
   // coordinates, including when a point lies on a section boundary.
   if(!tetherEnds(s,link,anchors[start],otherEnd[start]))return false;
   auto child=[&](int source,const Tiles& tiles,V point){
    float best=1.e30f;int found=0;
    for(int t=0;t<tiles.cut.count();t++){
     V r=point-tiles.tile(t).stock(tiles.home(t));
     float d=dot(r,r);
     if(d<best){best=d;found=t;}
    }
    return id(source,found);
   };
   link.a=child(a,x,anchors[start]);link.b=child(b,y,otherEnd[start]);
   draft[firstJoint++]=link;return true;
  }
  if(x.cut.count()==1&&y.cut.count()==1){
   anchors[start]=original.point;draft[firstJoint++]=link;return true;
  }
  bool spread=surfaceJoint(link.kind);
  double area=0;float best=-1;
  for(int i=0;i<x.cut.count();i++)for(int j=0;j<y.cut.count();j++){
   V m=x.home(i),n=y.home(j);
   Paint pa=x.tile(i),pb=y.tile(j);
   auto left=envelope(m,pa),right=envelope(n,pb);
   V d=left.center-right.center,h=left.half+right.half;
   if(ab(d.x)>h.x+.0011f||ab(d.y)>h.y+.0011f||ab(d.z)>h.z+.0011f)continue;
   JointSite part;
   if(!fastenerSite(m,pa,n,pb,link,part,spread?nullptr:&original.point))continue;
   if(link.kind==WELD&&!faceCentroid(m,pa,n,pb,part.point))continue;
   Connection child=link;child.a=id(a,i);child.b=id(b,j);
   if(spread){
    if(firstJoint>=budget)return false;
    area+=part.area;child.limit=part.area;
    anchors[firstJoint]=part.point;draft[firstJoint++]=child;
   }else{
    V delta=part.point-original.point;
    float d=dot(delta,delta);
    if(best<0||d<best){
     best=d;anchors[start]=part.point;draft[start]=child;
    }
   }
  }
  if(!spread){
   if(best<0)return false;
   ++firstJoint;return true;
  }
  if(!area)return false;
  for(int i=start;i<firstJoint;i++)draft[i].limit=float(link.limit*(draft[i].limit/area));
  return true;
 }
 bool expand(Scene& s,const Options* settings=nullptr){
  int n=estimate(s,settings,refined);
  if(n<0)return false;
  originalN=s.n;originalJoints=s.jointCount;firstJoint=0;
  int budget=MAX_CONNECTIONS;
  int tail=originalN;
  for(int i=0;i<originalN;i++){
   source[i]=i;firstExtra[i]=tail;
   Cut shape=Cut::of(s.paint(i),refined[i]);budget-=shape.links();
   int count=shape.count();
   for(int k=1;k<count;k++)source[tail++]=i;
  }
  // Stage all links first. Invalid geometry or insufficient capacity
  // must leave the authoring map intact, including unsplit strength.
  for(int k=0;k<originalJoints;k++)if(!remap(s,s.joints[k],budget))return false;
  s.jointCount=firstJoint;
  for(int k=0;k<firstJoint;k++){s.joints[k]=draft[k];axis[k]=0;}
  for(int i=0;i<originalN;i++){
   if(!s.member[i].kind)continue;
   Tiles tiles(s,i,refined[i]);
   Cut c=tiles.cut;
   if(c.count()==1)continue;
   for(int k=0;k<c.count();k++){
    int body=id(i,k);
    s.set(body,tiles.tile(k));s.home[body]=tiles.home(k);s.name[body]=s.name[i];
    auto join=[&](int previous,int along){
     axis[s.jointCount]=along;
     // Section properties set the real limit in the solver.
     s.joints[s.jointCount++]={id(i,previous),body,1.e8f};
    };
    if(k%c.nx)join(k-1,c.u);
    if(k>=c.nx)join(k-c.nx,c.v);
   }
  }
  s.n=n;return true;
 }
};
