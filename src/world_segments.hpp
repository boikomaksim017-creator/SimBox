#pragma once
#include "base.hpp"

// Bake-only mesh. Keep one body at each map ID and append the other
// pieces. The editor still owns one solid and one mass per member.
struct MemberMesh {
 int originalN,firstJoint;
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
  static Cut of(Paint p){
   if(p.form!=CUBOID||!p.member.kind)return {0,0,1,1};
   if(p.member.kind==SLAB){
    int u=axisIndex(p.member.u),v=axisIndex(p.member.v);
    return {u,v,pieces(component(p.span,u),true),pieces(component(p.span,v),true)};
   }
   int u=p.member.axis();
   return {u,0,pieces(component(p.span,u),false),1};
  }
 };

 // All pieces of one member have identical cross-sections and equal
 // volume. Anchor them by their exact centre of mass, not rounded cells.
 struct Tiles {
  Cut cut;
  Paint paint;
  V start,du,dv;
  Tiles(const Scene& s,int i):cut(Cut::of(s.paint(i))),paint(s.paint(i)),start(s.home[i]),du{},dv{}{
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
   start=s.center(i)-solidCenter({},paint)-(du*(cut.nx-1)+dv*(cut.ny-1))*.5f;
  }
  V home(int k)const{return start+du*(k%cut.nx)+dv*(k/cut.nx);}
 };

 // Return the solver body count, or -1 before touching either array.
 static int estimate(const Scene& s){
  int bodies=s.n,links=s.jointCount;
  if(bodies<0||bodies>MAX_N||links<0||links>MAX_CONNECTIONS)return -1;
  for(int i=0;i<s.n;i++){
   Paint p=s.paint(i);
   if(!p.validSpan())return -1;
   Cut c=Cut::of(p);
   bodies+=c.count()-1;links+=c.links();
   if(bodies>MAX_N||links>MAX_CONNECTIONS)return -1;
  }
  return bodies;
 }
 int id(int i,int local)const{return local?firstExtra[i]+local-1:i;}

 // A map weld remains a single joint with the same strength. Choose the
 // nearest actual contact patch, including the flanges of hollow profiles.
 bool remap(const Scene& s,Connection& link)const{
  int a=link.a,b=link.b;V original;
  if(a<0||a>=s.n||b<0||b>=s.n||a==b||!jointContact(s,a,b,original))return false;
  Tiles x(s,a),y(s,b);
  if(x.cut.count()==1&&y.cut.count()==1)return true;
  float best=-1;
  for(int i=0;i<x.cut.count();i++)for(int j=0;j<y.cut.count();j++){
   V contact;
   if(!faceCentroid(x.home(i),x.paint,y.home(j),y.paint,contact))continue;
   V delta=contact-original;
   float d=dot(delta,delta);
   if(best<0||d<best){best=d;link.a=id(a,i);link.b=id(b,j);}
  }
  return best>=0;
 }
 bool expand(Scene& s){
  int n=estimate(s);
  if(n<0)return false;
  originalN=s.n;firstJoint=s.jointCount;
  int tail=originalN;
  for(int i=0;i<originalN;i++){
   source[i]=i;firstExtra[i]=tail;
   int count=Cut::of(s.paint(i)).count();
   for(int k=1;k<count;k++)source[tail++]=i;
  }
  for(int k=0;k<firstJoint;k++){
   axis[k]=0;
   if(remap(s,s.joints[k]))continue;
   // No bodies have changed yet. Undo earlier ID substitutions.
   for(int j=0;j<k;j++){
    Connection& c=s.joints[j];c.a=source[c.a];c.b=source[c.b];
   }
   return false;
  }
  for(int i=0;i<originalN;i++){
   if(!s.member[i].kind)continue;
   Tiles tiles(s,i);
   Cut c=tiles.cut;
   if(c.count()==1)continue;
   for(int k=0;k<c.count();k++){
    int body=id(i,k);
    s.set(body,tiles.paint);s.home[body]=tiles.home(k);s.name[body]=s.name[i];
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
