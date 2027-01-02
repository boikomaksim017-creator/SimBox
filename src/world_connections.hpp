#pragma once
#include "fracture_rule.hpp"
#include "world_segments.hpp"

// Explicit structural connections are independent of the cell-face bonds.
// An entry keeps its index throughout a bake. Playback only needs one event
// time per connection, even when frames are cached on disk or on the GPU.
struct Connections {
 double brokenAt[MAX_CONNECTIONS];
 V breakPoint[MAX_CONNECTIONS]; // anchor in the accepted pose at failure
 float demand[MAX_CONNECTIONS],peak[MAX_CONNECTIONS]; // equivalent kN at the seam
 float damage[MAX_CONNECTIONS]; // accumulated overload of a member section
 V plastic[MAX_CONNECTIONS]; // permanent bend in local section axes
 int broken;bool typed,tethers;

 struct Seam {
  V offset,arm; // original A to B and A to contact centroid
  float bearing;
  V normal;float area; // A-local normal, solver area before relative rotation
  V other;float length; // B anchor and unloaded length for tension-only links
  int layer; // parallel bonded patch for a point, hash chain for a patch
 };
 // Arms are stored in world space at bake time. Rotate them only by
 // the change in attitude, so differently oriented parts start unstressed.
 Q inverseRest[MAX_N];
 Q delta(const Pose* p,int i)const{return spin(p[i].q,inverseRest[i]);}
 Seam seam[MAX_CONNECTIONS];
 Degrees impulse[MAX_CONNECTIONS];

 // Pair by the actual bodies after subdivision, regardless of entry order
 // or which object was selected first. Build the index only once per bake.
 void pairLayers(const Scene& s){
  constexpr int slots=4096;
  int heads[slots];memset(heads,255,sizeof(heads));
  auto key=[](Connection c){return minv(c.a,c.b)*MAX_N+maxv(c.a,c.b);};
  for(int k=0;k<firstCut;k++)if(surfaceJoint(s.joints[k].kind)){
   auto& head=heads[hash32(key(s.joints[k]))%slots];
   seam[k].layer=head;head=k;
  }
  for(int k=0;k<firstCut;k++){
   auto c=s.joints[k];if(!pointJoint(c.kind))continue;
   int pair=key(c);
   for(int j=heads[hash32(pair)%slots];j>=0;j=seam[j].layer)
    if(key(s.joints[j])==pair){seam[k].layer=j;break;}
  }
 }

 bool prepare(const Scene& s,const Pose* pose,const LoadPath& loads,const FrameRest& rest,
              const MemberMesh* mesh=nullptr,float unit=1){
  transient=front=false;fractureWork=0;
  broken=0;typed=tethers=hasStops=false;firstCut=mesh?mesh->firstJoint:s.jointCount;
  if(s.jointCount<0||s.jointCount>MAX_CONNECTIONS)return false;
  if(firstCut<0||firstCut>s.jointCount||!(unit>0))return false;
  for(int i=0;i<s.n;i++)inverseRest[i]=unturn(pose[i].q);
  for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];V point;
   if(c.a<0||c.a>=s.n||c.b<0||c.b>=s.n||c.a==c.b)return false;
   int i=c.a,j=c.b;JointSite site={};
   if(k<firstCut){
    if(!c.validFastener()||!(c.limit>0&&c.limit<=1.e8f))return false;
    if(c.limit<.01f&&!(mesh&&surfaceJoint(c.kind)))return false;
    if(!(mesh?mesh->site(s,k,site):jointSite(s,c,site)))return false;
    hasStops|=c.stop.enabled();point=site.point;typed|=c.kind!=WELD;
   }else{
    if(mesh->axis[k]<1||mesh->axis[k]>3||mesh->source[i]!=mesh->source[j])return false;
    crackEnergy[k]=toughnessSI(s.surface[i].kind);
    section[k].init(s.paint(i),mesh->axis[k],unit);
    // A bevel shifts the terminal centre of mass but leaves the internal
    // square cut at the end of the stock. Apply the couple at that cut.
    if(s.mitre[i].any()||s.mitre[j].any()){
     int a=mesh->axis[k];
     V end=directionOf(a)*(.5f*component(s.span[i],a));
     point=pose[i].p+rotate(pose[i].q,end-s.paint(i).centroid());
    }else point=(pose[i].p+pose[j].p)*.5f;
   }
   auto& f=seam[k];f={pose[j].p-pose[i].p,point-pose[i].p,0,rotate(inverseRest[i],site.normal),site.area,point-pose[j].p,0,-1};
   if(tetherJoint(c.kind)){
    V a,b;
    if(mesh){a=mesh->anchors[k];b=mesh->otherEnd[k];}
    else if(!tetherEnds(s,c,a,b))return false;
    f.arm=a-pose[i].p;f.other=b-pose[j].p;
    f.length=len(b-a)*(1.f+.01f*c.axis);
    tethers=true;
   }
   // The resting solver cancels gravity for equilibrated stacks. Retain
   // the actual share on this bearing face, not the entire floor weight.
   if(!tetherJoint(c.kind)&&rest.active(i)&&rest.active(j)){
    if(pose[i].p.y<pose[j].p.y){i=c.b;j=c.a;}
    auto& r=loads.item[i];
    for(int t=r.begin;t<r.end;t++)if(loads.links[t].below==j)
     f.bearing=float(loads.links[t].force*.001);
   }
   if(k<firstCut){
    seatRatio[k]=seatPeak[k]=0;
    wear[k]={};wear[k].stopAt=-1;seatLaw[k]=substrate(s,c,site.area,unit);
   }
   breakPoint[k]={};brokenAt[k]=-1;damage[k]=0;plastic[k]={};peak[k]=demand[k]=f.bearing;
  }
  if(typed)pairLayers(s);
  return true;
 }

 // Include welded parts in the mass display without turning them into
 // rigid masonry supports. Only the connectivity changes on a break.
 double kg[MAX_N];
 int heaviest(const Scene& s,int* owner,bool* grounded){
  auto rootOf=[&](int i){
   while(owner[i]!=i){owner[i]=owner[owner[i]];i=owner[i];}
   return i;
  };
  for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
   int a=rootOf(s.joints[k].a),b=rootOf(s.joints[k].b);
   owner[maxv(a,b)]=minv(a,b);
   grounded[minv(a,b)]=grounded[a]||grounded[b];
  }
  int best=-1;
  for(int i=0;i<s.n;i++){
   int a=owner[i]=rootOf(i);
   if(a==i){kg[a]=s.kg[i];continue;}
   kg[a]+=s.kg[i];
   if(best<0||kg[a]>kg[best])best=a;
  }
  return best;
 }

 // Symmetric inertia about the centre in world coordinates. Retain the
 // products of inertia of open sections and use double for thin members.
 struct Tensor {
  double x,y,z,xy,xz,yz;
  V apply(V v)const{
   return {float(x*v.x+xy*v.y+xz*v.z),float(xy*v.x+y*v.y+yz*v.z),float(xz*v.x+yz*v.y+z*v.z)};
  }
  static Tensor of(const Particle& p){
   if(!p.form){double k=p.kg/17.12;return {k,k,k,0,0,0};}
   Axis a=p.diagonal,b=p.offDiagonal;
   if(!p.sections&&p.form!=MITRE_FORM){
    Axis r=p.radii;
    a=ax((r.y*r.y+r.z*r.z)/3,(r.x*r.x+r.z*r.z)/3,(r.x*r.x+r.y*r.y)/3);
    b={};
   }
   auto entry=[&](int i,int j){
    double u=component(vector3(p.axis[0]),i),v=component(vector3(p.axis[1]),i),w=component(vector3(p.axis[2]),i);
    return p.kg*((a.x*u+b.x*v+b.y*w)*component(vector3(p.axis[0]),j)
                +(b.x*u+a.y*v+b.z*w)*component(vector3(p.axis[1]),j)
                +(b.y*u+b.z*v+a.z*w)*component(vector3(p.axis[2]),j));
   };
   return {entry(1,1),entry(2,2),entry(3,3),entry(1,2),entry(1,3),entry(2,3)};
  }
  Tensor pair(const Tensor& b,V d,double m)const{
   double u=d.x,v=d.y,w=d.z;
   return {x+b.x+m*(v*v+w*w),y+b.y+m*(u*u+w*w),z+b.z+m*(u*u+v*v),
           xy+b.xy-m*u*v,xz+b.xz-m*u*w,yz+b.yz-m*v*w};
  }
  V solve(V rhs)const{
   double xx=y*z-yz*yz,yx=xz*yz-xy*z,zx=xy*yz-xz*y;
   double yy=x*z-xz*xz,zy=xy*xz-yz*x,zz=x*y-xy*xy;
   double det=x*xx+xy*yx+xz*zx;
   return {float((xx*rhs.x+yx*rhs.y+zx*rhs.z)/det),
           float((yx*rhs.x+yy*rhs.y+zy*rhs.z)/det),
           float((zx*rhs.x+zy*rhs.y+zz*rhs.z)/det)};
  }
 };
 Tensor inertia[MAX_N];
#include "world_fasteners.hpp"
#include "world_wear.hpp"
#include "world_bending.hpp"
#include "world_waves.hpp"

 // Solve all six constraints of one pair together. The common rotation
 // follows from angular momentum about the pair centre. The velocity bias
 // removes a fraction of accumulated pose drift, including after impacts.
 void project(int k,Connection c,Degrees* v,const Pose* p,const Particle* body,float bias){
  const auto& a=body[c.a];const auto& b=body[c.b];
  bool fixedA=a.pinned||a.part,fixedB=b.pinned||b.part;
  if(fixedA&&fixedB)return;
  auto& u=v[c.a];auto& w=v[c.b];
  Q qa=delta(p,c.a),qb=delta(p,c.b);
  V va={qa.x,qa.y,qa.z},vb={qb.x,qb.y,qb.z};
  V rot=(vb*qa.w-va*qb.w+cross(va,vb))*(qa.w*qb.w+dot(va,vb)<0?-2.f:2.f);
  V d=p[c.b].p-p[c.a].p;
  V gap=d-rotate(qa,seam[k].offset);
  V spin=w.r-u.r+rot*bias,relative=w.x-u.x-cross(u.r,d)+gap*bias;
  const auto& ia=inertia[c.a];const auto& ib=inertia[c.b];
  float mass=fixedA?b.kg:fixedB?a.kg:a.kg*b.kg/(a.kg+b.kg);
  V da=fixedA?V{}:fixedB?spin:ia.pair(ib,d,mass).solve(ib.apply(spin)+cross(d,relative)*mass);
  V db=da-spin;
  V force=(relative-cross(da,d))*mass;
  if(!fixedA){u.x+=force*(1/a.kg);u.r+=da;}
  if(!fixedB){w.x+=force*(-1/b.kg);w.r+=db;}
  // Measure the moment about the shared face, not a body's centre. Use
  // the lighter body to avoid cancellation at extreme mass ratios.
  V arm=rotate(qa,seam[k].arm);
  V torque=fixedB||(!fixedA&&a.kg<=b.kg)?ia.apply(da)-cross(arm,force):
            cross(d-arm,force)-ib.apply(db);
  impulse[k].x+=force;impulse[k].r+=torque;
 }
 int solve(const Scene& s,const Options& opt,const Pose* poses,Particle* body,
           const FrameRest& rest,Degrees* v,float h,double time,FractureLog* log=nullptr){
  if(broken==s.jointCount)return 0;
  auto frozen=[&](Connection c){return body[c.a].pinned==3||body[c.b].pinned==3;};
  int before=broken;
  for(int i=0;i<s.n;i++)inertia[i]=Tensor::of(body[i]);
  // Reject the trial impulses of failed connections. In particular a
  // fragile seam must not absorb a projectile's entire momentum before
  // separating. Re-solve the survivors to allow a cascade this step.
  // Bound cascade work. Defer any further failures to the next substep.
  int retries=opt.waves()?64:8;
  for(int trial=0;trial<=retries;trial++){
   for(int i=0;i<s.n;i++)v[i]={vel(body[i]),vector3(body[i].omega)};
   memset(impulse,0,sizeof(Degrees)*s.jointCount);
   if(opt.waves()||opt.wear.progressive()||typed||firstCut<s.jointCount)bend(s,opt,poses,body,v,h);
   else for(int pass=0;pass<opt.passes();pass++)for(int t=0;t<s.jointCount;t++){
    int k=pass&1?s.jointCount-1-t:t;
    if(brokenAt[k]<0)project(k,s.joints[k],v,poses,body,.18f/h);
   }
   // A failed end stop is released before testing either attachment.
   // Re-solve without its attempted impulse, including the other hinge.
   bool released=false;
   if(!transient&&hasStops&&trial<retries)for(int k=0;k<firstCut;k++){
    auto& c=s.joints[k];auto& w=wear[k];
    if(frozen(c)||delayed(k,c)||c.kind!=HINGE||brokenAt[k]>=0||!c.stop.enabled()||w.stopAt>=0)continue;
    float moment=stopMoment(k,c,v,body,h);
    w.peakStop=maxv(w.peakStop,moment);
    if(moment>c.stop.capacity){w.stopAt=time;released=true;}
   }
   if(released)continue;
   int old=broken,worst=-1,cause=0;float overload=-1;
   auto failLink=[&](int k,int reason){
    auto c=s.joints[k];
    if(opt.waves())separate(k,c,body,opt);
    breakPoint[k]=poses[c.a].p+rotate(delta(poses,c.a),seam[k].arm);
    brokenAt[k]=time;broken++;damage[k]=1;
    if(k<firstCut)wear[k].cause=reason;
    if(k<firstCut&&log){
     V point=breakPoint[k];
     if(tetherJoint(c.kind))point=(point+poses[c.b].p+rotate(delta(poses,c.b),seam[k].other))*.5f;
     float power=.65f+.35f*demand[k]/(demand[k]+25.f);
     log->add(time,point,{},power,c.kind,FASTENER_BREAK);
    }
   };
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto c=s.joints[k];const auto& q=impulse[k];
    if(frozen(c)||delayed(k,c))continue;
    // Convert the couple to an equivalent force on half a grid pitch.
    // Impulses are in solver units. The limit entered in the UI is in kN.
    float arm=.5f*pitch;
    float force=k>=firstCut?section[k].equivalent(q,opt.unitScale,h,opt.slabChips()):
     c.kind?fastenerLoad(k,c,q,opt.unitScale,h):
     root(dot(q.x,q.x)+dot(q.r,q.r)/(arm*arm))*(opt.unitScale*.001f/h);
    if(rest.active(c.a)&&rest.active(c.b))force=maxv(force,seam[k].bearing);
    demand[k]=force;peak[k]=maxv(peak[k],force);
    Assessment a=k<firstCut?assess(k,c,opt,h,false):
     Assessment{transient?waveDamage(k,c,opt,h):nextDamage(k,c,opt,h),0};
    if(trial>=retries||a.damage<1)continue;
    if(!opt.waves()){failLink(k,a.cause);continue;}
    float ratio=force/limit(k,c,opt);
    if(k<firstCut)ratio=maxv(ratio,seatRatio[k]);
    if(ratio>overload){worst=k;overload=ratio;cause=a.cause;}
   }
   // A local release changes the neighbouring reactions. Never use a
   // discarded trial to break a second connection or advance fatigue.
   if(worst>=0)failLink(worst,cause);
   if(old==broken){
    // Advance wear exactly once, including when a neighbouring link failed.
    if(!transient)for(int k=0;k<firstCut;k++)if(brokenAt[k]<0&&!frozen(s.joints[k])&&!delayed(k,s.joints[k])){
     auto c=s.joints[k];
     if(c.kind==HINGE&&c.stop.enabled())wear[k].angle=row[k].angle;
     if(opt.wear.progressive())damage[k]=assess(k,c,opt,h,true).damage;
    }
    // Rejected trials must not age surviving cuts more than once.
    if(!transient)for(int k=firstCut;k<s.jointCount;k++)if(brokenAt[k]<0&&!frozen(s.joints[k])&&!delayed(k,s.joints[k])){
     damage[k]=nextDamage(k,s.joints[k],opt,h);
     section[k].flow(plastic[k],impulse[k].r,opt.unitScale,h,opt.strength);
    }
    for(int i=0;i<s.n;i++){
     auto& a=body[i];a.vx=v[i].x.x;a.vy=v[i].x.y;a.vz=v[i].x.z;
     a.omega=axis3(v[i].r);
    }
    break;
   }
   if(broken==s.jointCount)break;
  }
  return broken-before;
 }
};
