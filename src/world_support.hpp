#pragma once
// Persistent contact is resolved before advancing the pose. Otherwise even
// a perfect impact response is one step late: each kick from an eccentric
// fastener has already rotated the base. This stage is common to all devices.
struct BearingSolver {
 struct Point {
  int a,b;
  V n,ra,rb,turnA,turnB;
  float mass,target,load,mu;
  V drag;
 };
 static constexpr int limit=12*MAX_N;
 Point points[limit];
 int count;
 static constexpr float skin=.00012f;
 static int face(const Particle& p,V n){
  int axis=0;
  for(int k=1;k<3;k++)if(ab(dot(vector3(p.axis[k]),n))>ab(dot(vector3(p.axis[axis]),n)))axis=k;
  return axis;
 }
 static V edge(const Particle& p,int k){return vector3(p.axis[k])*boxSize(&p,k);}
 static float inv(const Particle& p){return p.pinned?0.f:1.f/p.kg;}
 static V turn(const Particle& p,V torque){
  return p.pinned?V{}:vector3(inverseTurn(&p,axis3(torque)))*inv(p);
 }
 static V speed(const Particle& p,V r){return vel(p)+cross(vector3(p.omega),r);}
 static void add(Particle& p,V impulse,V rotation){
  V dv=impulse*inv(p);
  p.vx+=dv.x;p.vy+=dv.y;p.vz+=dv.z;
  p.omega=plus3(p.omega,axis3(rotation));
 }
 bool point(Particle* body,int i,int j,V n,V ra,V rb,float gap,float h,float mu){
  if(gap>skin)return true;
  if(count==limit)return false;
  auto& a=body[i];auto& b=body[j<0?i:j];
  V ca=cross(ra,n),cb=cross(rb,n);
  V ta=turn(a,ca),tb=j<0?V{}:turn(b,cb);
  float k=inv(a)+dot(ca,ta)+(j<0?0:inv(b)+dot(cb,tb));
  if(k<=0)return true;
  // A fast impact belongs to the restitution and damage pass. Defer the
  // entire patch, including its other corners, to keep a single response.
  V v=speed(a,ra);
  if(j>=0)v=v-speed(b,rb);
  if(dot(v,v)>1.f||dot(v,n)<(j<0?-.9f:-.85f))return false;
  // Let an elevated corner close its gap, never pull down on it.
  float target=-maxv(0.f,gap-2.e-7f)/h;
  points[count++]={i,j,n,ra,rb,ta,tb,1.f/k,target,0,mu,{}};
  return true;
 }
 void ground(Particle* body,int i,float h,float friction){
  auto& a=body[i];Axis arm;
  float y=a.y-.004f;
  if(y-floorReach(&a,&arm)>skin)return;
  V up={0,1,0};int k=face(a,up);
  float mu=friction*a.mu/.58f;
  V c=edge(a,k)*(a.axis[k].y>0?-1.f:1.f);
  V u=edge(a,(k+1)%3),v=edge(a,(k+2)%3);
  int start=count;
  for(int t=0;t<4;t++){
   V r=c+u*(t&1?1.f:-1.f)+v*(t&2?1.f:-1.f);
   if(!point(body,i,-1,up,r,{},y+r.y,h,mu)){count=start;return;}
  }
 }
 void patch(Particle* body,int i,int j,V d,V n,float h,float friction){
  auto& a=body[i];auto& b=body[j];
  int k=face(a,n),l=face(b,n);
  V na=vector3(a.axis[k]),nb=vector3(b.axis[l]);
  if(dot(na,n)<0)na=na*(-1);
  if(dot(nb,n)<0)nb=nb*(-1);
  if(dot(na,n)<.99999f||dot(nb,n)<.995f)return;
  // Project the incident quad onto A and clip against its four edges.
  // Recover the true separation from B's plane at every polygon vertex.
  int u=(k+1)%3,v=(k+2)%3;
  V origin=na*(-boxSize(&a,k)),offset=nb*boxSize(&b,l)-d-origin;
  FacePatch patch;
  if(!patch.clip(vector3(a.axis[u]),vector3(a.axis[v]),boxSize(&a,u),boxSize(&a,v),
                 offset,edge(b,(l+1)%3),edge(b,(l+2)%3)))return;
  int start=count;
  for(int t=0;t<patch.count;t++){
   V r=patch.p[t];
   float gap=dot(r-offset,nb)/dot(na,nb);
   V ra=origin+r-na*(gap*.5f);
   if(!point(body,i,j,na,ra,ra+d,gap,h,friction*((a.mu+b.mu)/1.16f))){count=start;return;}
  }
 }
 static float project(Point& p,Particle* body,bool slide){
  Particle& a=body[p.a];Particle& b=body[p.b<0?p.a:p.b];
  V v=speed(a,p.ra);
  if(p.b>=0)v=v-speed(b,p.rb);
  float vn=dot(v,p.n);
  // Project the accumulated impulse (successive over-relaxation).
  // Lifting one side of a slab releases that side's load completely.
  float dl=maxv(-p.load,(p.target-vn)*p.mass*1.35f);
  p.load+=dl;
  if(dl){
   add(a,p.n*dl,p.turnA*dl);
   if(p.b>=0)add(b,p.n*(-dl),p.turnB*(-dl));
  }
  float residual=ab(dl)/p.mass;
  if(slide&&p.mu>0){
   v=speed(a,p.ra);
   if(p.b>=0)v=v-speed(b,p.rb);
   V tangent=v-p.n*dot(v,p.n);
   float sq=dot(tangent,tangent);
   V drag=p.drag;
   if(sq>1.e-16f){
    V ca=cross(p.ra,tangent),cb=cross(p.rb,tangent);
    float k=inv(a)*sq+dot(ca,turn(a,ca));
    if(p.b>=0)k+=inv(b)*sq+dot(cb,turn(b,cb));
    drag=drag-tangent*(sq/k);
   }
   float limit=p.load*p.mu,mag=dot(drag,drag);
   if(mag>limit*limit)drag=drag*(limit/root(mag));
   V change=drag-p.drag;p.drag=drag;
   add(a,change,turn(a,cross(p.ra,change)));
   if(p.b>=0)add(b,change*(-1),turn(b,cross(change,p.rb)));
   residual=maxv(residual,len(change)/p.mass);
  }
  return residual;
 }
 void solve(Particle* body,int size,const int* grid,float h,float friction,const int* assembly=nullptr){
  count=0;
  for(int i=0;i<size;i++){
   auto& a=body[i];if(a.form!=CUBOID||a.sections||a.part)continue;
   if(!a.pinned)ground(body,i,h,friction);
   int ix=bodyCell(a.x,&a),iy=bodyCell(a.y,&a),iz=bodyCell(a.z,&a);
   for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++)
    for(int j=grid[bucket(x,y,z)];j!=-1;j=grid[BUCKETS+j]){
     auto& b=body[j];
     if((b.form!=CUBOID&&b.form!=BLOCK)||(b.form==CUBOID&&j<=i)||b.sections||b.part||
        (a.pinned&&b.pinned)||sameSeam(&a,j))continue;
     V d=pos(a)-pos(b);
     if(!candidate(&a,&b,axis3(d)))continue;
     if(bodyCell(b.x,&b)!=x||bodyCell(b.y,&b)!=y||bodyCell(b.z,&b)!=z)continue;
     Axis normal;float depth;
     if(!primitiveContact(&a,&b,axis3(d),&normal,&depth,skin))continue;
     V n=vector3(normal);
     float qa=mag1(product(a.axis[face(a,n)],normal)),qb=mag1(product(b.axis[face(b,n)],normal));
     // On the corrective pass, two faces in the same elastic assembly
     // already received Coulomb impulses before solving the joints.
     // Enforcing a second sticking condition here would lock in their
     // strain. Keep unilateral support and allow elastic recovery.
     float mu=assembly&&assembly[i]==assembly[j]?0.f:friction;
     if(qa>=qb)patch(body,i,j,d,n,h,mu);
     else patch(body,j,i,d*(-1),n*(-1),h,mu);
    }
  }
  if(!count)return;
  // Settle normal loads first. Early tangential impulses would react
  // to the temporary spin created by processing just one corner. Then
  // alternate a Coulomb projection with normal-only sweeps.
  for(int pass=0;pass<60;pass++){
   bool slide=pass>=26&&pass%3==2;
   float residual=0;
   for(int k=0;k<count;k++)residual=maxv(residual,project(points[k],body,slide));
   if(residual<1.e-7f){
    if(slide)break;
    if(pass<25)pass=25;
   }
  }
  for(int i=0;i<count;i++){
   auto& p=points[i];
   body[p.a].normalImpulse+=p.load;
   if(p.b>=0)body[p.b].normalImpulse+=p.load;
  }
 }
};
