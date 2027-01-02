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
 int count;bool debris;
 // Peak patch impulse per solver area. Preserve the true impulses on
 // particles for dynamics and keep the observation entirely separate.
 float intensity[MAX_N],preload[MAX_N];
 void beginSample(int n,bool loose=false){debris=loose;memset(intensity,0,n*sizeof(float));}
 static float faceArea(const Particle& p,V n){
  int k=face(p,n);
  return 4*boxSize(&p,(k+1)%3)*boxSize(&p,(k+2)%3);
 }
 void measure(Particle* body){
  for(int i=0;i<count;){
   const auto& p=points[i];int end=i+1;
   while(end<count&&points[end].a==p.a&&points[end].b==p.b)end++;
   float load=0,area=0;
   for(int j=i;j<end;j++){
    load+=points[j].load;
    if(j>=i+2)area+=.5f*ab(dot(p.n,cross(points[j-1].ra-p.ra,points[j].ra-p.ra)));
   }
   // Ground corners are stored in bit order, with two triangles of
   // equal area. Edge and point contacts have no resolved finite patch.
   if(area<1.e-8f){
    area=faceArea(body[p.a],p.n);
    if(p.b>=0)area=minv(area,faceArea(body[p.b],p.n));
   }
   float stress=load/maxv(area,1.e-8f);
   intensity[p.a]=maxv(intensity[p.a],stress);
   if(p.b>=0)intensity[p.b]=maxv(intensity[p.b],stress);
   i=end;
  }
 }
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
 // A bevel has neither the centre nor the face normals of its stock.
 // Work relative to the centre of mass, using the collision kernel's
 // vertex order (longitudinal bit first for a cut member).
 static V vertex(const Particle& a,int k){
  if(a.form==MITRE_FORM)
   return vector3(worldAxis3(&a,minus3(mitreVertex(&a,k),a.centers[2])));
  return edge(a,0)*(k&1?1.f:-1.f)+edge(a,1)*(k&2?1.f:-1.f)+edge(a,2)*(k&4?1.f:-1.f);
 }
 struct Seat {
  V corner[4],normal;float score;
  void find(const Particle& a,V outward){
   score=-2;int index=0;
   for(int k=0;k<6;k++){
    V n=a.form==MITRE_FORM?unit(vector3(worldAxis3(&a,mitreNormal(&a,k)))):
       vector3(a.axis[k/2])*(k&1?1.f:-1.f);
    float s=dot(n,outward);
    if(s>score){index=k;normal=n;score=s;}
   }
   int axis=index/2,base=(index&1)<<axis;
   int u=1<<((axis+1)%3),v=1<<((axis+2)%3);
   corner[0]=vertex(a,base);corner[1]=vertex(a,base|(index&1?u:v));
   corner[2]=vertex(a,base|u|v);corner[3]=vertex(a,base|(index&1?v:u));
  }
 };
 void cutPatch(Particle* body,int i,int j,V d,V n,float h,float friction){
  auto& a=body[i];auto& b=body[j];
  Seat x,y;x.find(a,n*(-1));y.find(b,n);
  if(minv(x.score,y.score)<.995f||maxv(x.score,y.score)<.99999f)return;
  // Clip actual incident vertices to the prism over the reference face.
  // Interpolation keeps each vertex on the incident plane even at tilt.
  V p[8],tmp[8];int size=4;
  for(int k=0;k<4;k++)p[k]=y.corner[k]-d;
  for(int k=0;k<4&&size;k++){
   V start=x.corner[k],side=cross(n,x.corner[(k+1)%4]-start);
   if(len(side)<1.e-7f)continue;
   int next=0;
   for(int m=0;m<size;m++){
    V l=p[m],r=p[(m+1)%size];
    float u=dot(l-start,side),v=dot(r-start,side);
    bool crossing=(u<0&&v>0)||(u>0&&v<0);
    if(next+(u<=0)+crossing>8)return;
    if(u<=0)tmp[next++]=l;
    if(crossing)tmp[next++]=l+(r-l)*(u/(u-v));
   }
   size=next;for(int m=0;m<size;m++)p[m]=tmp[m];
  }
  int start=count;
  for(int k=0;k<size;k++){
   float gap=dot(p[k]-x.corner[0],x.normal)/(-dot(x.normal,n));
   if(!point(body,i,j,n,p[k]+n*gap,p[k]+d,gap,h,friction*((a.mu+b.mu)/1.16f))){
    count=start;return;
   }
  }
 }
 void ground(Particle* body,int i,float h,float friction){
  auto& a=body[i];Axis arm;
  float y=a.y-.004f;
  if(y-floorReach(&a,&arm)>skin)return;
  V up={0,1,0};int k=face(a,up);
  float mu=friction*a.mu/.58f;
  if(a.form==MITRE_FORM){
   int start=count;
   for(int t=0;t<8;t++){
    V r=vertex(a,t);
    if(!point(body,i,-1,up,r,{},y+r.y,h,mu)){count=start;return;}
   }
   return;
  }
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
  // A loose slab can rest on the edge of a tilted neighbour. Keep the
  // reference face parallel to the contact plane, but let the incident
  // face tilt. Its closest axis is always within acos(1/sqrt(3)).
  // point() rejects separated vertices and defers impacts to restitution.
  bool loose=debris&&!a.adjacent[0]&&!b.adjacent[0];
  if(dot(na,n)<.99999f||(!loose&&dot(nb,n)<.995f))return;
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
   auto& a=body[i];if(a.pinned==2||(a.form!=CUBOID&&a.form!=MITRE_FORM)||a.sections||a.part)continue;
   if(!a.pinned)ground(body,i,h,friction);
   int ix=bodyCell(a.x,&a),iy=bodyCell(a.y,&a),iz=bodyCell(a.z,&a);
   for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++)
    for(int j=grid[bucket(x,y,z)];j!=-1;j=grid[BUCKETS+j]){
     auto& b=body[j];
     if((b.form!=CUBOID&&b.form!=BLOCK&&b.form!=MITRE_FORM)||(b.form!=BLOCK&&j<=i)||b.sections||b.part||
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
     if(a.form==MITRE_FORM||b.form==MITRE_FORM)cutPatch(body,i,j,d,n,h,mu);
     else if(qa>=qb)patch(body,i,j,d,n,h,mu);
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
  measure(body);
  for(int i=0;i<count;i++){
   auto& p=points[i];
   body[p.a].normalImpulse+=p.load;
   if(p.b>=0)body[p.b].normalImpulse+=p.load;
  }
 }
};
