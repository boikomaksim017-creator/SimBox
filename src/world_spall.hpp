// Part of Simulation. The body remains addressable for plots, but a
// converted section ceases to be a collider. Its children own all its mass.
using Shard=ShardWorld::Fragment;
bool sheet(int i)const{
 if(!glazing(scene.surface[i].kind))return false;
 if(scene.member[i].kind==SLAB)return true;
 if(scene.form[i]!=CUBOID||scene.member[i].kind)return false;
 V s=scene.span[i];float t=minv(s.x,minv(s.y,s.z));
 return 4*t<=s.x+s.y+s.z-maxv(s.x,maxv(s.y,s.z))-t;
}
void shardContact(ShardWorld& debris,Shard& f){
 Particle shape={};shape.form=CUBOID;shape.radii=axis3(f.half);
 for(int k=0;k<3;k++)shape.axis[k]=axis3(f.axis[k]);
 int ix=bodyCell(f.pose.p.x,body),iy=bodyCell(f.pose.p.y,body),iz=bodyCell(f.pose.p.z,body);
 for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++){
  for(int j=grid[bucket(x,y,z)];j>=0;j=grid[BUCKETS+j]){
   auto& b=body[j];V delta=f.pose.p-pos(b);
   float reach=f.radius+boundingRadius(&b);
   if(dot(delta,delta)>=reach*reach||bodyCell(b.x,&b)!=x||bodyCell(b.y,&b)!=y||bodyCell(b.z,&b)!=z)continue;
   Axis normal,arm;float depth;
   if(!memberContact(&shape,&b,axis3(delta),&normal,&depth,0,&arm))continue;
   if(f.asleep()&&(resting(j)||b.pinned))continue;
   f.wake();wakeIsland(j);quiet.blocked[j]=true;
   V ra=vector3(arm),rb=ra+delta;
   struct Target {
    Particle& b;V r;float inv;
    float angular(V dir)const{return inv*(1+spinMass(&b,axis3(cross(r,dir))));}
    void react(V,V impulse){
     V dv=impulse*inv;
     b.vx+=dv.x;b.vy+=dv.y;b.vz+=dv.z;
     b.omega=plus3(b.omega,inverseTurn(&b,axis3(cross(r,dv))));
    }
   } target{b,rb,b.pinned||b.part?0.f:1.f/b.kg};
   // Correct penetration on the small piece only. The equal opposite
   // velocity impulse acts on the actual struck member at the same point.
   debris.resolve(f,vector3(normal),depth,ra,vel(b)+cross(vector3(b.omega),rb),0,scene.surface[j],target,j);
  }
 }
}
bool shatter(int i,float load){
 auto& d=lattice.debris;auto& c=d.cells[i];auto& b=body[i];
 if(!d.room(8)){d.blocked++;return false;}
 Shard parent={};parent.owner=i;parent.pose=now[i];parent.axes();
 parent.half=scene.halfSize(i);parent.mass=b.kg;parent.v=vel(b);parent.spin=vector3(b.omega);
 // The wood shader follows the X fibres. Glass cleaves across
 // the broad face. Permute the local frame without changing the solid.
 int kind=scene.surface[i].kind;
 V& h=parent.half;
 auto turn=[&](V axis,float& a,float& b){
  parent.pose.q=normalized(spin(parent.pose.q,axisTurn(axis,1.570796327f)));
  float tmp=a;a=b;b=tmp;parent.axes();
 };
 if(kind==2){
  if(h.y>h.x)turn({0,0,1},h.x,h.y);
  if(h.z>h.x)turn({0,1,0},h.x,h.z);
 }else if(glazing(kind)){
  if(h.x<h.z)turn({0,1,0},h.x,h.z);
  if(h.y<h.z)turn({1,0,0},h.y,h.z);
 }
 if(glazing(kind)){
  if(!d.pane(parent,load)){d.blocked++;return false;}
  // Once the substrate has fragmented its fasteners no longer have
  // a body to constrain. Record seat failure at the actual anchor.
  bool detached=false;
  for(int k=0;k<connections.firstCut;k++){
   auto& link=scene.joints[k];
   if((link.a!=i&&link.b!=i)||connections.brokenAt[k]>=0)continue;
   connections.breakPoint[k]=now[link.a].p+rotate(connections.delta(now,link.a),connections.seam[k].arm);
   connections.brokenAt[k]=double(d.substep)/opt.clockHz();
   connections.damage[k]=1;connections.wear[k].cause=2;
   connections.broken++;linksLost++;detached=true;
  }
  if(detached){refreshSeams();labelComponents();recheck=true;}
 }else{
  int first=d.used;
  d.splitLayer(parent,load,nullptr,0);
  // Refine only highly loaded cells. A coarse child survives at the
  // limit, so no mass disappears even when the mesh budget runs out.
  int depth=minv(3,opt.detail.depth);
  for(int j=first;j<d.used;j++){
   auto& p=d.parts[j];if(p.level>=depth)continue;
   float score=p.residual*(.58f+.84f*rnd(103*j+79))*(kind==6?.64f:kind==2?.52f:1.f);
   if(score<.52f||minv(p.half.x,minv(p.half.y,p.half.z))*opt.unitScale<.016f)continue;
   if(!d.room(7)){d.blocked++;break;}
   p.retireAt(d.substep);d.splitLayer(p,p.residual,nullptr,0);
  }
  // Radial separation is orthogonal to rigid rotation and the offsets
  // sum to zero by mass. Fund it only from this contact's dissipated work.
  double moment=0;
  for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
   auto& f=d.parts[k];V r=f.pose.p-parent.pose.p;moment+=f.mass*dot(r,r);
  }
  // Evaluate about the computed centroid as well, so floating point
  // cancellation at large map coordinates cannot impart net momentum.
  V shift={};
  for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
   auto& f=d.parts[k];shift+=(f.pose.p-parent.pose.p)*(f.mass/parent.mass);
  }
  float rate=root(float(.16*c.compaction/maxv(moment,1.e-10)));
  for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
   auto& f=d.parts[k];f.v+=(f.pose.p-parent.pose.p-shift)*rate;
  }
 }
 c.compaction=0;c.retired=true;c.born=d.substep;d.chips++;
 b.pinned=2;b.vx=b.vy=b.vz=0;b.omega={};b.hit=b.strike=b.normalImpulse=0;b.struck=-1;
 return true;
}
bool slabStep(float h,int step){
 auto& d=lattice.debris;d.substep=step;d.time=float(step)/opt.clockHz();
 if(d.live){
  hash(body);
  if(!d.advance(*this,h))return false;
  for(int i=0;i<n;i++)if(d.cells[i].retired){
   auto& b=body[i];now[i].p=d.cells[i].sum;
   b.x=now[i].p.x;b.y=now[i].p.y;b.z=now[i].p.z;
  }
 }
 for(int i=0;i<n;i++){
  auto& b=body[i];auto& c=d.cells[i];int kind=scene.surface[i].kind;
  if(b.pinned||b.part||(!sheet(i)&&scene.member[i].kind!=SLAB)||kind==3||kind==5)continue;
  float load=maxv(c.direct,b.hit)*opt.unitScale/d.threshold(i);
  if(glazing(kind)){
   if(c.patch>0)load=c.glassLoad;
   if(load>=1&&!b.adjacent[0]&&!structure.degree[i])shatter(i,load);
   c.glassLoad=0;c.patch=0;c.direct=0;c.compaction=0;
   continue;
  }
  if(load>=1&&!b.adjacent[0]&&!structure.degree[i]){
   bool attached=false;
   for(int k=0;k<connections.firstCut;k++){
    const auto& link=scene.joints[k];
    if((link.a==i||link.b==i)&&connections.brokenAt[k]<0){attached=true;break;}
   }
   if(!attached)shatter(i,load);
  }
  c.direct*=.78f;c.compaction*=.78f;
 }
 return true;
}
