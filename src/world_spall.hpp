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
bool stock(int i)const{
 return scene.form[i]==CUBOID&&!scene.mitre[i].any()&&!scene.part[i];
}
void memberStrike(int i,V arm,V normal,float loss){
 if(!stock(i)||loss<=0)return;
 auto& c=lattice.debris.cells[i];
 Paint p=scene.paint(i);auto rule=FractureRule::of(p);
 Q q=unturn(now[i].q);
 float exposure=rule.exposure(p,rotate(q,arm),rotate(q,normal));
 c.direct=maxv(c.direct,exposure*root(2*loss/body[i].kg));
 c.compaction+=loss;
 if(loss>c.peak){c.peak=loss;c.contact=arm;c.normal=normal*(-1);}
}
// Same initiation law for a projectile and a secondary fragment.
// Relative normal speed and inverse effective mass include both spins.
// Positions and contact radius are solver lengths. Work is in joules.
float glassStrike(int i,V arm,V outward,float radius,float speed,float mobility){
 auto& c=lattice.debris.cells[i];V span=scene.span[i];
 float thickness=minv(span.x,minv(span.y,span.z));
 float t=thickness*opt.unitScale,r=radius*opt.unitScale;
 V local=rotate(unturn(now[i].q),arm);
 float edge=1.e6f;
 for(int k=1;k<=3;k++)if(component(span,k)>thickness)
  edge=minv(edge,.5f*component(span,k)-ab(component(local,k)));
 float strength=materialLaw(scene.surface[i]).tension/40.e6f*opt.strength;
 float limit=8.f*strength*strength*(t/.01f)*(t/.01f)*(.72f+minv(2.f,r/.14f))
            *(.42f+.58f*clamp(edge/(radius+thickness),0.f,1.f));
 float work=.5f*speed*speed*opt.unitScale*opt.unitScale/mobility;
 float load=root(work/maxv(1.e-6f,limit));
 if(load>c.glassLoad){c.contact=arm;c.normal=outward*(-1);c.glassLoad=load;c.patch=radius;}
 return load;
}
float shardPatch(const Shard& f,V normal)const{
 // Equivalent radius of a face, a narrower edge, or a pointed tip.
 float best=0,area=0;
 for(int k=0;k<3;k++){
  float a=ab(dot(normal,f.axis[k]));
  if(a>best){best=a;area=4*component(f.half,(k+1)%3+1)*component(f.half,(k+2)%3+1);}
 }
 if(f.sides){
  float twice=0;
  for(int k=0;k<f.sides;k++){
   auto a=f.edge[k],b=f.edge[(k+1)%f.sides];twice+=a.x*b.y-a.y*b.x;
  }
  float z=ab(dot(normal,f.axis[2]));
  area=z>.95f?.5f*ab(twice):2*f.half.z*minv(f.half.x,f.half.y);
 }
 return maxv(.00025f/opt.unitScale,root(area/3.14159265f)*clamp((best-.72f)*4,.08f,1.f));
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
   bool pane=sheet(j);
   if(pane&&f.sides){
    // A long diagonal blade can hit with a tip outside its inertia box.
    Shard slab={};slab.pose=now[j];slab.half=scene.halfSize(j);slab.radius=len(slab.half);slab.axes();
    V n;
    if(!ShardWorld::fragmentOverlap(f,slab,n,depth))continue;
    normal=axis3(n);arm=axis3(f.arm(n*(-1)));
   }else if(!memberContact(&shape,&b,axis3(delta),&normal,&depth,0,&arm))continue;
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
   V n=vector3(normal),surface=vel(b)+cross(vector3(b.omega),rb);
   float speed=dot(surface-f.v-cross(f.spin,ra),n);
   float loss=0;
   debris.resolve(f,n,depth,ra,surface,0,scene.surface[j],target,j,&loss);
   if(speed>0&&loss>0&&!b.pinned&&!b.part){
    if(!pane){memberStrike(j,rb,n,loss);continue;}
    float load=glassStrike(j,rb,n,shardPatch(f,n),speed,f.mobility(ra,n)+target.angular(n));
    // Never use the original launch energy or count a separating contact.
    if(load>=1)debris.cells[j].compaction+=loss;
   }
  }
 }
}
bool shatter(int i,float load){
 auto& d=lattice.debris;auto& c=d.cells[i];auto& b=body[i];
 auto paint=scene.paint(i);auto rule=FractureRule::of(paint);
 Profile profile=paint.profile();
 if(!profile.count){
  profile.count=1;profile.boxes[0]={{},scene.halfSize(i)};
  V h=profile.boxes[0].half;profile.volume=8*h.x*h.y*h.z;
 }
 if(!d.room(8*profile.count)){d.blocked++;return false;}
 int first=d.used,prior=d.live,level=d.deepest;
 int kind=paint.surface.kind;
 auto previousCell=c;
 Shard parent={};parent.owner=i;parent.pose=now[i];parent.axes();
 parent.half=scene.halfSize(i);parent.mass=b.kg;parent.v=vel(b);parent.spin=vector3(b.omega);
 // Split actual flange/web solids. Do not fill the hollow core or assign
 // the mass of a complete section to each of its components.
 for(int k=0;k<profile.count;k++){
  auto box=profile.boxes[k];Shard piece=parent;
  V offset=rotate(parent.pose.q,box.center);
  piece.pose.p+=offset;piece.half=box.half;piece.v+=cross(parent.spin,offset);
  V& h=piece.half;
  piece.mass=profile.count==1?b.kg:b.kg*(8*h.x*h.y*h.z/profile.volume);
  auto turn=[&](V axis,float& a,float& b){
   piece.pose.q=normalized(spin(piece.pose.q,axisTurn(axis,1.570796327f)));
   float tmp=a;a=b;b=tmp;piece.axes();
  };
  if(glazing(kind)){
   if(h.x<h.z)turn({0,1,0},h.x,h.z);
   if(h.y<h.z)turn({1,0,0},h.y,h.z);
   c.contact=previousCell.contact-offset;
   c.compaction=previousCell.compaction*(piece.mass/b.kg);
   if(!d.pane(piece,load,8*(profile.count-k-1))){
    d.used=first;d.live=prior;d.deepest=level;c=previousCell;d.blocked++;return false;
   }
  }else{
   if(kind==2||rule.ductile()){
    if(paint.member.kind&&paint.member.kind!=SLAB){
     if(rule.axis==2)turn({0,0,1},h.x,h.y);
     if(rule.axis==3)turn({0,1,0},h.x,h.z);
    }else{
     if(h.y>h.x)turn({0,0,1},h.x,h.y);
     if(h.z>h.x)turn({0,1,0},h.x,h.z);
    }
   }
   float distance=len(offset-previousCell.contact);
   float weight=profile.count>1?1/(1+distance/maxv(.001f,len(h))):1;
   d.splitLayer(piece,load*weight,nullptr,0);
  }
 }
 if(glazing(kind)){
  c.leaves=d.used-first;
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

  // Refine only highly loaded cells. A coarse child survives at the
  // limit, so no mass disappears even when the mesh budget runs out.
  int depth=minv(3,opt.detail.depth);
  for(int j=first;j<d.used;j++){
   auto& p=d.parts[j];if(p.level>=depth)continue;
   float score=p.residual*(.58f+.84f*rnd(103*j+79))*rule.refinement();
   if(score<.52f||minv(p.half.x,minv(p.half.y,p.half.z))*opt.unitScale<.016f)continue;
   if(!d.room(7)){d.blocked++;break;}
   p.retireAt(d.substep);d.splitLayer(p,p.residual,nullptr,0);
  }
  // Irregular separation and tumble with no net impulse or torque.
  // Fund the motion solely from work lost by this section. The bulk
  // rigid translation and spin already belong to its children.
  if(c.compaction>0){
   V mean={},angular={};double norm=0;
   for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
    auto& f=d.parts[k];V r=f.pose.p-parent.pose.p;
    u32 key=43u*k+13u*i;
    V noise={rnd(key)-.5f,rnd(key+1)-.5f,rnd(key+2)-.5f};
    V twist={rnd(key+3)-.5f,rnd(key+4)-.5f,rnd(key+5)-.5f};
    f.v=unit(r)+noise*.73f;
    f.spin=twist*((kind==2?.58f:1.04f)/maxv(.005f,f.radius));
    mean+=f.v*(f.mass/parent.mass);
    angular+=cross(r,f.v)*f.mass+f.angularMomentum();
   }
   V bulk=Connections::Tensor::of(b).solve(angular);
   for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
    auto& f=d.parts[k];V r=f.pose.p-parent.pose.p;
    f.v=f.v-mean-cross(bulk,r);f.spin=f.spin-bulk;
    norm+=f.kinetic();
   }
   float rate=root(float(.08*c.compaction/maxv(norm,1.e-12)));
   for(int k=first;k<d.used;k++)if(!d.parts[k].dead){
    auto& f=d.parts[k];V r=f.pose.p-parent.pose.p;
    f.v=parent.v+cross(parent.spin,r)+f.v*rate;
    f.spin=parent.spin+f.spin*rate;
   }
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
  if(b.pinned||b.part||!stock(i))continue;
  float load=maxv(c.direct,b.hit)*opt.unitScale/d.threshold(i);
  if(glazing(kind)){
   if(sheet(i)&&c.patch>0)load=c.glassLoad;
   if(load>=1&&!b.adjacent[0]&&!structure.degree[i])shatter(i,load);
   c.glassLoad=0;c.patch=0;c.direct=0;c.compaction=0;
   continue;
  }
  // Ductile stock first yields or stretches in the constraint solver.
  // Splitting needs destructive local work, never just a velocity peak.
  if(kind==3||kind==5){
   float workSpeed=root(2*c.compaction/b.kg)*opt.unitScale;
   load=minv(load,workSpeed/(d.threshold(i)*(kind==3?1.75f:2.5f)));
  }
  if(load>=1&&!b.adjacent[0]&&!structure.degree[i]){
   bool attached=false;
   for(int k=0;k<connections.firstCut;k++){
    const auto& link=scene.joints[k];
    if((link.a==i||link.b==i)&&connections.brokenAt[k]<0){attached=true;break;}
   }
   if(!attached)shatter(i,load);
  }
  c.direct*=.78f;c.compaction*=.78f;c.peak*=.78f;
 }
 return true;
}
