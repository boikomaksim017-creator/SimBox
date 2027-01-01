#pragma once
// Part of Connections. Authored joints precede internal member sections.
 int firstCut;
 struct Section {
  int along;
  V linearK,stiffness,lever; // K in solver torque/rad and A/Z in inverse solver units
  MaterialLaw law;
  float areaSI,capacity; // m² and tensile reference force in kN

  void init(Paint p,int axis,float unit){
   along=axis;
   int u=axis%3+1,v=6-axis-u;
   float l=component(p.span,axis),w=component(p.span,u),h=component(p.span,v);
   Profile g=p.profile();
   if(!g.count){g.count=1;g.boxes[0]={{},p.span*.5f};}
   // Integrate the actual section about its centroid, including flange
   // offsets. Do not count the air in a hollow or open metal profile.
   float area=0,iu=0,iv=0;
   for(int i=0;i<g.count;i++){
    auto b=g.boxes[i];
    float x=component(b.center,u),y=component(b.center,v);
    float a=component(b.half,u),d=component(b.half,v),da=4*a*d;
    area+=da;iu+=da*(d*d/3+y*y);iv+=da*(a*a/3+x*x);
   }
   float ru=w*.5f+ab(component(g.centroid,u)),rv=h*.5f+ab(component(g.centroid,v));
   // Saint-Venant torsion, approximated by a solid rectangle, a closed
   // thin box or a sum of narrow web/flange strips respectively.
   float a=maxv(w,h),b=minv(w,h),r=b/a,t=p.member.wall;
   float j=a*b*b*b*(1.f/3-.21f*r*(1-r*r*r*r/12)),twist=b*area/j;
   if(p.member.kind==TUBE){
    float enclosed=(w-t)*(h-t);
    j=2*t*enclosed*enclosed/(w+h-2*t);twist=area/(2*enclosed*t);
   }else if(p.member.profile()){
    j=area*t*t/3;twist=t*area/j;
   }
   V x=directionOf(u),y=directionOf(v),z=directionOf(axis);
   // E I / L in bending, G J / L in torsion. Solver moments are
   // SI moments divided by unit², sections are in solver coordinates.
   law=materialLaw(p.surface);
   linearK=((x+y)*law.G()+z*law.E)*(area*unit/l);
   stiffness=((x*iu+y*iv)*law.E+z*(law.G()*j))*(unit/l);
   lever=x*(area*rv/iu)+y*(area*ru/iv)+z*twist;
   areaSI=area*unit*unit;
   capacity=.001f*areaSI*law.tension;
  }
  float bendingForce(V r)const{
   V m={ab(r.x)*lever.x,ab(r.y)*lever.y,ab(r.z)*lever.z};
   return m.x+m.y+m.z-component(m,along);
  }
  float equivalent(Degrees q,float unit,float h)const{
   // Report tensile-equivalent kN so the existing demand/limit ratio
   // expresses utilization even for compression and shear.
   float normal=component(q.x,along),scale=unit/(h*areaSI);
   float shear=len(q.x-directionOf(along)*normal)+ab(component(q.r,along))*component(lever,along);
   return capacity*law.utilization(normal*scale,bendingForce(q.r)*scale,shear*scale);
  }
  void flow(V& set,V moment,float unit,float h,float strength)const{
   if(!law.yield)return;
   V bend=moment-directionOf(along)*component(moment,along);
   plasticBend(set,bend,bendingForce(moment)*unit/(h*areaSI),law.yield*strength,h);
  }
 };
 Section section[MAX_CONNECTIONS];
 float limit(int k,Connection c,const Options& opt)const{
  return k<firstCut?c.limit:section[k].capacity*opt.strength;
 }
 float nextDamage(int k,Connection c,const Options& opt,float h)const{
  // Integrate excess stress over physical time. A short hard strike can
  // exhaust the section in one step. Unloaded elastic motion costs nothing.
  return accumulateDamage(damage[k],demand[k]/limit(k,c,opt),h);
 }

 // Implicit rotational springs at coincident face centres. Solve the
 // coupled welds and cuts together so loads can cross many light pieces
 // within one step. Unknowns (force and couple impulses) use A's frame.
 struct Row {
  V a,b,soft,softX,locked;
  Degrees inv,residual,direction,product;
 };
 Row row[MAX_CONNECTIONS];

 static V local(const Particle& a,V p){
  return {dot(p,vector3(a.axis[0])),dot(p,vector3(a.axis[1])),dot(p,vector3(a.axis[2]))};
 }
 static V world(const Particle& a,V p){
  return vector3(a.axis[0])*p.x+vector3(a.axis[1])*p.y+vector3(a.axis[2])*p.z;
 }
 static V times(V a,V b){return {a.x*b.x,a.y*b.y,a.z*b.z};}
 static Degrees scaled(const Row& r){
  return {times(r.inv.x,r.residual.x),times(r.inv.r,r.residual.r)};
 }
 static V regularize(V d,V inv){
  // Closed loops of perfectly rigid welds admit arbitrary internal
  // reactions. A small diagonal compliance in preconditioned units keeps
  // roundoff in a redundant row from generating unbounded self-stress.
  return V{d.x/inv.x,d.y/inv.y,d.z/inv.z}*.0001f;
 }
 static Degrees relative(const Row& r,Connection c,const Particle* body,const Degrees* v){
  auto u=v[c.a],w=v[c.b];auto& a=body[c.a];
  return {local(a,w.x-u.x+cross(w.r,r.b)-cross(u.r,r.a)),local(a,w.r-u.r)};
 }
 static bool fixed(const Particle& p){return p.pinned||p.part;}
 void response(const Scene& s,const Particle* body,Degrees* v,bool final){
  // Equal and opposite impulses about ONE world point conserve both
  // momenta even if the two material anchors have drifted apart slightly.
  memset(v,0,s.n*sizeof(Degrees));
  for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
   auto c=s.joints[k];const auto& a=body[c.a];auto& r=row[k];
   auto q=final?impulse[k]:r.direction;
   V f=world(a,q.x),m=world(a,q.r);
   v[c.a].x+=f;v[c.a].r+=cross(r.a,f)+m;
   v[c.b].x+=f*(-1);v[c.b].r+=(cross(r.b,f)+m)*(-1);
  }
  for(int i=0;i<s.n;i++){
   const auto& a=body[i];
   if(fixed(a))v[i]={};
   else v[i]={v[i].x*(1/a.kg),inertia[i].solve(v[i].r)};
   if(final){v[i].x+=vel(a);v[i].r+=vector3(a.omega);}
  }
 }
 void bend(const Scene& s,const Options& opt,const Pose* p,const Particle* body,Degrees* v,float h){
  double residual=0;
  for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
   auto c=s.joints[k];auto& r=row[k];
   const auto& a=body[c.a];const auto& b=body[c.b];
   if(fixed(a)&&fixed(b)){r={};continue;}
   Q qa=delta(p,c.a),qb=delta(p,c.b);
   V aa=rotate(qa,seam[k].arm),bb=rotate(qb,seam[k].arm-seam[k].offset);
   V gap=(p[c.b].p-p[c.a].p)+(bb-aa);
   r.a=aa+gap*.5f;r.b=bb-gap*.5f;
   V va={qa.x,qa.y,qa.z},vb={qb.x,qb.y,qb.z};
   V rot=(vb*qa.w-va*qb.w+cross(va,vb))*(qa.w*qb.w+dot(va,vb)<0?-2.f:2.f);
   float bias=.18f/h,biasX=bias;r.soft=r.softX={};
   r.locked={1,1,1};
   if(c.kind==BALL_JOINT)r.locked={};
   if(c.kind==HINGE){
    // Align the pin directions, retaining unrestricted twist even
    // through 180 degrees. A's local axis follows the moving frame.
    V axis=directionOf(c.axis),pin=rotate(s.rotation(c.a),axis);
    rot=cross(rotate(qa,pin),rotate(qb,pin));
    r.locked=r.locked-axis;
   }
   if(surfaceJoint(c.kind)||seam[k].layer>=0){
    float kx,kr;
    if(surfaceJoint(c.kind)){
     // An effective elastic bed in N/m³. A sliver of the seam must not
     // attract a full rigid reaction when a wall and slab use different
     // subdivisions. Approximate the patch by a square for the couple.
     float bed=c.kind==MONOLITH?8.e8f:c.kind==GLUE?1.e8f:2.e8f;
     kx=bed*seam[k].area*opt.unitScale*opt.unitScale;
     kr=kx*seam[k].area/12;
    }else{
     // A rigid point bypasses the elastic bed. Keep the point's finite
     // seating stiffness (gameplay N/m) after the bed tears too, so no
     // artificial impulse closes the gap. Free axes remain unlocked.
     kx=3.e7f;
     float arm=fastenerResponse(c.kind).arm/opt.unitScale;
     kr=kx*arm*arm;
    }
    biasX=bias=1.f/(h+.003f);
    r.softX=V{1,1,1}*(biasX/(h*kx));
    r.soft=V{1,1,1}*(bias/(h*kr));
   }
   if(k>=firstCut){
    // Backward Euler for T = K(theta + tau * angular velocity).
    // Rearranged as a soft velocity constraint with diagonal compliance.
    bias=1.f/(h+.018f);
    // Implicit axial and shear springs. Bias is bounded below 1/h
    // so the solver can close contact drift without reversing it.
    biasX=.55f/h;
    V linearK=section[k].linearK;
    r.softX={biasX/(h*linearK.x),biasX/(h*linearK.y),biasX/(h*linearK.z)};
    V stiffness=section[k].stiffness;
    r.soft={bias/(h*stiffness.x),bias/(h*stiffness.y),bias/(h*stiffness.z)};
   }
   r.residual=relative(r,c,body,v);
   r.residual.x+=local(a,gap)*biasX;
   r.residual.r=times(r.locked,r.residual.r+(local(a,rot)-plastic[k])*bias);
   r.inv={};
   for(int d=1;d<=3;d++){
    V axis=vector3(a.axis[d-1]);
    float linear=component(r.softX,d),angular=component(r.soft,d);
    auto add=[&](int i,V arm){
     if(fixed(body[i]))return;
     V m=cross(arm,axis);
     linear+=1/body[i].kg+dot(m,inertia[i].solve(m));
     angular+=dot(axis,inertia[i].solve(axis));
    };
    add(c.a,r.a);add(c.b,r.b);
    r.inv.x+=directionOf(d)*(1/linear);r.inv.r+=directionOf(d)*(1/angular);
   }
   r.direction=scaled(r);
   residual+=r.direction.product(r.residual);
  }
  // Matrix-free diagonally preconditioned conjugate gradients. Each
  // matrix product is one scatter to bodies and gather back to faces.
  double tolerance=residual*1.e-10;
  for(int pass=0;pass<24+12*opt.passes()&&residual>tolerance;pass++){
   response(s,body,v,false);
   double work=0;
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto& r=row[k];if(!r.inv.x.x)continue;
    auto u=relative(r,s.joints[k],body,v);
    r.product={regularize(r.direction.x,r.inv.x)+times(r.softX,r.direction.x)-u.x,
               times(r.locked,regularize(r.direction.r,r.inv.r)+times(r.soft,r.direction.r)-u.r)};
    work+=r.direction.product(r.product);
   }
   if(!(work>0))break;
   float step=float(residual/work);
   double next=0;
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto& r=row[k];
    impulse[k].add(r.direction,step);
    r.residual.add(r.product,-step);
    next+=r.residual.product(scaled(r));
   }
   float beta=float(next/residual);
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto& r=row[k];auto z=scaled(r);
    z.add(r.direction,beta);r.direction=z;
   }
   residual=next;
  }
  response(s,body,v,true);
 }
