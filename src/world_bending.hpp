#pragma once
// Part of Connections. Authored joints precede internal member sections.
 int firstCut;
 struct Section {
  int along;
  V linearK,stiffness,lever; // K in solver torque/rad and A/Z in inverse solver units
  MaterialLaw law;FractureRule rule;
  float areaSI,capacity; // m² and tensile reference force in kN

  void init(Paint p,int axis,float unit){
   along=axis;rule=FractureRule::of(p);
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
  float equivalent(Degrees q,float unit,float h,bool detailed=false)const{
   // Report tensile-equivalent kN so the existing demand/limit ratio
   // expresses utilization even for compression and shear.
   float normal=component(q.x,along),scale=unit/(h*areaSI);
   float slide=len(q.x-directionOf(along)*normal),twist=ab(component(q.r,along))*component(lever,along);
   if(detailed)return capacity*rule.stress(normal*scale,bendingForce(q.r)*scale,slide*scale,twist*scale,law);
   float shear=slide+twist;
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
  float angle;int side;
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
  V delta=w.x-u.x+cross(w.r,r.b)-cross(u.r,r.a);
  if(tetherJoint(c.kind))return {{dot(delta,r.locked),0,0},{}};
  return {local(a,delta),local(a,w.r-u.r)};
 }
 static bool fixed(const Particle& p){return p.pinned||p.part;}
 void response(const Scene& s,const Particle* body,Degrees* v,bool final){
  // Equal and opposite impulses about ONE world point conserve both
  // momenta even if the two material anchors have drifted apart slightly.
  memset(v,0,s.n*sizeof(Degrees));
  for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
   auto c=s.joints[k];const auto& a=body[c.a];auto& r=row[k];
   auto q=final?impulse[k]:r.direction;
   // A tension row has just one scalar impulse and no free couple.
   V f=tetherJoint(c.kind)?r.locked*q.x.x:world(a,q.x),m=world(a,q.r);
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
 // Axial spring with implicit damping, no compression or rotational lock.
 // The local axes of both endpoints rotate independently. The row acts
 // along their current separation, so a suspended weight can swing.
 bool taut[MAX_CONNECTIONS];
 bool hasStops;
 float stopMoment(int k,Connection c,const Degrees* v,const Particle* body,float h)const{
  const auto& r=row[k];
  if(!r.side)return 0;
  float end=r.angle+h*component(relative(r,c,body,v).r,c.axis);
  float limit=(r.side>0?c.stop.high:c.stop.low)*rad;
  return maxv(0.f,r.side*(end-limit))*c.stop.stiffness;
 }
 static int sideOf(HingeStop stop,float angle){
  return (angle>stop.high*rad)-(angle<stop.low*rad);
 }
 float spanLength(int k)const{return seam[k].length*(1+wear[k].elongation);}
 static float tetherBias(int kind,float gap,float h){
  float tau=kind==STEEL_CABLE?.003f:kind==ROPE?.012f:.045f;
  return 1.f/(h+(gap<0?0:tau));
 }
 void bendPass(const Scene& s,const Options& opt,const Pose* p,const Particle* body,Degrees* v,float h,bool first){
  double residual=0;
  for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
   auto c=s.joints[k];auto& r=row[k];
   const auto& a=body[c.a];const auto& b=body[c.b];
   if(delayed(k,c)||(fixed(a)&&fixed(b))){r={};continue;}
   if(tetherJoint(c.kind)){
    r={};
    r.a=rotate(delta(p,c.a),seam[k].arm);r.b=rotate(delta(p,c.b),seam[k].other);
    V span=(p[c.b].p-p[c.a].p)+(r.b-r.a);
    float d=len(span),gap=d-spanLength(k);
    if(d<1.e-7f){taut[k]=false;continue;}
    r.locked=span*(1.f/d);
    float bias=tetherBias(c.kind,gap,h);
    r.residual=relative(r,c,body,v);
    if(!transient)r.residual.x.x+=gap*bias;
    if(first)taut[k]=r.residual.x.x>0&&(!transient||gap>=0);
    if(!taut[k])continue;
    // EA in newtons controls elongation separately from the break limit.
    float ea=c.kind==STEEL_CABLE?1.e7f:c.kind==ROPE?2.e5f:8.e3f;
    float compliance=bias*(seam[k].length*opt.unitScale)/(h*ea);
    auto mass=[&](int i,V arm){
     if(fixed(body[i]))return 0.f;
     V m=cross(arm,r.locked);
     return 1/body[i].kg+dot(m,inertia[i].solve(m));
    };
    r.softX.x=compliance;
    r.inv.x.x=1/(compliance+mass(c.a,r.a)+mass(c.b,r.b));
    r.direction=scaled(r);
    residual+=r.direction.product(r.residual);
    continue;
   }
   Q qa=delta(p,c.a),qb=delta(p,c.b);
   V aa=rotate(qa,seam[k].arm),bb=rotate(qb,seam[k].arm-seam[k].offset);
   V gap=(p[c.b].p-p[c.a].p)+(bb-aa);
   r.a=aa+gap*.5f;r.b=bb-gap*.5f;
   if(opt.waves())gap=gap-(correction[c.b]-correction[c.a]);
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
   // An infinitely stiff point between two deformable members makes
   // the reaction in a redundant weld/bolt loop depend on timestep.
   // Give the seat finite stiffness, retaining all authored break limits.
   bool seat=opt.flex&&k<firstCut&&s.member[c.a].kind&&s.member[c.b].kind&&
             c.kind!=HINGE&&c.kind!=BALL_JOINT&&seam[k].layer<0;
   bool elastic=k<firstCut&&opt.wear.progressive();
   if(surfaceJoint(c.kind)||seam[k].layer>=0||seat||elastic){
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
     kx=elastic?seatStiffness(c.kind):seat?3.e8f:3.e7f;
     float arm=c.kind==WELD?.5f*pitch:fastenerResponse(c.kind).arm/opt.unitScale;
     kr=kx*arm*arm;
    }
    biasX=bias=1.f/(h+.003f);
    r.softX=V{1,1,1}*(biasX/(h*kx));
    r.soft=V{1,1,1}*(bias/(h*kr));
   }
   if(k>=firstCut){
    // Backward Euler for T = K(theta + tau * angular velocity).
    // Rearranged as a soft velocity constraint with diagonal compliance.
    bias=1.f/(h+(transient?h:.018f));
    // Implicit axial and shear springs. Bias is bounded below 1/h
    // so the solver can close contact drift without reversing it.
    biasX=.55f/h;
    V linearK=section[k].linearK;
    r.softX={biasX/(h*linearK.x),biasX/(h*linearK.y),biasX/(h*linearK.z)};
    V stiffness=section[k].stiffness;
    r.soft={bias/(h*stiffness.x),bias/(h*stiffness.y),bias/(h*stiffness.z)};
   }
   r.residual=relative(r,c,body,v);
   if(!transient)r.residual.x+=(local(a,gap)-(elastic?wear[k].slip:V{}))*biasX;
   r.residual.r=times(r.locked,transient?r.residual.r:r.residual.r+(local(a,rot)-plastic[k])*bias);
   if(transient)r.side=0;
   if(!transient&&c.kind==HINGE&&!c.stop.empty()){
    // The unilateral spring and viscous drag act about the otherwise
    // free axis. Use the predicted end-of-step twist for both rows.
    auto z=c.stop;
    V axis=directionOf(c.axis);
    float omega=component(relative(r,c,body,v).r,c.axis);
    bool active=z.enabled()&&wear[k].stopAt<0;
    r.angle=active?twist(s,p,c,wear[k].angle):0;
    if(first)r.side=active?sideOf(z,r.angle+h*omega):0;
    float spring=r.side?z.stiffness:0;
    float viscous=z.drag+h*spring;
    if(viscous>0){
     float gapAngle=r.angle-(r.side>0?z.high:z.low)*rad;
     r.locked+=axis;
     r.soft+=axis*(opt.unitScale*opt.unitScale/(h*viscous)-component(r.soft,c.axis));
     r.residual.r+=axis*(omega+gapAngle*spring/viscous);
    }
   }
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
  if(transient){propagate(s,body,v);return;}
  // Matrix-free diagonally preconditioned conjugate gradients. Each
  // matrix product is one scatter to bodies and gather back to faces.
  double tolerance=residual*1.e-10;
  for(int pass=0;pass<24+12*opt.passes()&&residual>tolerance;pass++){
   response(s,body,v,false);
   double work=0;
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto& r=row[k];if(!r.inv.x.x)continue;
    auto u=relative(r,s.joints[k],body,v);
    if(tetherJoint(s.joints[k].kind))
     r.product={{r.softX.x*r.direction.x.x-u.x.x,0,0},{}};
    else r.product={regularize(r.direction.x,r.inv.x)+times(r.softX,r.direction.x)-u.x,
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
 // Re-solve the coupled constraints when a span goes slack or another
 // constraint takes up its slack. Failed trials never apply momentum.
 void bend(const Scene& s,const Options& opt,const Pose* p,const Particle* body,Degrees* v,float h){
  for(int pass=0;;pass++){
   if(pass){
    for(int i=0;i<s.n;i++)v[i]={vel(body[i]),vector3(body[i].omega)};
    memset(impulse,0,sizeof(Degrees)*s.jointCount);
   }
   bendPass(s,opt,p,body,v,h,!pass);
   if(!tethers&&!hasStops)return;
   bool changed=false;
   for(int k=0;k<firstCut;k++)if(brokenAt[k]<0&&tetherJoint(s.joints[k].kind)){
    auto c=s.joints[k];auto& r=row[k];
    if(delayed(k,c)||(fixed(body[c.a])&&fixed(body[c.b])))continue;
    if(taut[k]){
     if(impulse[k].x.x>=0)continue;
     taut[k]=false;impulse[k]={};
    }else{
     float gap=len((p[c.b].p-p[c.a].p)+(r.b-r.a))-spanLength(k);
     if(transient&&gap<0)continue;
     if(relative(r,c,body,v).x.x+(transient?0.f:gap*tetherBias(c.kind,gap,h))<=1.e-6f)continue;
     taut[k]=true;
    }
    changed=true;
   }
   if(!transient&&hasStops)for(int k=0;k<firstCut;k++){
    const auto& c=s.joints[k];auto& r=row[k];
    if(delayed(k,c)||c.kind!=HINGE||!c.stop.enabled()||wear[k].stopAt>=0||brokenAt[k]>=0||
       (fixed(body[c.a])&&fixed(body[c.b])))continue;
    int side=sideOf(c.stop,r.angle+h*component(relative(r,c,body,v).r,c.axis));
    if(r.side!=side&&pass<7){r.side=side;changed=true;}
   }
   if(!changed)return;
   if(pass==7){response(s,body,v,true);return;}
  }
 }
