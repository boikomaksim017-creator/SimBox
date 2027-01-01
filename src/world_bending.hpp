#pragma once
// Part of Connections. The first joints are the user's rigid welds. Only
// cuts inside the original member have angular compliance and fatigue.
 int firstCut;
 struct Section {
  int along;
  V stiffness,lever; // K in solver torque/rad and A/Z in inverse solver units
  float capacity;    // pure axial resistance in kN before the strength slider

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
   // Game material law. Lower stiffness than actual construction stock
   // makes the elastic motion visible. K = EI/L, torsion uses G = .4 E.
   // Physical lengths scale by unit, torques by unit squared.
   float e=180.e6f*root(p.surface.hardness);
   stiffness=(x*iu+y*iv+z*(.4f*j))*(e*unit/l);
   lever=x*(area*rv/iu)+y*(area*ru/iv)+z*twist;
   capacity=2000.f*p.surface.hardness*area*unit*unit;
  }
  float equivalent(Degrees q,float unit,float h)const{
   // Extreme-fibre normal stress from axial load and biaxial bending.
   // Combine transverse shear and torsion, then report stress times area.
   float normal=ab(component(q.x,along));
   V moment={ab(q.r.x)*lever.x,ab(q.r.y)*lever.y,ab(q.r.z)*lever.z};
   float twist=component(moment,along);
   normal+=moment.x+moment.y+moment.z-twist;
   V shear=q.x-directionOf(along)*component(q.x,along);
   return root(normal*normal+3*(dot(shear,shear)+twist*twist))*(unit*.001f/h);
  }
 };
 Section section[MAX_CONNECTIONS];
 float limit(int k,Connection c,const Options& opt)const{
  return k<firstCut?c.limit:section[k].capacity*opt.strength;
 }
 float nextDamage(int k,Connection c,const Options& opt,float h)const{
  // Integrate excess stress over physical time. A short hard strike can
  // exhaust the section in one step. Unloaded elastic motion costs nothing.
  float excess=maxv(0.f,demand[k]/limit(k,c,opt)-1);
  return minv(1.f,damage[k]+h*excess/.055f);
 }

 // Implicit rotational springs at coincident face centres. Solve the
 // coupled welds and cuts together so loads can cross many light pieces
 // within one step. Unknowns (force and couple impulses) use A's frame.
 struct Row {
  V a,b,soft;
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
   float bias=.18f/h;r.soft={};
   if(k>=firstCut){
    // Backward Euler for T = K(theta + tau * angular velocity).
    // Rearranged as a soft velocity constraint with diagonal compliance.
    bias=1.f/(h+.018f);
    V stiffness=section[k].stiffness;
    r.soft={bias/(h*stiffness.x),bias/(h*stiffness.y),bias/(h*stiffness.z)};
   }
   r.residual=relative(r,c,body,v);
   r.residual.x+=local(a,gap)*(.18f/h);
   r.residual.r+=local(a,rot)*bias;
   r.inv={};
   for(int d=1;d<=3;d++){
    V axis=vector3(a.axis[d-1]);
    float linear=0,angular=component(r.soft,d);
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
  for(int pass=0;pass<16+6*opt.passes()&&residual>tolerance;pass++){
   response(s,body,v,false);
   double work=0;
   for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
    auto& r=row[k];if(!r.inv.x.x)continue;
    auto u=relative(r,s.joints[k],body,v);
    r.product={regularize(r.direction.x,r.inv.x)-u.x,
               regularize(r.direction.r,r.inv.r)+times(r.soft,r.direction.r)-u.r};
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
