#pragma once
// Integrate a doubly cut solid independently with two-point Gaussian
// quadrature. Its slice width and both end planes are affine in u and v.
static void mitreInertiaTests(){
 for(int a=1;a<=3;a++){
  V axis=directionOf(a),u=directionOf(a%3+1),v=directionOf((a+1)%3+1);
  V size=axis*2+u*.4f+v*.6f;
  Mitre cut={u-v*.4f,u*(-.3f)+v*.8f};
  V center=cut.centroid(a,size),diag,off;
  cut.tensor(a,size,diag,off);
  Particle p={};p.form=MITRE_FORM;p.kg=7;
  p.diagonal=axis3(diag);p.offDiagonal=axis3(off);
  Q q=axisTurn(unit({1,2,-1}),.8f);orient(p,q);
  V w={2,3,-4};p.omega=axis3(w);
  V centroid={},moment={};
  float node=1/root(3.f);
  for(int k=0;k<8;k++){
   V t=(u*(k&1?.2f:-.2f)+v*(k&2?.3f:-.3f))*node;
   float start=-1+dot(cut.lo,t),end=1+dot(cut.hi,t);
   V point=t+axis*((start+end+(end-start)*(k&4?node:-node))*.5f);
   V r=rotate(q,point-center);
   float weight=(end-start)/16;
   centroid+=point*weight;
   moment+=cross(r,cross(w,r))*(weight*p.kg);
  }
  assert(len(centroid-center)<1.e-6f);
  assert(len(Connections::Tensor::of(p).apply(w)-moment)<1.e-5f);
  assert(ab(float(ProbeTrack::rigidEnergy(p))-.5f*dot(moment,w))<2.e-5f);
  assert(len(vector3(inverseTurn(&p,axis3(moment*(1/p.kg))))-w)<.0001f);
 }
 // When the solver cuts this stock into pieces only the two outer ends
 // are bevelled. Neither centroid shift may move an internal seam.
 auto& s=bridge;s.make(3);s.add(0,5,0,500);
 s.form[0]=CUBOID;s.span[0]={2.4f,.4f,.2f};
 s.member[0].kind=BEAM;s.member[0].align(1);
 s.mitre[0]={{0,-1,0},{0,1,0}};s.orientation[0]=axisTurn({0,0,1},.5f);
 Options o;o.defaults();o.flex=1;
 assert(world.begin(s,o)&&world.n>=3);
 V start=s.paint(0).stock(s.home[0]),dir=rotate(s.rotation(0),{1,0,0});
 for(int k=0;k<world.scene.jointCount;k++){
  int i=world.scene.joints[k].a;
  V point=world.now[i].p+world.connections.seam[k].arm;
  assert(len(point-start-dir*(2.4f*((k+1.f)/world.n-.5f)))<.00001f);
 }
 world.stop();
}

// Three 500 kg sections, each with a 0.25 m² cross-section at unit scale.
// The strongest compressive reaction on each section includes the weight
// above that section and its own weight, once.
static void sectionPressureTests(){
 mitreInertiaTests();
 auto& s=bridge;
 for(int pass=0;pass<5;pass++){
  Options o;o.defaults();o.duration=1;o.rate=37;o.gravity=10;o.air.vacuum=1;
  o.flex=1;o.disk=pass==1;
  bool falling=pass==4,loaded=pass==2||pass==3;
  s.make(3);s.dims.edge=blockSide*(pass==1?.5f:1.f);
  s.add(0,falling?15.f:0.f,0,1500);
  s.form[0]=CUBOID;s.span[0]={.5f,1.8f,.5f};s.member[0].kind=COLUMN;s.member[0].align(2);
  if(loaded){
   s.add(0,3,0,1000);s.form[1]=CUBOID;s.span[1]={.5f,.5f,.5f};
   if(pass==3){
    // Both links share one patch, with opposite endpoint order.
    s.joints[s.jointCount++]={0,1,1.e5f,GLUE,2,50,50};
    s.joints[s.jointCount++]={1,0,1.e5f,BOLT,2,50,50};
   }
  }
  run(o);
  assert(!world.connections.broken&&world.n==s.n+2);
  auto frame=world.cache.at(o.rate);assert(frame);
  auto values=world.cache.readings(frame);
  float area=.25f*s.dims.unit()*s.dims.unit();
  for(int j=0;j<3;j++){
   int i=world.mesh.id(0,j);
   float force=falling?0.f:((3-j)*500.f+(loaded?1000.f:0.f))*o.gravity;
   assert(ab(values[i].pascals*area-force)<maxv(.01f,.005f*force));
  }
  if(loaded)assert(ab(values[1].pascals*area-10000)<50);
 }
 // A rejected trial can leave a nonzero impulse on a broken row. A
 // surviving cut in tension, shear or bending adds no normal pressure.
 auto& links=world.connections;
 links.brokenAt[0]=1;links.broken=1;
 links.impulse[0].x={0,-500,0};
 links.impulse[1]={{50,100,20},{30,40,50}};
 world.probe.transmitted(world.scene,links,world.body);
 for(int i=0;i<world.n;i++)assert(world.probe.transferred[i]==0);
 world.stop();
 puts("Section pressure: static, scale, loaded, glue plus bolt, free fall and rejected impulses PASS");
}
