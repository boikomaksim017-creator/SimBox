#pragma once
// Replay-only. Coordinates are SI until the draw call. No random state is
// advanced when the camera moves, the user seeks, or a movie changes FPS.
struct DebrisFx {
 struct Style {
  int chips,size,spread,dust,seconds;
  bool secondary;
  static Style normal(){return {100,100,100,100,3,true};}
 };
 Style style;
 struct Burst {double time;V p,dir;float power;int owner;u32 seed;bool floor,secondary;};
 static constexpr int limit=2048;
 Burst events[limit];
 int count,visible,clouds;
 double cuts[MAX_N][6];int neighbor[MAX_N][6];
 int exposed(int id,double time)const{
  int mask=0;
  for(int j=0;j<6;j++)if(cuts[id][j]>=0&&cuts[id][j]<=time)mask|=1<<j;
  return mask;
 }
 void prepare(const Simulation& sim){
  count=visible=clouds=0;
  auto& s=sim.scene;float u=s.dims.unit();
  if(sim.opt.nodes)return;
  for(int i=0;i<s.n;i++)for(auto& t:cuts[i])t=-1;
  auto add=[&](double t,V p,V dir,float strength,int id,u32 seed,bool floor,bool secondary){
   if(id<0||id>=s.n||count>=limit||t<0||t>sim.recordedTime())return;
   events[count++]={t,p*u,dir,clamp(strength,.05f,1.f),id,hash32(seed),floor,secondary};
  };
  for(int k=0;k<s.count;k++){
   auto& e=s.events[k];
   if(!e.projectile){
    int id=-1;float best=e.radius;
    for(int i=0;i<s.n;i++){
     float d=len(s.center(i)-e.p);
     if(d<best){best=d;id=i;}
    }
    if(id>=0&&sim.fired[k])add(e.delay,e.p,{0,.3f,0},e.power*u/25,id,k,false,false);
    continue;
   }
   auto& f=sim.flights[k];
   if(f.first<0)continue;
   int hits=0;double last=-1;V prev={};
   for(int j=f.first;j<f.count&&hits<12;j++){
    auto& h=f.keys[j];
    if(h.target<0||h.normalImpulse<=0)continue;
    if(hits&&h.time-last<.07&&len(h.p-prev)<maxv(.65f/u,e.diameter))continue;
    V incoming=f.keys[j-1].at(h.time,sim.opt).v;
    float speed=len(incoming)*u;
    if(speed<1.f)continue;
    float power=clamp(root(h.normalImpulse*u/2100.f),.1f,1.f)*minv(1.f,speed/12);
    V dir=unit(incoming);
    add(h.time,j==f.first?f.contact:h.p+dir*e.ballRadius(),dir,power,h.target,k*65537u+j,false,false);
    last=h.time;prev=h.p;hits++;
   }
  }
  auto& links=sim.connections;
  // Spread the limited emitter budget over the entire construction.
  int broken=0;
  for(int k=links.firstCut;k<s.jointCount;k++)if(links.brokenAt[k]>=0)broken++;
  int stride=maxv(1,(broken+1023)/1024),which=0;
  for(int k=links.firstCut;k<s.jointCount;k++){
   double t=links.brokenAt[k];if(t<0)continue;
   auto c=s.joints[k];int side=2*(sim.mesh.axis[k]-1);
   if(side>=0&&side<6){cuts[c.a][side]=t;cuts[c.b][side+1]=t;neighbor[c.a][side]=c.b;neighbor[c.b][side+1]=c.a;}
   if(which++%stride)continue;
   add(t,links.breakPoint[k],{},.13f+.09f*rnd(k),c.a,0x92721u+k,false,true);
  }
  for(int j=0;j<sim.landings.count;j++){
   auto& a=sim.landings.items[j];
   add(a.time,a.p,{0,1,0},a.power,a.id,0x156031u+j,true,true);
  }
 }
 // Closed-form ballistic arcs with two inelastic bounces and floor friction.
 static V throwChip(V p,V v,float age,float g,float radius,float& spinTime){
  p.y=maxv(radius,p.y);spinTime=0;
  for(int bounce=0;bounce<3;bounce++){
   float h=p.y-radius;
   float hit=g>.00001f?(v.y+root(v.y*v.y+2*g*h))/g:v.y<0?-h/v.y:1.e9f;
   float t=minv(age,maxv(0.f,hit));
   p+=v*t;p.y-=.5f*g*t*t;spinTime+=t*(bounce?.34f:1.f);
   if(age<=hit)break;
   age-=t;p.y=radius;v={v.x*.46f,(g*t-v.y)*.27f,v.z*.46f};
   if(v.y<.14f)break;
  }
  p.y=maxv(p.y,radius);return p;
 }
 template<class Emit> void render(const Scene& scene,const Options& settings,double time,Emit piece,Instance* mist){
  visible=clouds=0;
  float u=scene.dims.unit(),air=settings.air.factor();
  for(int j=0;j<count;j++){
   auto& b=events[j];
   if(b.time>time||(b.secondary&&!style.secondary))continue;
   int mat=scene.surface[b.owner].kind;
   float age=float(time-b.time),power=b.power;
   float factor=mat==5||mat==3?0.f:glazing(mat)?1.18f:1.f;
   int n=settings.slabChips()?0:int((b.secondary?18.f:144.f)*factor*power*style.chips*.01f+.5f);
   for(int k=0;k<n&&visible<2800;k++){
    u32 seed=b.seed+127u*k;
    float r=rnd(seed+7);
    float size=(.009f+.057f*r*r)*style.size*.01f*(.58f+.62f*power);
    V half={size*(.6f+.8f*rnd(seed+4)),size*(.28f+.47f*rnd(seed+5)),size*(.58f+.53f*rnd(seed+6))};
    if(mat==2){half.x*=2.15f;half.y*=.56f;half.z*=.43f;}
    if(glazing(mat)||mat==3)half.y*=.23f;
    V random=unit({rnd(seed+1)-.5f,rnd(seed+2)-.43f,rnd(seed+3)-.5f});
    V dir=unit(random+b.dir*(rnd(seed+8)<.4f?-.82f:1.04f));
    if(b.floor)dir.y=ab(dir.y)*.73f;
    V v=dir*((1.5f+10*power)*(.22f+.9f*rnd(seed+12))*style.spread*.01f);
    v.y+=.4f+1.6f*power;
    float spinTime=0;
    V p=throwChip(b.p,v,age,settings.gravity,half.y,spinTime);
    float turn=rnd(seed+14)*3.14159f+spinTime*(4+17*rnd(seed+15));
    V axis=unit({rnd(seed+17)-.5f,rnd(seed+18)-.5f,rnd(seed+19)-.5f})*float(sin(turn));
    Q rot={axis.x,axis.y,axis.z,float(cos(turn))};
    // Rest with the broad face down, retaining a random yaw.
    float settle=clamp((age-spinTime-.13f)*4.f,0.f,1.f)*clamp(1-(p.y-half.y)/.09f,0.f,1.f);
    float yaw=3.14159f*rnd(seed+21);
    rot=slerp(rot,{0,float(sin(yaw)),0,float(cos(yaw))},settle);
    piece(b.owner,{p*(1/u),rot},half*(1/u),seed,0);visible++;
   }
   if(!style.dust||air<=0||mat==3||mat==5||age>=style.seconds)continue;
   V tint=mat==1?V{.78f,.48f,.32f}:mat==2?V{.81f,.65f,.43f}:glazing(mat)||mat==7?V{.78f,.91f,.96f}:V{.63f,.59f,.54f};
   int amount=b.secondary?3:12+int(power*26);
   for(int k=0;k<amount&&clouds<1200;k++){
    u32 seed=b.seed+73*k;
    float life=style.seconds*(.48f+.52f*rnd(seed+11))*(b.secondary?.73f:1.f);
    float f=age/life;if(f>=1)continue;
    V scatter=unit({rnd(seed+1)-.5f,rnd(seed+2)-.44f,rnd(seed+3)-.5f});
    V direction=scatter+b.dir*(rnd(seed+4)>.54f?.78f:-.78f);
    if(b.floor)direction.y=.15f+ab(direction.y)*.32f;
    float distance=(.23f+power)*(1.2f+3.1f*rnd(seed+7))*age/(1+age*1.35f*air);
    V p=b.p+direction*(distance*style.spread*.01f);
    p.y+=age*(.16f+.28f*rnd(seed+5))-.16f*age*f;
    float size=(.18f+1.02f*power)*(.4f+.75f*rnd(seed+6))*(.21f+1.24f*root(f)+.53f*minv(1.f,age*5));
    p.y=maxv(size*.16f,p.y);
    float opacity=(glazing(mat)?.12f:mat==7?.46f:1.f)*(settings.slabChips()?.54f:1.f)*(.17f+.29f*power)*minv(1.f,air)*(1-f)*(1-f)*style.dust*.01f;
    auto& fx=mist[clouds++];fx={};fx.pose.p=p*(1/u);fx.half=size/u;fx.shade=opacity;fx.mode=-3;
    fx.nodes[1]=tint*(.72f+.42f*rnd(seed+9));fx.detail.w=rnd(seed+14);
   }
  }
 }
};
