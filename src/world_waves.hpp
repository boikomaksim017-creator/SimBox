#pragma once
// Part of Connections. A rapid impact uses a simultaneous local update.
// No row can read the momentum just given to its neighbour until the next
// microstep. Between shocks the implicit solve handles slow gravity loads.
bool transient,front;
int degree[MAX_N];
float transit,elapsed;
bool source[MAX_N];
// The positional contact projector is not a physical strain impulse.
// Feed its correction back smoothly to prevent high K from converting
// a single numerical overlap into a large pulse across a whole slab.
V correction[MAX_N];
float arrival[MAX_N],travel[MAX_CONNECTIONS];
bool reached(int k,Connection c)const{
 return minv(arrival[c.a],arrival[c.b])+travel[k]<=elapsed;
}
bool delayed(int k,Connection c)const{
 // Keep the following equilibrium projection from short-circuiting the
 // wavefront during this interval. Both untouched and reached interiors
 // still solve gravity. The boundary re-enters on the next base step.
 if(transient)return !reached(k,c);
 return front&&((arrival[c.a]<=elapsed)!=(arrival[c.b]<=elapsed));
}
void advanceWave(const Scene& s){
 // A front can only cross a surviving face. A zero impulse (e.g. a
 // slack cable) cannot initiate a new front in the next part.
 for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
  auto c=s.joints[k];
  if(impulse[k].product(impulse[k])<=0)continue;
  float t=minv(arrival[c.a],arrival[c.b])+travel[k];
  arrival[c.a]=minv(arrival[c.a],t);
  arrival[c.b]=minv(arrival[c.b],t);
 }
}
double fractureWork;
static float travelTime(const Scene& s,int i,float distance){
 float rho=s.density(i);
 return distance*root(rho/materialLaw(s.surface[i]).E);
}
void waveSetup(const Scene& s,float scale){
 transit=.00025f;
 memset(correction,0,s.n*sizeof(V));
 memset(source,0,s.n*sizeof(bool));
 for(int k=0;k<s.jointCount;k++){
  auto c=s.joints[k];auto& r=seam[k];
  travel[k]=travelTime(s,c.a,len(r.arm)*scale)+travelTime(s,c.b,len(r.other)*scale);
  if(tetherJoint(c.kind))travel[k]+=r.length*scale/(c.kind==STEEL_CABLE?5000.f:500.f);
  if(travel[k]>0)transit=minv(transit,travel[k]);
 }
}
void propagate(const Scene& s,const Particle* body,Degrees* v){
 memset(degree,0,s.n*sizeof(int));
 for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
  auto c=s.joints[k];degree[c.a]++;degree[c.b]++;
 }
 for(int k=0;k<s.jointCount;k++)if(brokenAt[k]<0){
  auto c=s.joints[k];auto& r=row[k];
  if(!r.inv.x.x)continue;
  // Bound the sum of the simultaneous inverse-mass responses at a
  // junction. Keep the actual compliance (and thus the low-frequency
  // spring constant). The factor covers coupled angular/linear axes.
  float load=3.f*maxv(degree[c.a],degree[c.b]);
  auto relax=[&](V d,V inv,V soft){
   V a=times(inv,soft);
   auto factor=[&](float f){return 1.f/(1+(load-1)*maxv(0.f,1-f));};
   return V{d.x*factor(a.x),d.y*factor(a.y),d.z*factor(a.z)};
  };
  impulse[k]={relax(r.direction.x,r.inv.x,r.softX),relax(r.direction.r,r.inv.r,r.soft)};
 }
 response(s,body,v,true);
}
// Effective work per square metre of new crack in the game presets.
static float toughnessSI(int kind){
 constexpr float g[]={115,60,650,65000,12,12000,180,22,12};
 static_assert(sizeof(g)/sizeof(*g)==materialCount);
 return g[kind];
}
float waveDamage(int k,Connection c,const Options& opt,float h)const{
 float d=nextDamage(k,c,opt,h),u=demand[k]/limit(k,c,opt);
 if(u<=1)return d;
 // Elastic energy available per area above tensile onset. Infer the
 // cell length from EA/K, so refinement does not duplicate this work.
 const auto& a=section[k];
 float length=a.law.E*a.areaSI/component(a.linearK,a.along);
 float stress=a.law.tension*opt.strength;
 float release=.5f*length*(u*u-1)*stress*stress/a.law.E;
 if(release>=crackEnergy[k]*opt.strength)return 1;
 return d;
}
float crackEnergy[MAX_CONNECTIONS];
// Spend only the dissipative part of the rejected pair impulse. Limit
// by the crack work and by the energy at zero relative speed. Matching
// impulses at one patch preserve linear and angular momentum.
void separate(int k,Connection c,Particle* body,const Options& opt){
 auto& a=body[c.a];auto& b=body[c.b];auto& r=row[k];
 if(fixed(a)&&fixed(b))return;
 auto q=impulse[k];
 V f=tetherJoint(c.kind)?r.locked*q.x.x:world(a,q.x),m=world(a,q.r);
 V ta=cross(r.a,f)+m,tb=(cross(r.b,f)+m)*(-1);
 double linear=0,quad=0;
 auto cost=[&](int i,V p,V t){
  auto& v=body[i];if(fixed(v))return;
  linear-=dot(vel(v),p)+dot(vector3(v.omega),t);
  quad+=dot(p,p)/v.kg+dot(t,inertia[i].solve(t));
 };
 cost(c.a,f,ta);cost(c.b,f*(-1),tb);
 if(!(linear>0&&quad>0))return;
 double u=opt.unitScale;
 double work=k>=firstCut?section[k].areaSI*crackEnergy[k]*opt.strength:
                c.limit*1000.*(.002*toughness(c.kind)/.055);
 double fraction=minv(1.,linear/quad);
 work=minv(work/(u*u),fraction*(linear-.5*fraction*quad));
 float scale=float(2*work/(linear+sqrt(maxv(0.,linear*linear-2*quad*work))));
 auto apply=[&](int i,V p,V t){
  auto& v=body[i];if(fixed(v))return;
  V dv=p*(scale/v.kg);v.vx+=dv.x;v.vy+=dv.y;v.vz+=dv.z;
  v.omega=axis3(vector3(v.omega)+inertia[i].solve(t)*scale);
 };
 apply(c.a,f,ta);apply(c.b,f*(-1),tb);
 fractureWork+=work*u*u;
}
