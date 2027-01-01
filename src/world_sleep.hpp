// Part of Simulation. Contacts can carry load between otherwise unrelated
// assemblies, so use one conservative island for the rigid solve. The flight
// clock, CCD, scheduled events and replay clock are never put to sleep.
struct RestWindow {
 int stable,remaining;
 bool risky;
 Pose start[MAX_N];
 Degrees resume[MAX_N];
 float face[3*MAX_N],joint[MAX_CONNECTIONS];
} quiet;
bool sleepDisabled;
bool sleeping()const{return quiet.remaining>0;}
int sleepingBodies()const{return !opt.nodes&&(sleeping()||(!awake&&!recheck))?n:0;}
int activeBodies()const{return n-sleepingBodies();}
void wakeBodies(bool audit=false){
 if(sleeping())for(int i=0;i<n;i++){
  // Preserve the equilibrium solver state across the pause. Restarting a
  // loaded spring from zero can introduce a spurious impulse on impact.
  auto v=quiet.resume[i];auto& a=body[i];
  a.vx=v.x.x;a.vy=v.x.y;a.vz=v.x.z;a.omega=axis3(v.r);
 }
 quiet.remaining=0;
 quiet.stable=audit?maxv(0,(opt.hz*opt.sub+1)/2-2):0;
}
bool safeLoad(float ratio,float damage,V set,float& baseline){
 if(!quiet.stable)baseline=ratio;
 return damage==0&&dot(set,set)==0&&ratio>=0&&ratio<.8f&&ab(ratio-baseline)<.05f;
}
bool nearLimit()const{
 for(int k=0;k<structure.count;k++){
  const auto& j=structure.joints[k];
  if(!j.broken&&j.demand>=.8f)return true;
 }
 for(int k=0;k<scene.jointCount;k++)if(connections.brokenAt[k]<0&&
     connections.demand[k]>=.8f*connections.limit(k,scene.joints[k],opt))return true;
 return false;
}
bool steady(){
 for(int k=0;k<structure.count;k++){
  auto& j=structure.joints[k];
  if(!j.broken&&!safeLoad(j.demand,j.damage,j.plastic,quiet.face[k]))return false;
 }
 for(int k=0;k<scene.jointCount;k++)if(connections.brokenAt[k]<0){
  float ratio=connections.demand[k]/connections.limit(k,scene.joints[k],opt);
  if(k<connections.firstCut&&opt.wear.progressive()){
   if(connections.wear[k].changing||!safeLoad(ratio,0,{},quiet.joint[k]))return false;
  }else if(!safeLoad(ratio,connections.damage[k],connections.plastic[k],quiet.joint[k]))return false;
 }
 return true;
}
void observeRest(int frequency,bool unsafe){
 if(sleepDisabled||trial||!awake||sleeping())return;
 quiet.risky=unsafe||!steady();
 if(quiet.risky){quiet.stable=0;return;}
 if(!quiet.stable)memcpy(quiet.start,now,n*sizeof(Pose));
 // Compare every accepted pose to the SAME reference, not its predecessor.
 // A slow unidirectional drift must not disappear into a per-step epsilon.
 for(int i=0;i<n;i++){
  auto& a=body[i];if(a.pinned)continue;
  auto p=quiet.start[i];Q r=compose(now[i].q,unturn(p.q));
  float shift=len(now[i].p-p.p)*opt.unitScale;
  float turn=2*len(V{r.x,r.y,r.z});
  float speed=len(vel(a))*opt.unitScale,spinRate=len(vector3(a.omega));
  // Tight velocity guard on free bodies. Loaded segments can have a
  // nonzero final substep residual despite converged poses and forces.
  bool elastic=opt.flex&&scene.member[i].kind&&a.adjacent[0];
  if(a.part||!(shift<.000045f&&turn<.0001f&&speed<(elastic?.05f:.0001f)
               &&spinRate<(elastic?.12f:.0002f))){
   quiet.stable=0;return;
  }
 }
 if(quiet.stable++<(frequency+1)/2)return;
 for(int i=0;i<n;i++){
  auto& a=body[i];quiet.resume[i]={vel(a),vector3(a.omega)};
  a.vx=a.vy=a.vz=0;a.omega={};
 }
 quiet.remaining=2*frequency;
}
