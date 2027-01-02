// One rest window per contact island. Permanent joints already have a
// connected component (owner). Add touching pairs during the projection.
struct RestWindow {
 int stable,remaining;
 bool risky;
 Pose start[MAX_N];
 Degrees resume[MAX_N];
 float face[3*MAX_N],joint[MAX_CONNECTIONS];
 int age[MAX_N],group[MAX_N],parent[MAX_N],minimum[MAX_N],count;
 bool blocked[MAX_N],held[MAX_N];
 int root(int i){
  while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}
  return i;
 }
 void join(int i,int j){
  i=root(i);j=root(j);parent[maxv(i,j)]=minv(i,j);
 }
} quiet;
bool sleepDisabled;
bool sleeping()const{return quiet.remaining>0;}
int sleepingBodies()const{return opt.nodes||sleepDisabled||trial?0:(sleeping()||(!awake&&!recheck))?n:quiet.count;}
int activeBodies()const{
 int active=n-sleepingBodies();
 if(opt.slabChips()&&active)for(int i=0;i<n;i++)if(body[i].pinned==2)--active;
 return active;
}
bool resting(int i)const{return quiet.age[i]<0;}
void releaseRest(int i){
 auto v=quiet.resume[i];auto& a=body[i];
 a.vx=v.x.x;a.vy=v.x.y;a.vz=v.x.z;a.omega=axis3(v.r);
 if(a.pinned==3)a.pinned=0;
 quiet.age[i]=0;quiet.count--;
}
void wakeIsland(int id){
 if(!quiet.count||!resting(id))return;
 int group=quiet.group[id];
 for(int i=0;i<n;i++)if(resting(i)&&quiet.group[i]==group)releaseRest(i);
}
void wakeBodies(bool audit=false){
 if(quiet.count)for(int i=0;i<n;i++)if(resting(i))releaseRest(i);
 quiet.remaining=quiet.count=0;
 quiet.stable=audit?maxv(0,(opt.hz*opt.sub+1)/2-2):0;
 for(int i=0;i<n;i++)quiet.age[i]=quiet.stable;
}
// Check both before reactions and after motion. A newly touching pair
// must see both inverse masses in the very first collision pass.
void wakeContacts(){
 if(!quiet.count||quiet.count==n||sleeping())return;
 hash(body);
 for(int i=0;i<n&&quiet.count;i++){
  auto& a=body[i];if(resting(i)||a.pinned)continue;
  int ix=bodyCell(a.x,&a),iy=bodyCell(a.y,&a),iz=bodyCell(a.z,&a);
  for(int x=ix-1;x<=ix+1;x++)for(int y=iy-1;y<=iy+1;y++)for(int z=iz-1;z<=iz+1;z++)
   for(int j=grid[bucket(x,y,z)];j>=0;j=grid[BUCKETS+j]){
    if(!resting(j))continue;
    auto& b=body[j];V d=pos(a)-pos(b);Axis normal;float depth;
    if(candidate(&a,&b,axis3(d))&&solidContact(&a,&b,axis3(d),&normal,&depth,.025f))wakeIsland(j);
   }
 }
}
void checkLoad(int i,float ratio,float damage,V set,float& baseline){
 if(!quiet.age[i])baseline=ratio;
 if(!(damage==0&&dot(set,set)==0&&ratio>=0&&ratio<.8f&&ab(ratio-baseline)<.05f)){
  quiet.blocked[i]=true;quiet.risky=true;
 }
}
void watchPeaks(){
 for(int k=0;k<structure.count;k++){
  const auto& j=structure.joints[k];
  if(!j.broken&&j.demand>=.8f)quiet.blocked[j.a]=true;
 }
 for(int k=0;k<scene.jointCount;k++)if(connections.brokenAt[k]<0&&
     connections.demand[k]>=.8f*connections.limit(k,scene.joints[k],opt))quiet.blocked[scene.joints[k].a]=true;
}
void observeRest(int frequency,bool changed){
 if(sleepDisabled||trial||!awake||sleeping())return;
 if(changed){wakeBodies();return;}
 auto& q=quiet;q.risky=false;
 for(int k=0;k<structure.count;k++){
  auto& j=structure.joints[k];
  if(!j.broken)checkLoad(j.a,j.demand,j.damage,j.plastic,q.face[k]);
 }
 for(int k=0;k<scene.jointCount;k++)if(connections.brokenAt[k]<0){
  auto& c=scene.joints[k];float ratio=connections.demand[k]/connections.limit(k,c,opt);
  if(k<connections.firstCut&&opt.wear.progressive())
   checkLoad(c.a,ratio,connections.wear[k].changing?1.f:0.f,{},q.joint[k]);
  else checkLoad(c.a,ratio,connections.damage[k],connections.plastic[k],q.joint[k]);
 }
 int limit=(frequency+1)/2;
 for(int i=0;i<n;i++){
  q.minimum[i]=limit+1;
  if(!q.age[i])q.start[i]=now[i];
  auto& a=body[i];if(a.pinned||resting(i))continue;
  auto p=q.start[i];Q r=compose(now[i].q,unturn(p.q));
  float shift=len(now[i].p-p.p)*opt.unitScale,turn=2*len(V{r.x,r.y,r.z});
  float speed=len(vel(a))*opt.unitScale,spinRate=len(vector3(a.omega));
  bool elastic=opt.flex&&scene.member[i].kind&&a.adjacent[0];
  if(a.part||!(shift<.000045f&&turn<.0001f&&speed<(elastic?.05f:.0001f)
               &&spinRate<(elastic?.12f:.0002f)))q.blocked[i]=true;
 }
 // Aggregate first, then commit as a group. An active neighbour resets
 // the entire window, without disturbing other disconnected components.
 for(int i=0;i<n;i++){
  int g=q.root(i);
  if(q.blocked[i]||body[i].pinned==2||(resting(i)&&g!=q.group[i]))q.minimum[g]=0;
  else if(!resting(i))q.minimum[g]=minv(q.minimum[g],q.age[i]+1);
 }
 q.stable=limit+1;
 for(int i=0;i<n;i++){
  int g=q.root(i),age=q.minimum[g];
  if(resting(i)&&(age<=limit||g!=q.group[i]))releaseRest(i);
  q.stable=minv(q.stable,age);
  if(resting(i))continue;
  q.age[i]=age;
  if(age<=limit)continue;
  auto& a=body[i];q.resume[i]={vel(a),vector3(a.omega)};
  a.vx=a.vy=a.vz=0;a.omega={};
  q.group[i]=g;q.age[i]=-2*frequency;q.count++;
 }
 // Only the all-asleep fast path may skip the entire rigid step.
 if(q.count==n&&(!opt.slabChips()||!lattice.debris.live)){
  q.remaining=2*frequency;
  for(int i=0;i<n;i++)q.remaining=minv(q.remaining,-q.age[i]);
 }
}
