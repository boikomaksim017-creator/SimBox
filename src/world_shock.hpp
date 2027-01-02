#pragma once
// Part of Simulation. Subcycle only the velocity impulse, keeping
// gravity, positional drift, wear and contact projection on the base clock.
int pendingShock;double shockStart;
double crushWork;
void excite(int id,float speed){
 if(speed*opt.unitScale>3.f&&scene.jointCount){
  pendingShock=1;connections.source[id]=true;
 }
}
void crush(const Event& e,int id,V arm,V relative,V normal,float approach,
           float mobility,float friction,float& j,V& impulse){
 auto& a=body[id];
 float u=opt.unitScale;
 float radius=e.ballRadius()*u;
 auto law=materialLaw(scene.surface[id]);
 // Elastic work at the onset of crushing, followed by a finite crush
 // stroke. Only take work out of the rebound, never reverse the impact.
 V span=scene.halfSize(id)*(2*u);
 float patch=minv(3.14159265f*radius*radius,minv(span.x*span.y,minv(span.y*span.z,span.z*span.x)));
 float depth=minv(radius,minv(span.x,minv(span.y,span.z)));
 float force=law.compression*opt.strength*patch;
 float onset=.5f*force*depth*law.compression*opt.strength/law.E;
 float incident=.5f*approach*approach*u*u/mobility;
 float budget=minv(maxv(0.f,incident-onset),force*depth*.15f);
 float rebound=maxv(0.f,j*mobility-approach);
 float after=root(maxv(0.f,rebound*rebound-2*mobility*budget/(u*u)));
 j=(approach+after)/mobility;
 V slide=relative+normal*approach;
 impulse=normal*j-slide*minv(1/mobility,friction*j/maxv(1.e-6f,len(slide)));
 // Tangential mobility can differ greatly from normal mobility. Use
 // the actual rotational work to bound the combined contact impulse.
 V moment=cross(arm,impulse);
 float quad=.5f*dot(impulse,impulse)/e.mass;
 if(!a.pinned)quad+=.5f*(dot(impulse,impulse)/a.kg+
                 dot(moment,Connections::Tensor::of(a).solve(moment)));
 float linear=-dot(relative,impulse);
 float scale=quad>0?clamp(linear/quad,0.f,1.f):0.f;
 crushWork+=minv(.5f*(rebound*rebound-after*after)/mobility,maxv(0.f,scale*(linear-scale*quad)))*u*u;
 impulse=impulse*scale;j*=scale;
 excite(id,j/a.kg);
}
// Bound the quadratic work of a Jacobi contact pass, grouped by the
// strongest struck partners. An isolated falling body cannot subsidize
// an energy increase in another disconnected contact group.
struct ContactWork {int parent;double linear,quad;bool attached;} workGroup[MAX_N];
int contactRoot(int i){
 while(workGroup[i].parent!=i){
  workGroup[i].parent=workGroup[workGroup[i].parent].parent;i=workGroup[i].parent;
 }
 return i;
}
void guardContacts(const Particle* from,Particle* to){
 for(int i=0;i<n;i++)workGroup[i]={i,0,0};
 for(int i=0;i<n;i++){
  int j=to[i].struck;if(j<0||j>=n||from[i].pinned||from[j].pinned)continue;
  int a=contactRoot(i),b=contactRoot(j);workGroup[maxv(a,b)].parent=minv(a,b);
 }
 for(int i=0;i<n;i++){
  auto& a=from[i];auto& b=to[i];if(a.pinned||a.part)continue;
  // In classic mode only guard loose debris. Keep the existing
  // response of attached and guided structures, including gradual wear.
  if(!opt.waves()&&(a.adjacent[0]||structure.degree[i]))
   workGroup[contactRoot(i)].attached=true;
  V dv=vel(b)-vel(a),w=vector3(a.omega),dw=vector3(b.omega)-w;
  if(!dot(dv,dv)&&!dot(dw,dw))continue;
  auto& g=workGroup[contactRoot(i)];
  V moment=Connections::Tensor::of(a).apply(dw);
  g.linear+=a.kg*dot(vel(a),dv)+dot(w,moment);
  g.quad+=.5*(a.kg*dot(dv,dv)+dot(dw,moment));
 }
 for(int i=0;i<n;i++){
  auto& a=from[i];auto& b=to[i];if(a.pinned||a.part)continue;
  if(opt.waves())connections.correction[i]+=pos(b)-pos(a);
  auto& g=workGroup[contactRoot(i)];
  if(g.attached)continue;
  if(g.quad>0&&g.linear+g.quad>0){
   float t=clamp(float(-g.linear/g.quad),0.f,1.f);
   V v=vel(a)+(vel(b)-vel(a))*t;
   b.vx=v.x;b.vy=v.y;b.vz=v.z;
   b.omega=axis3(vector3(a.omega)+(vector3(b.omega)-vector3(a.omega))*t);
   b.normalImpulse=a.normalImpulse+t*(b.normalImpulse-a.normalImpulse);
  }
  if(opt.waves()&&(b.adjacent[0]||scene.member[i].kind))excite(i,len(vel(b)-vel(a)));
 }
}
