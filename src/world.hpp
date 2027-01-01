#pragma once
#include "world_flex.hpp"

// Stable joint IDs: each positive face of the original lattice occurs once.
// Both neighbour slots point to the same history through link[].
struct Masonry {
 int neighbor[MAX_N][6],link[MAX_N][6],cell[MAX_N][3];float degree[MAX_N];
 bool seen[MAX_N];
 int queue[MAX_N],count,broken;
 Joint joints[3*MAX_N];
 Weld solver[3*MAX_N];
 Degrees velocity[MAX_N];
 Preload preload;
 Footprint bearing;
 static float cohesion(const Scene& scene,int i,int j){
  // A shifted piece need not be near its reserved cell. Only original
  // grid-aligned cubes participate in automatic masonry bonds.
  if(scene.form[i]||scene.form[j]||scene.shifted(i)||scene.shifted(j))return 0;
  return minv(scene.surface[i].bond,scene.surface[j].bond);
 }
 static float capacity(const Scene& scene,int i,int j){
  float c=cohesion(scene,i,j);
  return c*root(minv(scene.surface[i].hardness,scene.surface[j].hardness));
 }
 // Index regular map cells once. Keep the general pair search for
 // arbitrary test scenes that don't use the editor lattice.
 unsigned short occupancy[mapVolume];
 bool indexCells(const Scene& scene){
  static_assert(MAX_N<=65535);
  memset(occupancy,0,sizeof(occupancy));
  for(int i=0;i<scene.n;i++){
   if(scene.form[i]||scene.shifted(i))continue;
   Cell c=gridCell(scene.home[i],scene.phase);
   if(!inside(c)||occupancy[address(c)]||len(position(c,scene.phase)-scene.home[i])>.0001f)return false;
   occupancy[address(c)]=static_cast<unsigned short>(i+1);
  }
  return true;
 }
 int previous(Cell c,int i,int ids[6]){
  Cell faces[]={{c.x+1,c.y,c.z},{c.x-1,c.y,c.z},{c.x,c.y+1,c.z},
                {c.x,c.y-1,c.z},{c.x,c.y,c.z+1},{c.x,c.y,c.z-1}};
  int size=0;
  for(Cell other:faces)if(inside(other)){
   int j=int(occupancy[address(other)])-1;
   if(j<0||j>=i)continue;
   // Preserve the original joint order for reproducible solver passes.
   int k=size++;while(k&&ids[k-1]>j){ids[k]=ids[k-1];--k;}ids[k]=j;
  }
  return size;
 }
 void build(const Scene& scene,float strength,bool realistic=false){
  bool regular=indexCells(scene);
  count=broken=0;memset(link,255,sizeof(link));
  memset(neighbor,255,sizeof(neighbor));
  memset(degree,0,sizeof(degree));
  // An authored fastener replaces the implicit lattice seam for this
  // pair only. A torn fastener must never reveal an intact hidden bond.
  for(int k=0;k<scene.jointCount;k++){
   auto c=scene.joints[k];
   if(!c.kind||c.a<0||c.a>=scene.n||c.b<0||c.b>=scene.n)continue;
   if(scene.form[c.a]||scene.form[c.b]||scene.shifted(c.a)||scene.shifted(c.b))continue;
   V d=scene.home[c.b]-scene.home[c.a];
   // A rope to a distant cell must not release the neighbouring brick.
   if(dot(d,d)>.362f)continue;
   int axis=ab(d.x)>.3f?0:ab(d.y)>.3f?1:2;
   int side=2*axis+(component(d,axis+1)<0);
   link[c.a][side]=link[c.b][side^1]=-2;
  }
  for(int i=0;i<scene.n;i++){
   V p=scene.home[i];
   cell[i][0]=fl(p.x/pitch+48.25f);
   cell[i][1]=fl(p.y/pitch+.01f);
   cell[i][2]=fl(p.z/pitch+48.25f);
   if(scene.form[i]||scene.shifted(i))continue;
   int ids[6];
   int total=regular?previous(gridCell(p,scene.phase),i,ids):i;
   for(int k=0;k<total;k++){
    int j=regular?ids[k]:k;
    V d=p-scene.home[j];if(dot(d,d)>.362f)continue;
    float joint=cohesion(scene,i,j);if(joint<=0)continue;
    int a=ab(d.x)>.3f?0:ab(d.y)>.3f?1:2;
    // Even slots point toward the next (+) cell, odd slots toward (-).
    // The section indexed by c is the face between c and c+1.
    int side=2*a+(cell[j][a]<cell[i][a]);
    if(link[i][side]==-2)continue;
    neighbor[i][side]=j;neighbor[j][side^1]=i;
    degree[i]+=joint;degree[j]+=joint;
    Joint& face=joints[count];face={};
    link[i][side]=link[j][side^1]=count++;
    face.a=side%2?j:i;face.b=side%2?i:j;face.axis=a;
    face.capacity=capacity(scene,i,j);
    if(realistic)face.physical(scene.surface[i],scene.surface[j],scene.dims.unit());
    else face.stiffness=9.e6f*strength*root(face.capacity);
   }
  }
 }

 template<class Bodies>
 int collect(int start,const Bodies& body,int& feet){
  int count=1;seen[start]=true;queue[0]=start;feet=0;
  for(int h=0;h<count;h++){
   int i=queue[h];if(body[i].pinned)++feet;
   for(int j:neighbor[i])if(j>=0&&!seen[j]){
    queue[count++]=j;seen[j]=true;
   }
  }
  return count;
 }

 void sever(int id,const Scene& s){
  Joint& e=joints[id];if(e.broken)return;
  e.broken=true;e.damage=1;broken++;
  neighbor[e.a][2*e.axis]=neighbor[e.b][2*e.axis+1]=-1;
  float bond=cohesion(s,e.a,e.b);
  degree[e.a]-=bond;degree[e.b]-=bond;
  e.force=e.moment={};
 }
 void separate(int i,const Scene& scene){
  for(int id:link[i])if(id>=0)sever(id,scene);
 }
 // The ground is the only external support. Inside the structure all
 // reactions come from the individual connections and contact forces.
 Balance groundBalance(const Scene& scene,const Particle* body,int count){
  MassProperties actual={};bearing.reset();
  for(int k=0;k<count;k++){
   int i=queue[k];const auto& a=body[i];
   actual.add({a.x,a.y,a.z},scene.kg[i]);
   if(a.pinned)bearing.support(cell[i][0],scene.home[i]);
  }
  bearing.finish(0);
  return bearing.evaluate(actual,0);
 }
};
