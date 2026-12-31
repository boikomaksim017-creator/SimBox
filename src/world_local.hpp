#pragma once
#include "world_adaptive.hpp"

// Diagnostics belong to the simulation, not the renderer. Keyed contact
// distances follow the exact projectile tape, even between two frames.
struct LocalTrace {
 struct Frame {
  double balls,blocks,debris,strain,deform,crush,fracture,other;
  int cuts,blocked;
  float edgeMM;
 } frames[60001];
 float depth[MAX_SHOTS][Flight::limit];
 V axis[MAX_SHOTS];
 int cuts,hits,loose,checks,count;
 double maxDeltaP,maxDeltaE;
 float smallest;
 bool invalid;
 void reset(){
  hits=loose=cuts=checks=count=0;maxDeltaP=maxDeltaE=0;smallest=0;invalid=false;
  for(auto& d:depth)d[0]=0;
 }
 void contact(int shot,const Flight& tape,const BallHit& hit,const Scene& scene,float unitScale){
  int k=tape.count;
  auto& row=depth[shot];row[k]=row[k-1];
  if(hit.id<0)return;
  hits++;if(hit.fragment>=0)loose++;
  if(tape.first<0){axis[shot]=hit.normal*(-1);return;}
  // Project onto the entry normal. Ejected pieces must not turn
  // free flight beyond the original target into more penetration.
  V dir=axis[shot];
  float back=dot(scene.home[hit.id]-tape.contact,dir)+.5f*blockSide*(ab(dir.x)+ab(dir.y)+ab(dir.z));
  float reach=minv(back,dot(hit.point-tape.contact,dir));
  row[k]=maxv(row[k-1],reach*unitScale);
 }
 float distance(int shot,const Flight& tape,double t)const{
  int a=0,b=tape.count;
  while(a+1<b){int m=(a+b)/2;if(tape.keys[m].time<=t)a=m;else b=m;}
  return depth[shot][a];
 }
 // Compare measured momentum and kinetic work at each exchange. Fixed
 // corners carry the missing reaction. SI conversion is done here once.
 void check(V delta,double error,float scale){
  double p=len(delta)*scale,e=(error<0?-error:error)*scale*scale;
  if(!(p<1.e30&&e<1.e30))invalid=true;
  maxDeltaP=maxv(maxDeltaP,p);maxDeltaE=maxv(maxDeltaE,e);++checks;
 }
 void snapshot(double t,const Flight* flights,const NodeLattice& l,const Masonry& g){
  Frame& a=frames[count++];a={};
  auto& d=l.debris;auto& e=d.energy;
  auto& scene=*l.scene;
  for(int i=0;i<scene.count;i++)if(flights[i].count&&t>=scene.events[i].delay){
   V v=flights[i].sample(t,l.options).v;a.balls+=.5*scene.events[i].mass*dot(v,v);
  }
  EnergyBalance measured={};l.measure(measured);
  a.blocks=measured.solid;a.debris=measured.chips;
  for(int i=0;i<scene.n;i++)a.strain+=l.strainEnergy(i);
  for(int i=0;i<g.count;i++)if(!g.joints[i].broken)a.strain+=l.seamEnergy(g,i);
  a.deform=e.deform;a.crush=e.crush;a.fracture=e.surfaces+e.fracture;
  a.other=e.damping+e.contacts+e.air+e.clipping;
  a.cuts=cuts;a.blocked=d.blocked;a.edgeMM=smallest;
 }
};

// A contact can bring a cell to yield without creating eight new bodies.
// Store irreversible work on that cell, never on a projectile or a frame.
struct LocalWork {
 float cost,plastic,flow,strength;
 bool cut;
 void evaluate(ShardWorld& d,const BallHit& hit,float approach,float mobility,float scale){
  int i=hit.id;
  auto& mat=d.scene->surface[i];auto& law=response[mat.kind];
  auto& cell=d.cells[i];bool rootCell=hit.fragment<0;
  auto* leaf=rootCell?nullptr:&d.parts[hit.fragment];
  float edge=leaf?2*maxv(leaf->half.x,maxv(leaf->half.y,leaf->half.z)):blockSide;
  float mass=leaf?leaf->mass:d.scene->kg[i];
  float wear=leaf?leaf->compaction:cell.compaction;
  float limit=d.threshold(i)/scale;
  // Volumetric crushing plus a surface term, increasingly important
  // for fine pieces. Calibration uses the existing game material laws.
  flow=law.flow/(law.flow+4);
  float areaTerm=.12f*blockSide/edge;
  strength=.5f*mass*limit*limit*(.88f+areaTerm)*(.8f+.2f*root(mat.bond));
  float available=.5f*approach*approach/mobility;
  float yield=clamp(law.yield/law.crush,.08f,.85f);
  cost=strength*(1-wear);
  plastic=clamp(1-yield*yield*strength/maxv(available,1.e-12f),0.f,1.f);
  cut=available>cost&&edge*scale*1000>d.opt.spatialMM+.001f;
  if(cut&&!d.room(rootCell?8:7)){cut=false;d.blocked++;}
 }
};

