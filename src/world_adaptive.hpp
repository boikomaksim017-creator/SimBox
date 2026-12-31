#pragma once
#include "world_nodes.hpp"
#include "world_projectile.hpp"

// A shot can hit several moving surfaces in a trial interval. Undo only
// the touched velocities, observations and tape cursors, before any XPBD
// state, fracture topology or replay frames have been committed.
struct FlightTrial {
 static constexpr int attempts=6;
 struct Tape {int count,first,ground;V contact;bool fired;} tapes[MAX_SHOTS];
 struct Change {
  int id,fragment;
  V velocity[8],spin;
  float peak;
  ShardWorld::Cell cell;
 } changes[MAX_SHOTS*attempts];
 int count,cues,dropped;
 EnergyBalance energy;
 float rate;
 void begin(const Flight* flights,const bool* fired,int shots,const ShardWorld& d){
  count=0;rate=0;cues=d.log.count;dropped=d.log.dropped;energy=d.energy;
  for(int k=0;k<shots;k++){
   auto& f=flights[k];
   tapes[k]={f.count,f.first,f.ground,f.contact,fired[k]};
  }
 }
 void touch(const NodeLattice& lattice,BallHit hit,V velocity){
  int i=hit.id;
  float normal=ab(dot(velocity,hit.normal));
  // Resolve a fast impact before the sphere traverses the contact patch.
  rate=maxv(rate,maxv(normal/.045f,len(velocity)/.10f));
  if(i<0)return;
  auto& r=changes[count++];r.id=i;r.fragment=hit.fragment;
  if(r.fragment>=0){
   auto& f=lattice.debris.parts[r.fragment];
   r.velocity[0]=f.v;r.spin=f.spin;r.peak=f.peak;
  }else{
   r.cell=lattice.debris.cells[i];
   memcpy(r.velocity,lattice.state[i].v,sizeof(r.velocity));
  }
 }
 void restore(Flight* flights,bool* fired,int shots,NodeLattice& lattice){
  auto& d=lattice.debris;
  d.log.count=cues;d.log.dropped=dropped;d.energy=energy;
  for(int k=0;k<shots;k++){
   auto& f=flights[k];auto& r=tapes[k];
   f.count=r.count;f.first=r.first;f.ground=r.ground;f.contact=r.contact;fired[k]=r.fired;
  }
  while(count){
   auto& r=changes[--count];
   if(r.fragment>=0){
    auto& f=d.parts[r.fragment];f.v=r.velocity[0];f.spin=r.spin;f.peak=r.peak;
   }else{
    d.cells[r.id]=r.cell;
    memcpy(lattice.state[r.id].v,r.velocity,sizeof(r.velocity));
   }
  }
 }
};
