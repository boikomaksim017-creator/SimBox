#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/impact_audio.hpp"
#include <cassert>
static Simulation w;
static Scene s;
static Options o;
static auto& d=w.lattice.debris;
static void run(){
 assert(w.begin(s,o));
 assert(w.scanning==o.survey());
 if(w.scanning){
  while(w.scanning){assert(w.cache.frames==0);assert(w.step());}
  assert(!w.tick&&w.cache.frames==1&&!d.used&&!d.log.count);
  for(int i=0;i<s.n;i++)assert(len(w.now[i].p-s.home[i])<.00001f);
 }
 while(w.busy)assert(w.step());
 assert(w.cache.frames==o.frames());
 assert(d.live<=o.detail.limit);
 if(o.fine())assert(d.track.frames==o.frames());
}
static void checkMass(){
 double mass[MAX_N]={};int total=0;
 for(int k=0;k<d.used;k++){
  auto& a=d.parts[k];if(a.dead)continue;
  mass[a.owner]+=a.mass;total++;
  assert(a.level<=o.detail.levels()&&a.pose.p.y>=-.02f);
  assert(len(a.spin)<10000&&ab(len(a.axis[0])-1)<.0001f);
 }
 for(int i=0;i<s.n;i++)if(d.cells[i].retired)assert(ab(float(mass[i])-s.kg[i])<.0001f);
 assert(total==d.live);
}
int main(){
 w.detect();o.defaults();o.duration=1;o.nodes=true;o.quality=0;
 s.make(2);s.count=0;run();
 printf("Unloaded bridge: %d / %d broken, %d links, %d pieces\n",w.structure.broken,w.structure.count,w.lattice.fractures,d.live);fflush(stdout);
 assert(!w.structure.broken&&!d.live&&!w.lattice.fractures);
 // Individual fibre and plate volumes, centroids and velocity field.
 w.stop();
 for(int material=2;material<=3;material++){
  s.make(3);s.add(0,8,0);s.set(0,palette[material].paint);
  o.defaults();o.duration=1;o.nodes=true;o.detail.scan=0;o.detail.depth=1;
  assert(w.begin(s,o));
  V incoming[8];for(int k=0;k<8;k++)incoming[k]={2,k&2?3.f:-3.f,0};
  assert(d.retire(0,w.lattice.shape[0],incoming,1,16)&&d.live==8);
  checkMass();V center={},velocity={};float spread=0;
  for(int k=0;k<8;k++){
   auto& f=d.parts[k];float fraction=f.mass/s.kg[0];
   assert(f.half.x==.296f&&f.half.y<f.half.x&&f.half.z<f.half.x);
   spread=maxv(spread,ab(fraction-.125f));
   center+=f.pose.p*fraction;velocity+=f.v*fraction;
  }
  assert(spread>.005f&&len(center-s.home[0])<.0001f&&len(velocity-V{2,0,0})<.0001f);
  w.stop();
 }
 o.defaults();o.nodes=true;o.duration=1;o.quality=0;
 // Force all four subdivision levels once, inspect the first release,
 // then stop immediately. No 4096-piece pile is needed to test topology.
 s.make(3);s.add(0,8,0);s.set(0,palette[4].paint);
 o.detail.adaptive=0;o.detail.limit=4096;o.detail.depth=4;o.detail.minCM=3.75f;
 assert(w.begin(s,o));
 V speeds[8]={};for(auto& v:speeds)v={2,-1,.3f};
 assert(d.retire(0,w.lattice.shape[0],speeds,1));
 assert(d.live==4096&&d.deepest==4);checkMass();
 V p={};for(int k=0;k<d.used;k++)if(!d.parts[k].dead)p+=d.parts[k].v*(d.parts[k].mass/s.kg[0]);
 assert(len(p-speeds[0])<.001f);
 w.stop();
 // One cube cannot claim the full scene budget before its neighbours
 // reach their failure threshold. Check cumulative mass at mixed levels.
 s.add(2,8,0);s.add(4,8,0);s.add(6,8,0);o.detail.limit=256;
 assert(w.begin(s,o));
 for(int i=0;i<4;i++){
  assert(d.retire(i,w.lattice.shape[i],speeds,5));
  assert(d.cells[i].leaves==64);
 }
 assert(d.deepest==2&&d.live==256);checkMass();
 d.log.mark(0,.3f,{},0,.7f,0,1);
 assert(!d.log.crack(0,.25f)&&d.log.crack(0,.31f)>0);
 assert(d.log.marks[0].crackFaces==((1<<3)|(1<<5)));
 // The two lips use the same substep. A partially torn joint must
 // not show any of its later failed corners after rewinding.
 for(int axis=0;axis<3;axis++){
  int face=2*axis;
  for(int pin=0;pin<4;pin++){
   float t=.1f*(pin+1);
   d.log.losePin(0,1,axis,pin,t);
   assert(d.log.profile(0,face,t+.008f)==d.log.profile(1,face+1,t+.008f));
   assert(d.log.profile(0,face,t+.02f)==(1<<(6*(pin+1)))-1);
  }
  assert(!d.log.profile(0,face,.09f)&&!d.log.profile(1,face,.7f));
  assert(d.log.profile(1,face+1,.22f)==4095);
 }
 d.log.reset(s.n);
 assert(!d.log.profile(0,0,.8f));
 d.log.marks[0].rim[1]=.42f;
 assert(!d.log.profile(0,1,.4f)&&d.log.profile(0,1,.45f)==0xffffff);
 w.stop();
 o.detail.adaptive=1;o.detail.scan=0;o.detail.limit=128;
 assert(w.begin(s,o));
 for(int i=0;i<4;i++)assert(d.retire(i,w.lattice.shape[i],speeds,12));
 assert(d.live<=128&&d.deepest==4);checkMass();
 for(int i=0;i<4;i++)assert(d.cells[i].leaves>=8);
 w.stop();s.n=1;o.detail.limit=4096;o.detail.scan=1;
 o.detail.adaptive=1;o.detail.minCM=15;o.duration=2;o.disk=true;
 o.hz=67;o.rate=31;run();checkMass();
 assert(d.hot>0&&d.deepest==2&&d.track.diskBytes>0&&d.live>8);
 // A non-integral step/snapshot ratio must not show both generations.
 static Pose pose[MAX_N];static NodeShape shape[MAX_N];
 for(int frame=0;frame<o.frames();frame++){
  double time=double(frame)/o.rate;
  assert(w.cache.sample(time,o.rate,pose,shape)&&d.track.sample(time,o.rate));
  assert(bool(shape[0].broken&NodeShape::rubble)==bool(d.track.visible));
 }
 assert(d.track.sample(1.7,o.rate));auto sample=d.track.view[0];int count=d.track.visible;
 assert(d.track.sample(.1,o.rate)&&!d.track.visible);
 assert(d.track.sample(1.7,o.rate)&&count==d.track.visible);
 assert(!memcmp(&sample,&d.track.view[0],sizeof(sample)));
 assert(d.log.count>0);
 for(int j=1;j<d.log.count;j++)assert(d.log.cues[j-1].time<=d.log.cues[j].time);
 printf("Refinement: %d hot, %d live, %d secondary, %d cues, disk %llu bytes\n",d.hot,d.live,d.secondary,d.log.count,d.track.diskBytes);
 o.detail.limit=8;o.detail.minCM=3.75f;o.detail.scan=0;o.disk=false;run();
 assert(d.live==8&&d.blocked&&d.deepest==1);checkMass();
 o.detail.limit=64;o.detail.depth=0;run();assert(!d.live&&!d.track.frames);
 o.detail.depth=5;assert(!w.begin(s,o));o.detail.depth=2;o.detail.minCM=0;assert(!w.begin(s,o));
 // Trigger an isolated second impact on the floor, then switch it off.
 o.defaults();o.nodes=true;o.detail.scan=0;o.gravity=0;o.duration=1;
 for(int second=0;second<2;second++){
  o.detail.secondary=second;assert(w.begin(s,o));assert(d.retire(0,w.lattice.shape[0],speeds,1));
  assert(d.live==8);auto& a=d.parts[0];
  a.pose.p={-2,.16f,1};a.v={1,-16,0};a.spin={-1,0,2};
  w.lattice.shape[0].broken=NodeShape::rubble;
  assert(w.step());assert((d.secondary>0)==bool(second));checkMass();
 }
 // Simultaneous opposed contacts transfer momentum and introduce spin.
 auto a=d.parts[1],b=d.parts[2];
 a.pose.p={0,2,0};b.pose.p={.27f,2.1f,0};a.v={3,0,0};b.v={-3,0,0};a.spin=b.spin={};
 d.collide(a,b);assert(a.v.x<3&&b.v.x>-3&&len(a.v+b.v)<.001f&&len(a.spin)>0);
 // Under repeated subcritical tension the same material can soften
 // without breaking. The history switch should suppress this path.
 s.make(3);s.add(0,2,0);
 for(int fatigue=0;fatigue<2;fatigue++){
  o.detail.fatigue=fatigue;assert(w.begin(s,o));
  for(int j=0;j<8;j++)if(j&1)w.lattice.shape[0].p[j].x+=blockSide*.024f;
  for(int i=0;i<120;i++)w.lattice.finishCell(0,w.structure);
  auto& link=w.lattice.state[0].link[0];
  assert((link.damage>0)==bool(fatigue)&&!w.lattice.shape[0].broken);
 }
 // A glancing scrape should shave an edge rather than multiplying the
 // whole fragment. The remaining piece and flake preserve the same mass.
 for(int crumbs=0;crumbs<2;crumbs++){
  o.detail.crumbs=crumbs;o.detail.depth=3;
  assert(w.begin(s,o)&&d.retire(0,w.lattice.shape[0],speeds,1));
  assert(d.live==8);
  auto& worn=d.parts[0];worn.pose.p={-2,.15f,1};worn.v={14,-3,0};worn.spin={};
  w.lattice.shape[0].broken=NodeShape::rubble;
  assert(w.step());checkMass();
  assert(d.chips==crumbs&&d.live==8+crumbs);
  if(crumbs)assert(worn.dead&&d.parts[8].cornerBit&&d.parts[9].level==3);
 }
 // Contact against an attached node face transfers an opposite impulse.
 assert(w.begin(s,o));w.lattice.bounds();
 auto piece=a;piece.owner=0;piece.pose.p=s.home[0]+V{.415f,0,0};piece.v={-3,0,0};
 w.lattice.debris.touch(piece,w.lattice,w.lattice.hull[0]);V sum={};
 for(V v:w.lattice.state[0].v)sum+=v*(s.kg[0]/8);
 assert(sum.x<0&&len(sum+(piece.v-V{-3,0,0})*piece.mass)<.001f);
 // A steel contact creates a spark cue. Spatial pan is measured directly
 // on the same samples as the two host backends.
 s.make(3);s.add(0,2,0);s.add(1,2,0);s.set(0,palette[3].paint);s.set(1,palette[3].paint);
 assert(w.begin(s,o));
 for(int k=0;k<8;k++){
  w.lattice.shape[1].p[k].x-=.012f;
  w.lattice.state[1].v[k].x=-3;
  for(int i=0;i<2;i++)w.lattice.state[i].old[k]=w.lattice.shape[i].p[k];
 }
 w.lattice.contacts();assert(d.log.count>0&&d.log.cues[0].type==SPARK);
 short pcm[ImpactAudio::chunk*2],same[ImpactAudio::chunk*2];
 auto render=[&](short* buffer){ImpactAudio::mix(buffer,ImpactAudio::chunk,d.log,0,1,{-5,1,0},{1,0,0});};
 render(pcm);render(same);assert(!memcmp(pcm,same,sizeof(pcm)));
 int l=0,r=0;for(int k=0;k<ImpactAudio::chunk;k++){l+=abs(int(pcm[2*k]));r+=abs(int(pcm[2*k+1]));}
 assert(r>l&&r>0);
 assert(fatigueStep(.2f,0,.7f,.01f)==0&&fatigueStep(.92f,.65f,.7f,.01f)>fatigueStep(.92f,0,.7f,.01f));
 printf("L4, limit, mass, spin, second impact, rewind, sparks, stereo %d / %d PASS\n",l,r);w.stop();
}
