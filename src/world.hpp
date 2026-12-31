#pragma once
#include "world_flex.hpp"

// Quasi-static load model for the axis-aligned masonry in the editor.
// Each node carries its own weight. The horizontal sweeps integrate
// shear and bending moment along the deck. No scene IDs enter the solver.
struct Masonry {
 static constexpr int bins=96;
 int neighbor[MAX_N][6], cell[MAX_N][3];float degree[MAX_N];
 bool seen[MAX_N];
 int queue[MAX_N];
 Footprint bearing;
 int upper[MAX_N],flexIds[MAX_N];
 ElasticSection best;
 bool marked[MAX_N];

 struct Cut {
  int axis,section;
  float ratio;
  V pivot;
 };
 struct Slice {
  float mass,links;int feet;
  float low,high,first,second;
  V pivot;
  void addFace(float ordinate,V center,float capacity) {
   if(!links)low=high=ordinate;
   low=minv(low,ordinate);high=maxv(high,ordinate);
   first+=capacity*ordinate;
   second+=capacity*(ordinate*ordinate+1.f/12.f);
   pivot+=center*capacity;
   links+=capacity;
  }
  float modulus()const{
   // Discrete second moment of area divided by the outer fibre distance.
   float mean=first/links;
   return (second-mean*first)/(.5f+maxv(high-mean,mean-low));
  }
 };
 static float cohesion(const Scene& scene,int i,int j){
  return minv(scene.surface[i].bond,scene.surface[j].bond);
 }
 static float capacity(const Scene& scene,int i,int j){
  return cohesion(scene,i,j)*minv(scene.surface[i].hardness,scene.surface[j].hardness);
 }
 void build(const Scene& scene){
  memset(neighbor,255,sizeof(neighbor));
  memset(degree,0,sizeof(degree));
  for(int i=0;i<scene.n;i++){
   V p=scene.home[i];
   cell[i][0]=fl(p.x/pitch+48.25f);
   cell[i][1]=fl(p.y/pitch+.01f);
   cell[i][2]=fl(p.z/pitch+48.25f);
   for(int j=0;j<i;j++){
    V d=p-scene.home[j];if(dot(d,d)>.362f)continue;
    float joint=cohesion(scene,i,j);if(joint<=0)continue;
    int a=ab(d.x)>.3f?0:ab(d.y)>.3f?1:2;
    // Even slots point toward the next (+) cell, odd slots toward (-).
    // The section indexed by c is the face between c and c+1.
    int side=2*a+(cell[j][a]<cell[i][a]);
    neighbor[i][side]=j;neighbor[j][side^1]=i;
    degree[i]+=joint;degree[j]+=joint;
   }
  }
 }

 template<class Bodies>
 int collect(int start,const Bodies& body,int& feet){
  int count=1;seen[start]=true;queue[0]=start;feet=0;
  for(int h=0;h<count;h++){
   int i=queue[h];if(cell[i][1]==0)++feet;
   for(int j:neighbor[i])if(j>=0&&!seen[j]&&!body[j].live){
    queue[count++]=j;seen[j]=true;
   }
  }
  return count;
 }
 // Reduce each supported component to its most highly stressed course.
 // Evaluate every independent island above a horizontal cut before choosing.
 template<class Bodies>
 void assessFlex(const Scene& scene,const Bodies& body,int size,MassProperties mass,int level,const Options& opt){
  if(!level||size<2)return;
  ElasticSection section={};
  auto supports=[&](int i){
   int b=neighbor[i][3];return cell[i][1]==level&&b>=0&&!body[b].live;
  };
  auto weightOf=[&](int i){return capacity(scene,i,neighbor[i][3]);};
  MassProperties contact={};
  for(int j=0;j<size;j++){
   int i=upper[j];if(supports(i))contact.add(scene.home[i],weightOf(i));
  }
  if(contact.kg<=0)return;
  section.level=level;section.count=size;section.area=float(contact.kg);
  section.pivot=contact.center();section.pivot.y=level*pitch;
  section.cm=mass.center();section.mass=float(mass.kg);
  section.restMargin=bearing.evaluate(mass,level).margin;
  for(int j=0;j<size;j++){
   int i=upper[j];V d=scene.home[i]-section.pivot;
   if(supports(i))section.faces.add(weightOf(i),d,section.localArea);
   section.inertia.add(scene.kg[i],d,d.y*d.y+2*section.localArea);
  }
  float weight=section.mass*opt.gravity;
  V slope=section.faces.solve(bendMoment(section.cm-section.pivot,{0,-weight,0}));
  for(int j=0;j<size;j++){
   int i=upper[j];if(!supports(i))continue;
   float demand=section.demand(scene.home[i]-section.pivot,slope,weight/section.area,opt.strength);
   section.load=maxv(section.load,demand);
  }
  // Prefer the greatest bending demand. The small compliance term breaks
  // ties for symmetric impacts (including zero gravity).
  section.score=section.load+.00001f*section.mass/(blockKg*section.area);
  if(section.score>best.score){
   best=section;memcpy(flexIds,upper,size*sizeof(int));
  }
 }
 // Test the footprint at ground level and at every horizontal interface.
 // Separate islands above a cut cannot borrow one another's support area.
 template<class Bodies>
 int unsupported(const Scene& scene,const Bodies& body,int count,Balance& result,const Options* settings=nullptr){
  best={};
  int highest=0;
  for(int k=0;k<count;k++)highest=maxv(highest,cell[queue[k]][1]);
  for(int level=0;level<=highest;level++){
   for(int k=0;k<count;k++)marked[queue[k]]=false;
   for(int k=0;k<count;k++){
    int seed=queue[k];
    if(marked[seed]||cell[seed][1]<level)continue;
    int size=1;
    upper[0]=seed;marked[seed]=true;
    MassProperties mass={},actual={};bearing.reset();
    for(int h=0;h<size;h++){
     int i=upper[h];V p=scene.home[i];
     mass.add(p,scene.kg[i]);
     actual.add({body[i].x,body[i].y,body[i].z},scene.kg[i]);
     int below=neighbor[i][3];
     if(cell[i][1]==level&&(level==0||(below>=0&&!body[below].live)))
      bearing.support(cell[i][0],p);
     for(int j:neighbor[i])if(j>=0&&!body[j].live&&!marked[j]&&cell[j][1]>=level){
      marked[j]=true;upper[size++]=j;
     }
    }
    bearing.finish(level*pitch);
    Balance b=bearing.evaluate(actual,level);
    if(b.unstable()&&(!settings||settings->gravity>0)){result=b;return size;}
    if(settings)assessFlex(scene,body,size,mass,level,*settings);
   }
  }
  return 0;
 }
 template<class Bodies>
 Cut weakest(const Scene& scene,const Bodies& body,int count,const Options& opt){
  Cut result={-1,0,1,{}};
  if(count<2||opt.gravity<=0)return result;
  const float load=opt.gravity/9.81f;
  for(int pass=0;pass<3;++pass){
   int a=pass==0?0:pass==1?2:1;
   Slice rows[bins]={};
   int lo=bins,hi=0;
   for(int k=0;k<count;k++){
    int i=queue[k],c=cell[i][a];
    lo=minv(lo,c);hi=maxv(hi,c);
    rows[c].mass+=scene.kg[i]/blockKg;
    if(cell[i][1]==0)rows[c].feet++;
    int j=neighbor[i][2*a];
    if(j>=0&&!body[j].live){
     float joint=capacity(scene,i,j);
     rows[c].addFace(float(cell[i][1]),(scene.home[i]+scene.home[j])*.5f,joint);
    }
   }
   auto assess=[&](int section,float moment,float shear){
    Slice& r=rows[section];if(!r.links)return;
    // Calibrated game material, in units of one block weight and one pitch.
    float bending=a==1?0.f:ab(moment)/(47.f*maxv(.01f,r.modulus()));
    float stress=load*(bending+ab(shear)/((a==1?110.f:90.f)*r.links))/opt.strength;
    if(stress>result.ratio)result={a,section,stress,r.pivot*(1.f/r.links)};
   };
   if(a==1){
    // Compression through the surviving part of each horizontal joint.
    float above=0;
    for(int y=hi;y>lo;y--){above+=rows[y].mass;assess(y-1,0,float(above));}
    continue;
   }
   for(int x=lo;x<=hi;){
    if(rows[x].feet){x++;continue;}
    int l=x-1;
    while(x<=hi&&!rows[x].feet)++x;
    int r=x;
    // Between two supports solve the reactions from static equilibrium.
    // On a free end the root carries the whole overhanging weight.
    float reaction=0,weight=0;
    for(int j=l+1;j<r;j++){
     weight+=rows[j].mass;
     reaction+=float(r-j)*rows[j].mass;
    }
    reaction=l<lo?0.f:(r>hi?weight:reaction/(r-l));
    float shear=reaction,moment=0;
    if(r>hi)for(int j=l+1;j<r;j++)moment-=float(j-l)*rows[j].mass;
    for(int j=l;j<r;j++){
     if(j>=lo&&j<hi)assess(j,moment+.5f*shear,shear);
     moment+=shear;
     if(j+1<r)shear-=rows[j+1].mass;
    }
   }
  }
  return result;
 }
 void split(int count,Cut cut){
  int side=2*cut.axis;
  for(int k=0;k<count;k++){
   int i=queue[k];
   if(cell[i][cut.axis]!=cut.section)continue;
   int j=neighbor[i][side];
   if(j>=0){neighbor[i][side]=-1;neighbor[j][side+1]=-1;}
  }
 }
};
