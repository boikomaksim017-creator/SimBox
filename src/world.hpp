#pragma once
#include "base.hpp"

// Quasi-static load model for the axis-aligned masonry in the editor.
// Each node carries one block's weight. The horizontal sweeps integrate
// shear and bending moment along the deck. No scene IDs enter the solver.
struct Masonry {
 static constexpr int bins=96;
 int neighbor[MAX_N][6], cell[MAX_N][3], degree[MAX_N];
 bool seen[MAX_N];
 int queue[MAX_N];

 struct Cut {
  int axis,section;
  float ratio;
  V pivot;
 };
 struct Slice {
  int mass,feet,links;
  float low,high,first,second;
  V pivot;
  void addFace(float ordinate,V center) {
   if(!links)low=high=ordinate;
   low=minv(low,ordinate);high=maxv(high,ordinate);
   first+=ordinate;
   second+=ordinate*ordinate+1.f/12.f;
   pivot+=center;
   ++links;
  }
  float modulus()const{
   // Discrete second moment of area divided by the outer fibre distance.
   float mean=first/links;
   return (second-mean*first)/(.5f+maxv(high-mean,mean-low));
  }
 };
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
    int a=ab(d.x)>.3f?0:ab(d.y)>.3f?1:2;
    int side=2*a+(cell[i][a]<cell[j][a]);
    neighbor[i][side]=j;neighbor[j][side^1]=i;
    ++degree[i];++degree[j];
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
    rows[c].mass++;
    if(cell[i][1]==0)rows[c].feet++;
    int j=neighbor[i][2*a];
    if(j>=0&&!body[j].live){
     rows[c].addFace(float(cell[i][1]),(scene.home[i]+scene.home[j])*.5f);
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
    int above=0;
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
