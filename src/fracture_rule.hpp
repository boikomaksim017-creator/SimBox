#pragma once
#include "base.hpp"

// Effective game laws for the detailed rigid model. Geometry determines
// the load path. The material determines which part of that load causes
// irreversible damage. The section solver supplies forces and moments.
struct FractureRule {
 int shape,material,axis;
 float flange,web,slender;
 static FractureRule of(const Paint& p){
  auto m=p.member;int a=m.kind?m.axis():p.span.y>p.span.x?2:1;
  if(!m.kind&&p.span.z>component(p.span,a))a=3;
  float u=component(p.span,m.kind?m.u:a%3+1);
  float v=component(p.span,m.kind?m.v:(a+1)%3+1);
  float w=m.wall,skin=maxv(.0001f,w);
  return {m.kind,p.surface.kind,a,clamp(u/skin,1.f,80.f),clamp(v/skin,1.f,80.f),
          clamp(component(p.span,a)/maxv(.001f,minv(u,v)),.1f,40.f)};
 }
 // Convert local axial, bending, shear and twisting stress into one
 // dimensionless failure index. A unit value initiates overstress.
 float stress(float axial,float bend,float slide,float twist,const MaterialLaw& m)const{
  float pull=maxv(0.f,axial),push=maxv(0.f,-axial);
  float narrow=clamp((web-2)*.018f,0.f,.85f);
  float lip=clamp((flange-2)*.021f,0.f,.85f);
  switch(shape){
   case PLAIN: break;
   case BEAM: slide*=1.5f;break; // rectangular peak shear
   case COLUMN: push*=1+minv(.65f,.004f*slender*slender);break;
   case SLAB: slide*=1.2f;twist*=.72f;break;
   case I_BEAM: slide*=1+narrow;push*=1+.32f*lip;break;
   case CHANNEL: twist*=1+lip;slide*=1+.5f*narrow;break;
   case ANGLE: twist*=1+maxv(lip,narrow);bend*=1+.25f*(lip+narrow);break;
   case TEE: slide*=1+.65f*narrow;bend*=1+.45f*lip;break;
   case TUBE: push*=1+maxv(lip,narrow);bend*=1+.22f*minv(lip,narrow);break;
  }
  float tension=maxv(0.f,pull-push+bend)/m.tension;
  float crushing=maxv(0.f,push-pull+bend)/m.compression;
  float shear=(slide+twist)/m.shear;
  float normal=maxv(tension,crushing);
  switch(material){
   case 0:return root(normal*normal+shear*shear); // concrete
   case 1:return maxv(crushing,tension+.84f*shear); // brick cleavage
   case 2:return maxv(normal,1.32f*shear+.24f*tension); // fibre sliding
   case 3:return root(normal*normal+shear*shear); // plastic flow in Section
   case 4:case 8:return maxv(crushing,.5f*tension+root(.25f*tension*tension+shear*shear));
   case 5:return root(tension*tension+shear*shear); // stretch and tear
   case 6:return maxv(normal,shear); // cleavage on a dominant plane
   case 7:return maxv(crushing,tension+.58f*shear);
  }
  return normal;
 }
 // Relative susceptibility to an impact at a specific point. For open
 // profiles a free lip bends more easily than a supported web.
 float exposure(const Paint& p,V arm,V normal)const{
  auto m=p.member;
  float end=ab(component(normal,axis)),side=1-end;
  if(shape==PLAIN)return material==2?1+.45f*side:1;
  if(shape==SLAB)return 1;
  if(shape==BEAM)return .78f+.52f*side;
  if(shape==COLUMN)return .86f+.32f*side+.20f*end*minv(1.f,slender/8);
  V point=arm+p.profile().centroid;
  float x=clamp(2*dot(point,directionOf(m.u))/component(p.span,m.u),-1.f,1.f);
  float y=clamp(2*dot(point,directionOf(m.v))/component(p.span,m.v),-1.f,1.f);
  float weak=0;
  switch(shape){
   case I_BEAM:weak=ab(x*y)+.35f*(1-ab(y));break;
   case CHANNEL:weak=(1+x)*.5f*ab(y)+.25f*(1-ab(y));break;
   case ANGLE:weak=maxv(x,y)*.5f+.5f;break;
   case TEE:weak=maxv(ab(x)*maxv(y,0.f),.5f*(1-y));break;
   case TUBE:weak=1-minv(ab(x),ab(y));break;
  }
  return .84f+side*(.21f+weak*minv(.95f,.028f*maxv(web,flange)));
 }
 bool ductile()const{return material==3||material==5;}
 float refinement()const{
  constexpr float factors[]={1.f,.77f,.52f,0,1,0,.64f,1.16f,1};
  return factors[material];
 }
};
