#pragma once

// Opposite end planes in stock coordinates. Transverse coordinates t give
// the two axial limits -L/2 + lo.t, L/2 + hi.t. Their mean distance stays
// L, so the existing area * centreline length volume remains exact.
struct Mitre {
 V lo,hi;
 bool any()const{return lo.x||lo.y||lo.z||hi.x||hi.y||hi.z;}
 bool same(Mitre b)const{
  return lo.x==b.lo.x&&lo.y==b.lo.y&&lo.z==b.lo.z&&hi.x==b.hi.x&&hi.y==b.hi.y&&hi.z==b.hi.z;
 }
 void yaw(int along){
  auto turn=[](V v){return V{-v.z,v.y,v.x};};
  V a=turn(lo),b=turn(hi);
  if(along==3){lo=b*(-1);hi=a*(-1);}else{lo=a;hi=b;}
 }
 static float extent(V slope,V span){
  return .5f*(ab(slope.x)*span.x+ab(slope.y)*span.y+ab(slope.z)*span.z);
 }
 bool valid(Member m,V span)const{
  int a=m.axis();
  return m.kind==BEAM&&component(lo,a)==0&&component(hi,a)==0&&
   dot(lo,lo)<=100&&dot(hi,hi)<=100&&
   component(span,a)-extent(hi-lo,span)>=-.000001f&&
   component(span,a)+extent(lo,span)+extent(hi,span)<=80*pitch;
 }
 // Integrate the midpoint and the thickness over the rectangular section.
 V centroid(int a,V size)const{
  float l=component(size,a);V d=hi-lo;
  V offset={d.x*size.x*size.x,d.y*size.y*size.y,d.z*size.z*size.z};
  return (offset+directionOf(a)*(.5f*dot(offset,lo+hi)))*(1.f/(12*l));
 }
 // Exact I / mass at the centroid. Integrate along the stock axis first.
 // Odd powers of either transverse coordinate vanish on the rectangle.
 // With axial coordinate x and transverse t, E[xt] = (lo+hi) E[t²] / 2.
 void tensor(int a,V span,V& diag,V& off)const{
  V axis=directionOf(a),c=centroid(a,span);
  V v=V{span.x*span.x,span.y*span.y,span.z*span.z}*(1.f/12);
  V mixed={(lo.x+hi.x)*v.x,(lo.y+hi.y)*v.y,(lo.z+hi.z)*v.z};
  V slopes={lo.x*lo.x+hi.x*hi.x,lo.y*lo.y+hi.y*hi.y,lo.z*lo.z+hi.z*hi.z};
  v+=axis*(.5f*dot(v,slopes));
  v=v-V{c.x*c.x,c.y*c.y,c.z*c.z};
  diag={v.y+v.z,v.x+v.z,v.x+v.y};
  off={c.x*c.y-.5f*(axis.x*mixed.y+axis.y*mixed.x),
       c.x*c.z-.5f*(axis.x*mixed.z+axis.z*mixed.x),
       c.y*c.z-.5f*(axis.y*mixed.z+axis.z*mixed.y)};
 }
};
