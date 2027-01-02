#pragma once
// Effective, small-strain game presets. SI throughout: Pa, dimensionless nu.
// Strength is a multiplier relative to that material's original paint.
// Stiffness is independent of the strength and joint-break sliders.
struct MaterialLaw {
 float E,nu,tension,compression,shear,yield;
 float G()const{return E/(2.f*(1.f+nu));}
 // Axial stress is positive in tension. Bend is the magnitude of the
 // extreme-fibre contribution, including both axes. Test BOTH faces.
 float utilization(float axial,float bend,float slide)const{
  float a=maxv((axial+bend)/tension,(bend-axial)/compression);
  float b=slide/shear;
  return root(a*a+b*b);
 }
 void scaleLimits(float f){tension*=f;compression*=f;shear*=f;yield*=f;}
};
constexpr MaterialLaw materialsSI[]={
 // E       nu     pull     crush    shear    yield
 {31.e9f,   .20f,  2.6e6f, 25.e6f,  3.e6f,   0},       // concrete
 {3.98e9f,  .15f,   .7e6f,  7.e6f,  1.e6f,   0},       // fired brick
 {11.e9f,   .35f, 14.5e6f, 21.e6f,  4.e6f,   0},       // softwood, effective isotropic
 {210.e9f,  .30f, 360.e6f,360.e6f,208.e6f,235.e6f},   // mild steel
 {72.e9f,   .22f,  40.e6f,700.e6f, 35.e6f,   0},       // annealed glass
 {3.e6f,    .49f,  15.e6f, 20.e6f,  5.e6f,   0},       // soft rubber, initial tangent
 {53.6e9f,  .17f,15.7e6f,195.5e6f,20.e6f,   0},       // granite
 {10.e9f,   .30f, 1.5e6f,  10.e6f,1.5e6f,   0},       // cold fresh-water ice
 {72.e9f,   .22f, 120.e6f,700.e6f, 75.e6f,   0}        // thermally tempered glass
};
static_assert(sizeof(materialsSI)/sizeof(MaterialLaw)==materialCount);
inline MaterialLaw materialLaw(Surface s){
 int i=clamp(s.kind,0,materialCount-1);
 auto m=materialsSI[i];
 m.scaleLimits(s.hardness/palette[i].paint.surface.hardness);
 return m;
}
// Two half-lengths in series. A mixed seam cannot outlast its weaker
// side. Bond is relative to the original recipe, including for steel.
inline MaterialLaw faceLaw(Surface a,Surface b){
 auto x=materialLaw(a),y=materialLaw(b);
 float e=2/(1/x.E+1/y.E),g=2/(1/x.G()+1/y.G());
 MaterialLaw m={e,e/(2*g)-1,minv(x.tension,y.tension),minv(x.compression,y.compression),
                minv(x.shear,y.shear),minv(x.yield,y.yield)};
 float joint=minv(a.bond/palette[a.kind].paint.surface.bond,b.bond/palette[b.kind].paint.surface.bond);
 m.scaleLimits(joint);
 return m;
}
// Rate-limited steel plastic hinge. Only irreversible bending is modelled.
// Advance once per accepted step, never inside solver iterations.
inline void plasticBend(V& set,V moment,float stress,float yield,float dt){
 if(yield<=0||stress<=yield)return;
 float amount=minv(1.f,(stress-yield)/yield)*dt;
 set+=unit(moment)*amount;
 float angle=len(set);
 if(angle>.35f)set=set*(.35f/angle);
}
inline float accumulateDamage(float damage,float ratio,float h){
 return minv(1.f,damage+h*maxv(0.f,ratio-1)/.055f);
}
