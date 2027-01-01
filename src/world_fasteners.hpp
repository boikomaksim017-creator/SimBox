#pragma once
// Part of Connections. Gameplay interaction envelopes, not design values.
// Each row gives relative pull-out, compression and shear capacity plus
// an effective bending arm in metres for a single point attachment.
// For mortar, adhesive and monolithic seams, the arm scales with patch size.
struct FastenerResponse {float pull,push,slide,arm;};
static FastenerResponse fastenerResponse(int kind){
 static constexpr FastenerResponse laws[]={
  {1,1,1,.30f},           // original weld uses its original pitch-based rule
  {.18f,4,.45f,.17f},     // mortar
  {.45f,2,1,.18f},        // glue
  {.28f,2,1,.012f},       // nail
  {.70f,2,1,.022f},       // screw
  {1,2,.80f,.04f},        // bolt
  {1,1,1,.075f},          // revolute pin, no axial couple
  {1,1,1,.05f},           // spherical joint, no couples
  {1,1,.75f,.08f},        // weld seam
  {.55f,1.5f,1,.03f},     // rivet
  {1,3,.65f,.06f},        // anchor
  {.12f,3,1,.075f},       // tenon
  {.85f,2,.85f,.18f},     // flange
  {.65f,2,1,.12f},        // splice plate
  {1,1,.6f,.035f},        // reinforcing bar
  {1,3,1,.29f}            // cast joint
 };
 static_assert(sizeof(laws)/sizeof(laws[0])==ROPE);
 return laws[kind];
}
float fastenerLoad(int k,Connection c,Degrees impulse,float unit,float h)const{
 if(tetherJoint(c.kind))return len(impulse.x)*(unit*.001f/h);
 auto f=fastenerResponse(c.kind);
 V n=seam[k].normal;
 float axial=dot(impulse.x,n);
 V tangential=impulse.x-n*axial;
 float pull=axial/(axial>=0?f.pull:f.push);
 float arm=surfaceJoint(c.kind)?f.arm*root(maxv(1.e-10f,seam[k].area)):f.arm/unit;
 return root(pull*pull+dot(tangential,tangential)/(f.slide*f.slide)+
             dot(impulse.r,impulse.r)/(arm*arm))*(unit*.001f/h);
}
