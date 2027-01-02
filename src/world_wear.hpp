#pragma once
// Part of Connections. Game parameters, not hardware ratings.
struct Wear {
 V slip;                         // permanent offset in A's local units
 float elongation,low,high,valley;      // strain and fatigue turning points
 float angle,peakStop;           // unwrapped twist (rad), moment (Nm)
 double stopAt;
 int cause;                      // 1 hardware, 2 seat, 3 cyclic, 4 creep
 bool unloading,changing;
} wear[MAX_CONNECTIONS];
// Dimensionless load ratios used by the pull-out test, including shear.
float seatRatio[MAX_CONNECTIONS],seatPeak[MAX_CONNECTIONS];
struct Seat {float capacity;bool creeps;} seatLaw[MAX_CONNECTIONS];
static Seat substrate(const Scene& s,Connection c,float area,float unitScale){
 // A finite washer footprint bounds the effective area of a point.
 // The tether's two end fittings are approximated by a 10 x 10 cm pad.
 float patch=area*unitScale*unitScale;
 if(tetherJoint(c.kind))patch=.01f;
 else if(pointJoint(c.kind)){
  float radius=fastenerResponse(c.kind).arm;
  patch=minv(patch,4*radius*radius);
 }
 auto a=s.surface[c.a],b=s.surface[c.b];
 auto porous=[](int m){return m==0||m==1||m==2||m==5||m==7;};
 float stress=minv(materialLaw(a).tension,materialLaw(b).tension);
 return {maxv(.001f,patch*stress*.001f),porous(a.kind)||porous(b.kind)};
}
static float seatStiffness(int kind){
 constexpr float k[]={300,80,40,12,30,90,45,50,180,60,110,24,150,90,120,300};
 return k[kind]*1.e6f;
}
static constexpr float rad=.01745329252f;
float twist(const Scene& s,const Pose* p,Connection c,float previous)const{
 Q change=spin(unturn(delta(p,c.a)),delta(p,c.b));
 V pin=rotate(s.rotation(c.a),directionOf(c.axis));
 float t=dot(pin,V{change.x,change.y,change.z});
 double a=2*atan2(double(t),double(change.w));
 const double turn=6.283185307179586;
 return float(a-turn*floor((a-previous)/turn+.5));
}
// Peak-to-valley counter with 2.5% hysteresis. An excursion ends at
// its original level or on the next reversal above an elevated valley.
static float cycle(Wear& w,float ratio,int rate){
 if(!w.unloading){
  if(ratio<w.low)w.low=ratio;
  w.high=maxv(w.high,ratio);
  if(w.high-ratio<=.025f)return 0;
  w.unloading=true;w.valley=ratio;
 }
 w.valley=minv(w.valley,ratio);
 if(w.valley>w.low+.025f&&ratio<=w.valley+.025f)return 0;
 float range=maxv(0.f,w.high-maxv(w.low,w.valley)-.4f);
 w.low=w.valley;w.high=ratio;w.unloading=false;
 return range*range*range*rate*.001f;
}
static float toughness(int kind){
 if(kind==GLUE||kind==MORTAR||kind==MONOLITH)return .025f;
 if(kind==BUNGEE)return .16f;
 if(kind==ROPE||kind==TENON)return .09f;
 return .055f;
}
struct Assessment {float damage;int cause;};
Assessment assess(int k,Connection c,const Options& opt,float h,bool commit){
 using W=WearSettings;
 auto mode=opt.wear;
 float d=damage[k],ratio=demand[k]/c.limit;
 if(!mode.progressive())return ratio>1?Assessment{1,1}:Assessment{};
 Wear w=wear[k];w.changing=false;
 float foundation=0;
 const auto& q=impulse[k];
 if(mode.flags&W::BASE){
  // Ignore compression into a face for pull-out. Tangential and
  // tensile forces act on the weaker of the two attachment materials.
  V force=q.x;
  if(!tetherJoint(c.kind)){
   V n=seam[k].normal;
   force=force-n*minv(0.f,dot(force,n));
  }
  foundation=len(force)*opt.unitScale*.001f/(h*seatLaw[k].capacity);
 }
 if(!commit){
  seatRatio[k]=foundation;
  seatPeak[k]=maxv(seatPeak[k],foundation);
 }
 int cause=foundation>ratio?2:1;
 float u=maxv(ratio,foundation);
 if(u<=.4f&&w.high<=.4f&&!w.unloading){
  if(commit){wear[k].changing=false;wear[k].low=minv(w.low,u);}
  return {d,cause};
 }
 if(u>=2.5f)return {1,cause};
 if(u>1)d+=h*(u-1)/(cause==2?.04f:toughness(c.kind));
 if(d<1&&(mode.flags&W::FATIGUE)){
  d+=cycle(w,u,mode.rate);
  if(d>=1)cause=3;
 }
 bool cord=c.kind==ROPE||c.kind==BUNGEE;
 float creep=(mode.flags&W::CREEP)?maxv(0.f,maxv(cord||c.kind==GLUE||c.kind==MORTAR?ratio:0.f,
                seatLaw[k].creeps?foundation:0.f)-.9f):0.f;
 if(d<1&&creep>0){
  d+=h*mode.rate*creep*.01f;
  if(d>=1)cause=4;
 }
 if(commit){
  float set=(mode.flags&W::PLASTIC)?h*maxv(0.f,u-.95f):0;
  float drift=h*mode.rate*creep*.001f;
  w.changing=d>damage[k]||set>0||drift>0;
  if(set+drift>0){
   if(tetherJoint(c.kind))w.elongation=minv(.35f,w.elongation+set*.1f+drift);
   else{
    // q acts on A. The seat moves towards B. The free hinge axis
    // must not acquire a permanent angular constraint.
    w.slip+=unit(q.x)*((set*.008f+drift)/opt.unitScale);
    if(len(w.slip)*opt.unitScale>.025f)w.slip=unit(w.slip)*(.025f/opt.unitScale);
    V m=q.r;
    if(c.kind==HINGE)m=m-directionOf(c.axis)*component(m,c.axis);
    if(c.kind!=BALL_JOINT&&dot(m,m)>1.e-14f){
     plastic[k]+=unit(m)*(set*.6f);
     if(len(plastic[k])>.35f)plastic[k]=unit(plastic[k])*.35f;
    }
   }
  }
  wear[k]=w;
 }
 return {minv(1.f,d),cause};
}
