#pragma once

// Draw a slack span as a hanging curve with the unloaded arc length.
// Drop a vertical span slightly to one side to avoid a doubled line.
// Excess length reaching the floor curls sideways instead of vanishing
// below it. A taut or stretched span always goes straight between pins.
struct TetherCurve {
 V a,b,drop,side;
 float floorY;
 static constexpr int steps=24;
 V at(float t)const{
  V p=a*(1-t)+b*t+drop*(4*t*(1-t));
  if(p.y<floorY){p+=side*(floorY-p.y);p.y=floorY;}
  return p;
 }
 TetherCurve(V start,V end,float length):a(start),b(end),drop{},side{1,0,0}{
  floorY=minv(.015f,minv(a.y,b.y));
  V d=b-a,h={d.z,0,-d.x};float span=len(d);
  if(length<=span+1.e-5f)return;
  float flat=len(h);
  if(flat>1.e-5f)side=h*(1.f/flat);
  // At a vertical hanger a pure downward deflection doubles back
  // through the suspended weight. Keep the loop outside its top face.
  // Use a stable world direction as the horizontal separation crosses 0.
  float vertical=maxv(0.f,1.f-flat/maxv(.34f*span,.0001f));
  V down=unit(V{5.f*vertical*vertical,-1,0});
  float lo=0,hi=length;
  for(int iteration=0;iteration<14;iteration++){
   float sag=(lo+hi)*.5f;
   drop=down*sag;
   V p=a;float arc=0;
   for(int k=1;k<=steps;k++){
    V q=at(k/float(steps));arc+=len(q-p);p=q;
   }
   if(arc<length)lo=sag;else hi=sag;
  }
 }
};

// Both the diagnostics and the opaque meshes use material anchors. This
// also works for an expanded member whose original face has been split.
struct FastenerPose {
 V a,b,home,normal;
 Q turn;
 float length;
 bool get(const Scene& scene,const Pose* pose,int k,const Connections* links){
  auto c=scene.joints[k];
  if(c.a<0||c.a>=scene.n||c.b<0||c.b>=scene.n)return false;
  turn=spin(pose[c.a].q,unturn(scene.rotation(c.a)));
  Q other=spin(pose[c.b].q,unturn(scene.rotation(c.b)));
  if(links){
   auto& f=links->seam[k];
   home=scene.center(c.a)+f.arm;normal=rotate(scene.rotation(c.a),f.normal);
   a=pose[c.a].p+rotate(turn,f.arm);
   b=pose[c.b].p+rotate(other,f.other);
   length=f.length;
  }else{
   V end;
   if(tetherJoint(c.kind)){
    if(!tetherEnds(scene,c,home,end))return false;
    length=len(end-home)*(1.f+.01f*c.axis);
   }else{
    JointSite site;
    if(!jointSite(scene,c,site))return false;
    home=end=site.point;normal=site.normal;length=0;
   }
   a=pose[c.a].p+rotate(turn,home-scene.center(c.a));
   b=pose[c.b].p+rotate(other,end-scene.center(c.b));
  }
  return true;
 }
};

// Stream geometry in bounded batches. The floor, solids, hardware and
// transparent materials share a depth buffer in both screen and AVI views.
struct FastenerVisuals {
 static constexpr int batch=1024;
 Instance rods[batch],plates[batch];
 int tubes,boxes,visible;
 static constexpr u32 steel=0x5c7284,dark=0x263440,bright=0xbfcbd0,bronze=0xb78043;
 static void flush(Instance* data,int& size,int vertices){
  if(!size)return;
  glBufferData(0x8892,sizeof(Instance)*size,data,0x88e0);
  glDrawArraysInstanced(4,0,vertices,size);size=0;
 }
 static Q color(u32 c){return {(c>>16)/255.f,((c>>8)&255)/255.f,(c&255)/255.f,1};}
 void rod(V a,V b,float r,u32 rgb,int material=3,float path=-1){
  V d=b-a;float span=len(d);
  if(span<1.e-6f)return;
  if(tubes==batch)flush(rods,tubes,96);
  V dir=d*(1/span),u=unit(cross(dir,ab(dir.z)<.9f?V{0,0,1}:V{1,0,0}));
  auto& v=rods[tubes++];v={};v.pose.p=(a+b)*.5f;
  v.mode=float(material);v.shade=1;v.detail={0,0,5,path>=0?1.f:0.f};
  v.nodes[0]=d*.5f;v.nodes[1]=u*r;v.nodes[2]=cross(dir,u)*r;
  v.nodes[3]={path/r,span/(2*r),0};v.tint=color(rgb);
 }
 void plate(V center,V x,V y,V z,u32 rgb,int material=3){
  if(boxes==batch)flush(plates,boxes,36);
  auto& v=plates[boxes++];v={};v.half=-1.f;v.shade=1;v.mode=float(material);
  v.detail.z=1;v.tint=color(rgb);
  for(int j=0;j<8;j++)v.nodes[j]=center+x*(j&1?1.f:-1.f)+y*(j&2?1.f:-1.f)+z*(j&4?1.f:-1.f);
 }
 void span(const FastenerPose& f,int kind,float size){
  TetherCurve line(f.a,f.b,f.length);
  int steps=dot(line.drop,line.drop)>0?TetherCurve::steps:1;
  float r=(kind==STEEL_CABLE?.016f:kind==BUNGEE?.020f:.023f)*size;
  if(kind==BUNGEE&&f.length>0)r*=root(minv(1.f,f.length/maxv(.0001f,len(f.b-f.a))));
  u32 rgb=kind==STEEL_CABLE?0x758594:kind==BUNGEE?0xe44621:0xc38a43;
  V p=f.a;float path=0;
  for(int j=1;j<=steps;j++){
   V q=line.at(j/float(steps)),axis=unit(q-p);
   // A slight overlap closes the outside of each bend.
   float overlap=steps==1?0.f:.13f*r;
   rod(p-axis*overlap,q+axis*overlap,r,rgb,kind==STEEL_CABLE?3:0,path);
   path+=len(q-p);p=q;
  }
  for(int i=0;i<2;i++){
   V end=i?f.b:f.a;
   V dir=unit(line.at(i?.96f:.04f)-end);
   float grip=minv(r,f.length*.07f);
   rod(end-dir*grip,end+dir*grip,2.4f*grip,dark);
   rod(end+dir*grip,end+dir*(grip*3.8f),1.74f*grip,steel);
   rod(end+dir*(grip*3.8f),end+dir*(grip*4.5f),1.87f*grip,bright);
  }
 }
 // Trace a ray within the contact plane to the edge of the overlap.
 // Above a beam the smaller bearing face can end inside the larger one.
 struct Bed {
  MitreHull body[2];
  Bed(const Scene& s,Connection c){
   for(int j=0;j<2;j++){
    int i=j?c.b:c.a;
    Paint p=s.paint(i);
    body[j]=MitreHull::box(p,{p.stock(s.home[i]),s.halfSize(i)});
   }
  }
  float reach(V start,V dir)const{
   float reach=1.e6f;
   for(auto& h:body)for(int j=0;j<6;j++){
    float toward=dot(h.normal[j],dir);if(toward<1.e-5f)continue;
    reach=minv(reach,dot(h.normal[j],h.center-start+h.vertex[MitreHull::first(j)])/toward);
   }
   return maxv(0.f,reach);
  }
 };
 void fitting(const Scene& scene,Connection c,const FastenerPose& f,float size){
  // Contacts are usually buried between two opaque solids. Add the
  // exposed bead or the face plates of the fitting at the joint rim.
  Bed bed(scene,c);
  V n=f.normal;
  V z=rotate(scene.rotation(c.a),{0,0,1});
  if(ab(dot(z,n))>.9f)z=rotate(scene.rotation(c.a),{1,0,0});
  V v=unit(cross(n,z)),u=cross(v,n);
  V dirs[4]={u,u*(-1),v,v*(-1)};
  float reach[4];int closest=0;
  for(int i=0;i<4;i++){
   reach[i]=bed.reach(f.home,dirs[i]);
   if(reach[i]<reach[closest]-.0001f)closest=i;
  }
  int type=c.kind;
  float scale=minv(size,maxv(.10f,minv(reach[0]+reach[1],reach[2]+reach[3])*5.5f));
  V normal=rotate(f.turn,n);
  for(int i=0;i<4;i++){
   bool layer=surfaceJoint(type);
   if(!layer&&i!=closest&&i!=(closest^1))continue;
   V dir=dirs[i],along=cross(dir,n);
   V out=rotate(f.turn,dir),axis=rotate(f.turn,along);
   V center=(f.a+f.b)*.5f+out*reach[i];
   if(layer){
    V at=f.home+dir*reach[i];
    float left=bed.reach(at,along*(-1)),right=bed.reach(at,along);
    if(left+right<.0001f)continue;
    u32 ink=type==GLUE?0xb5772b:type==MORTAR?0xaca89b:0x626e76;
    float r=scale*(type==GLUE?.012f:.018f);
    plate(center+axis*((right-left)*.5f),axis*((right+left)*.5f),normal*r,out*(r*.69f),ink,0);
    continue;
   }
   V p=out*scale,x=axis*scale,y=normal*scale;
   if(type==WELD||type==WELD_SEAM){
    float w=type==WELD?.075f:.112f;
    rod(center-x*w,center+x*w,.024f*scale,dark);
    rod(center+p*.016f-x*w,center+p*.016f+x*w,.013f*scale,steel);
   }else if(type==REBAR){
    V top=center+p*.029f;
    rod(top-y*.112f,top+y*.112f,.021f*scale,0x77412b);
    for(int q=-2;q<=2;q++)rod(top+y*(.036f*q-.005f),top+y*(.036f*q+.005f),.026f*scale,0xab6946);
    for(int q=-1;q<=1;q+=2)rod(top+y*(.112f*q),center-p*.027f+y*(.112f*q),.021f*scale,0x77412b);
   }else if(type==TENON){
    plate(center,x*.038f,y*.086f,p*.024f,0x986039,2);
   }else if(type==HINGE||type==BALL_JOINT){
    V pin=type==HINGE?rotate(f.turn,rotate(scene.rotation(c.a),directionOf(c.axis)))*scale:x;
    rod(center-pin*.081f,center+pin*.081f,.041f*scale,steel);
    rod(center-pin*.038f,center+pin*.038f,.047f*scale,bronze);
   }else if(type==SPLICE_PLATE||type==FLANGE){
    plate(center,x*.082f,y*.119f,p*.014f,steel);
    for(int j=0;j<4;j++){
     V bolt=center+x*(j&1?.046f:-.046f)+y*(j&2?.071f:-.071f);
     rod(bolt,bolt+p*.033f,.018f*scale,bright);
    }
   }else{
    float r=type==NAIL?.021f:type==SCREW?.027f:.042f;
    rod(center-p*.018f,center+p*.014f,r*scale*1.35f,dark);
    rod(center+p*.014f,center+p*.037f,r*scale,type==ANCHOR?bronze:bright);
    if(type==SCREW||type==BOLT)plate(center+p*.037f,x*(.66f*r),y*.004f,p*.002f,dark);
   }
  }
 }
 void draw(const Scene& s,const Pose* poses,MapEditor* edit,const Connections* links,double time){
  tubes=boxes=visible=0;
  int count=links?minv(links->firstCut,s.jointCount):s.jointCount;
  float scale=clamp(1.f/s.dims.unit(),.18f,2.f);
  for(int k=0;k<count;k++){
   auto c=s.joints[k];
   if(links&&links->brokenAt[k]>=0&&time>=links->brokenAt[k])continue;
   FastenerPose f;
   if(!f.get(s,poses,k,links))continue;
   if(edit&&(!edit->inSlice(s,c.a)||!edit->inSlice(s,c.b)))continue;
   if(tetherJoint(c.kind))span(f,c.kind,scale);
   else fitting(s,c,f,scale);
   ++visible;
  }
  flush(rods,tubes,96);flush(plates,boxes,36);
 }
};
