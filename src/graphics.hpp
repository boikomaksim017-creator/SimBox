#pragma once
#include "simulation.hpp"
#include "glass_optics.hpp"
#include "editor.hpp"
#include "glyphs.inc"
void* glAddress(const char*);
void report(const char*);
#define FUNCTIONS(X) \
 X(void,ClearBufferuiv,u32,int,const u32*) X(void,DepthMask,byte) X(void,Clear,u32) X(void,ClearColor,float,float,float,float) X(void,Viewport,int,int,int,int) \
 X(void,Enable,u32) X(void,Disable,u32) X(void,BlendFunc,u32,u32) X(u32,GetError) \
 X(u32,CreateShader,u32) X(void,ShaderSource,u32,int,const char**,int*) X(void,CompileShader,u32) \
 X(void,GetShaderiv,u32,u32,int*) X(void,GetShaderInfoLog,u32,int,int*,char*) \
 X(u32,CreateProgram) X(void,AttachShader,u32,u32) X(void,LinkProgram,u32) X(void,UseProgram,u32) \
 X(void,GetProgramiv,u32,u32,int*) X(void,GetProgramInfoLog,u32,int,int*,char*) X(void,DeleteShader,u32) \
 X(int,GetUniformLocation,u32,const char*) X(void,Uniform4f,int,float,float,float,float) X(void,Uniform1i,int,int) \
 X(void,GenVertexArrays,int,u32*) X(void,BindVertexArray,u32) X(void,GenBuffers,int,u32*) X(void,BindBuffer,u32,u32) \
 X(void,BufferData,u32,usize,const void*,u32) X(void,EnableVertexAttribArray,u32) \
 X(void,VertexAttribPointer,u32,int,u32,byte,int,usize) X(void,VertexAttribDivisor,u32,u32) \
 X(void,DrawArraysInstanced,u32,int,int,int) X(void,DrawArrays,u32,int,int) \
 X(void,GenTextures,int,u32*) X(void,BindTexture,u32,u32) X(void,TexParameteri,u32,u32,int) \
 X(void,TexImage2D,u32,int,int,int,int,int,u32,u32,const void*) X(void,GenFramebuffers,int,u32*) \
 X(void,BindFramebuffer,u32,u32) X(void,FramebufferTexture2D,u32,u32,u32,u32,int) \
 X(void,ReadBuffer,u32) X(void,DrawBuffer,u32) X(u32,CheckFramebufferStatus,u32) \
 X(void,DeleteTextures,int,const u32*) X(void,DeleteFramebuffers,int,const u32*) X(void,ReadPixels,int,int,int,int,u32,u32,void*)
#define DECL(ret,name,...) static ret(*gl##name)(__VA_ARGS__);
FUNCTIONS(DECL)
static u32 shader(u32 base,const char* s){
 int ok;char log[2048]={};
 u32 sh=glCreateShader(base);glShaderSource(sh,1,&s,nullptr);glCompileShader(sh);
 glGetShaderiv(sh,0x8B81,&ok);
 if(!ok){glGetShaderInfoLog(sh,2047,nullptr,log);
  char detail[2200];
  formatText(detail,"OpenGL %s shader:\n%s", base==0x8b31?"vertex":"fragment",log);
  report(detail);glDeleteShader(sh);return 0;}return sh;
}
static u32 program(const char* vs,const char* fs){
 u32 p=glCreateProgram(),v=shader(0x8b31,vs),f=shader(0x8b30,fs);if(!v||!f)return 0;
 glAttachShader(p,v);glAttachShader(p,f);glLinkProgram(p);int ok=0;glGetProgramiv(p,0x8b82,&ok);
 glDeleteShader(v);glDeleteShader(f);
 if(!ok){char log[2048];glGetProgramInfoLog(p,2047,nullptr,log);report(log);return 0;}return p;
}

static const char vs3d[]=R"GL(#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec4 rotation;
layout(location=2) in vec4 stone;
layout(location=3) in vec3 nodes[8];
layout(location=11) in vec4 detail;
layout(location=12) in vec3 splits[2];
layout(location=14) in vec3 bend;
layout(location=15) in vec4 pigment;
flat out vec4 paintColor;
flat out vec4 fractureData;
flat out vec4 splitEdges;
flat out int surfaceAxis;
flat out vec3 particleTint;
vec3 cornerAt(vec3 p){return nodes[(p.x>0.?1:0)+(p.y>0.?2:0)+(p.z>0.?4:0)];}
uniform vec4 eye,forward,rightAxis,upAxis;
uniform int pass;
out vec3 localPos,world,normal,lightpos;
out float chipped;
flat out vec4 meta;
vec3 rot(vec3 p){return p+2.*cross(rotation.xyz,cross(rotation.xyz,p)+rotation.w*p);}
// A rest-space sample is shared by the two lips of a torn joint, by
// neighbouring tiles of that joint and by the depth and colour passes.
vec3 sbFacet(vec3 p){
 vec3 v=fract(p*vec3(.1031,.1030,.0973));
 v+=dot(v,v.yxz+33.33);
 return fract((v.xxy+v.yxx)*v.zyx);
}
float sbProfile(vec3 p){
 // Two length scales of aggregate plus fine splintering at each vertex.
 vec3 r=p*vec3(.33,.51,.38);
 float swell=sin(dot(r,vec3(.91,.67,-.85))+1.8*sin(dot(r,vec3(-.72,.89,.41))));
 return .19*swell+.11*sin(dot(r,vec3(-2.51,2.4,1.56))+.9*swell)+.19*(sbFacet(p).x-.5);
}
float sbOpening(int axis,int side,vec3 p){
 int code=int(splits[side][axis]);
 if(code==0)return 0.;
 vec4 w=vec4((ivec4(code)>>ivec4(0,6,12,18))&ivec4(63))*(rotation.w/63.);
 vec2 uv=axis==0?p.yz:axis==1?p.xz:p.xy;
 vec2 f=smoothstep(vec2(-.9),vec2(.9),uv);
 return mix(mix(w.x,w.y,f.x),mix(w.z,w.w,f.x),f.y);
}
vec3 rimPoint(vec3 p){
 // rotation.xyz stores twice the original lattice coordinate, so both
 // sides have identical integer samples even on a half-offset map.
 vec3 id=(rotation.xyz+p)*4.;
 vec3 grain=sbFacet(id+7.);
 vec3 jitter=(grain-.5)*.165*(1.-step(vec3(.99),abs(p)));
 vec3 q=p;
 float depth=0.;
 for(int i=0;i<3;i++){
  int s=p[i]<0.?1:0;
  float opened=sbOpening(i,s,p);
  if(opened<=0.||abs(p[i])<=.3)continue;
  vec3 plane=id;
  plane[i]=4.*(rotation[i]+sign(p[i]));
  float ramp=opened*smoothstep(.3,1.,abs(p[i]));
  bool crushed=(int(detail.y)&(4096<<(2*i+s)))!=0;
  float loss=crushed?.085+.235*grain[i]:.008+.06*grain[i]*grain[i];
  bool plate=detail.z==4.;
  if(plate&&crushed){
   float lip=max(abs(p[(i+1)%3]),abs(p[(i+2)%3]));
   loss+=.23*smoothstep(.35,1.,lip)*(.18+.82*grain[i]);
  }
  float profile=sbProfile(plane+float(i)*19.);
  if(int(stone.w)==2){
   // A shared cut through the grain makes complementary tongues at
   // the two ends of a break. Side splits follow the long fibres.
   vec3 fibres=sbFacet(plane*vec3(.0,1.,1.)+23.);
   float rip=i==0?1.04*(fibres.x-.5)+.19*sin(plane.y*1.6+plane.z):
                       .20*(fibres.z-.5)+.055*profile;
   q[i]+=ramp*(rip-sign(p[i])*(crushed?.12:.048));
   if(i!=0)q.x+=.23*ramp*p.x*(fibres.y-.5);
  }else if(int(stone.w)==3){
   // Necking and shear lips on ductile surfaces. Bend the section
   // before the break, with a much smaller roughness at its rim.
   vec3 side=p;side[i]=0.;
   vec3 tear=sbFacet(vec3(plane[i],float(i),27.));
   vec3 tangent=tear-.5;tangent[i]=0.;
   float shear=dot(side,tangent);
   float curl=sin(dot(plane,vec3(.74,.37,.53)));
   float lift=.31*shear+.20*curl+.24*(sbFacet(plane).y-.5);
   q-=side*(ramp*(.22+.14*shear-.08*curl));
   q+=tangent*ramp*ramp*.32;
   q[i]+=ramp*(lift+.27*shear-sign(p[i])*.075);
  }else if(plate){
   float jagged=profile*1.35+.23*(sbFacet(plane+32.).y-.5);
   q[i]+=ramp*clamp(jagged-sign(p[i])*loss,-.62,.56);
  }else q[i]+=ramp*clamp(profile-sign(p[i])*loss,-.425,.425);
  depth=max(depth,opened*max(0.,abs(p[i])*4.-3.)*(crushed?1.:.77));
 }
 // At a cut the transverse edges meet across the original 8 mm
 // block seam. Avoid contracting them into bright ribs inside a crater.
 vec3 join=(1.-step(vec3(.001),abs(q-p)))*p*p*p;
 q+=depth*(jitter*(int(stone.w)==3?.23:int(stone.w)==2?.48:1.)+join*(detail.z>.5?0.:.014));
 chipped=depth;
 vec3 t=q*.5+.5;
 vec3 curve=vec3(0.);
 if(int(stone.w)==3&&detail.x>0.){
  float along=t[int(detail.x)-1];
  curve=along*(1.-along)*mix(position,-bend,along);
 }
 return curve+mix(mix(mix(nodes[0],nodes[1],t.x),mix(nodes[2],nodes[3],t.x),t.y),
            mix(mix(nodes[4],nodes[5],t.x),mix(nodes[6],nodes[7],t.x),t.y),t.z);
}
// Root each strand on a sampled vertex of a torn end face. Its direction
// follows the deformed grain. The depth pass uses this same geometry.
vec3 strandPoint(int vertex,out vec3 p){
 int id=vertex/9,side=id/49;
 float dir=side==0?1.:-1.;
 p=vec3(dir,float(id%7-3)*.25,float((id/7)%7-3)*.25);
 vec3 root=rimPoint(p);
 float weight=sbOpening(0,side,p);
 if(weight<=.001)return root;
 vec3 seed=sbFacet(rotation.xyz+p*vec3(19.,8.,8.));
 vec3 along=mix(mix(nodes[1]-nodes[0],nodes[3]-nodes[2],.5+.5*p.y),
                mix(nodes[5]-nodes[4],nodes[7]-nodes[6],.5+.5*p.y),.5+.5*p.z);
 vec3 up=.5*(nodes[2]-nodes[0]+nodes[7]-nodes[5]);
 vec3 sideAxis=.5*(nodes[4]-nodes[0]+nodes[7]-nodes[3]);
 if(vertex%3==2){
  float lengthFraction=.055+.32*seed.x*seed.x;
  p.x+=dir*lengthFraction;
  return root+weight*lengthFraction*(dir*along+.32*(seed.y-.5)*up+.32*(seed.z-.5)*sideAxis);
 }
 float angle=float((vertex/3+vertex%3)%3)*2.0943951;
 return root+weight*((.008+.032*seed.y)*(cos(angle)*up+sin(angle)*sideAxis)-.047*dir*along);
}
// 26 shared surface samples form an angular piece inside its contact box.
// The seed belongs to a fragment, never to the camera or playback frame.
vec3 shardPoint(vec3 p){
 vec3 random=sbFacet(p+vec3(3.2,7.7,1.3)+detail.w*13.);
 vec3 face=abs(p);
 float degree=face.x+face.y+face.z;
 vec3 dir=nodes[1];
 float tip=max(0.,dot(p,dir));
 float scale=nodes[2].x;
 vec3 v=p+(1.-face)*(random-.5)*.88;
 if(int(stone.w)==2||int(stone.w)==3){
  vec3 skew=sbFacet(vec3(detail.w,1.,4.))-.5;
  float endSign=skew.x>0.?1.:-1.;
  float t=p.x*endSign;
  vec3 fibre=sbFacet(vec3(p.yz,detail.w+21.));
  v=p;
  if(int(stone.w)==2){
   // Long grooves on the sides, torn-off bundles at both ends.
   float slope=dot(p.yz,skew.yz);
   float wear=.12+.33*abs(t)+.24*t;
   v.x*=1.-clamp(wear*(.75+.75*fibre.x+slope*sign(t)),.015,.82);
   v.yz*=1.-(.21+.21*face.x+.155*t)*(.86+fibre.yz*.6);
   v.yz+=.30*skew.yz*t;
   v.yz+=skew.yz*(.47*t*t)+.06*(random.yz-.5);
  }else{
   float roll=(t+.18)*(t+.18);
   v.z=(p.z*.56+skew.y*roll*1.14+skew.z*p.y*t);
   v.y+=skew.x*roll*.53;
   v.x*=1.-(.15+.31*fibre.x+.24*p.y*sign(t))*face.x;
   v.y*=.89-.11*face.x+.12*skew.x*t;
  }
 }else if(int(stone.w)==4||int(stone.w)==8){
  // Sharp edge and an asymmetric point. Keep both optical faces
  // planar across all triangles so a highlight travels as one.
  float tipSide=detail.w>.5?1.:-1.;
  float t=.5+.5*tipSide*p.x;
  vec3 skew=sbFacet(vec3(detail.w,1.,4.));
  v=p;
  v.y=p.y*(.99-(.64+.31*skew.x)*t)+(skew.z-.5)*t;
  v.x-=tipSide*(1.-t)*(.1+.41*skew.y)*max(0.,p.y);
  v.z*=.81-.35*t;
 }else if(int(stone.w)==1){
  // Fired clay breaks into squat sections with chipped corners.
  vec3 plane=sbFacet(vec3(detail.w,4.,7.))-.5;
  float corner=max(0.,p.x*sign(plane.x)+p.z*sign(plane.z)-.86);
  v=p*(1.-(.045+.23*tip+.085*max(0.,degree-1.))*(.5+random*.67));
  v.y=clamp(v.y*(.76-.34*corner)+.6*dot(plane.xz,p.xz),-1.,1.);
  v.xz*=1.-corner*(.18+.32*abs(plane.y));
  v+=(1.-face)*(random-.5)*.35;
 }else if(int(stone.w)==7){
  // Blocky ice with cleaved facets and a frosted perimeter.
  vec3 frost=sbFacet(vec3(detail.w,2.,5.))-.5;
  float facet=dot(p.xy,normalize(frost.xy+vec2(.0001)));
  v=p*(1.-(.035+.19*tip+.075*max(0.,degree-1.))*(.48+random*.68));
  v.z=clamp(v.z*(.67-.29*facet)+.41*facet,-1.,1.);
  v.xy*=1.-.24*max(0.,p.z+facet);
  v+=(1.-face)*(random-.5)*.19;
 }else if(nodes[2].z>0.){
  // Clip a rough solid against several independent fracture planes.
  // No common thin axis or shared slope across an entire slab.
  vec3 block=p+(1.-face)*(random-.5)*.49;
  vec3 q=abs(block);
  float limit=1./max(1.,dot(q,vec3(.39,.46,.41)));
  for(int i=0;i<5;i++){
   vec3 grain=sbFacet(vec3(detail.w*71.,float(i)*17.,4.));
   vec3 plane=normalize(grain-.5+vec3(.0001));
   float offset=.51+.47*sbFacet(grain*13.).z;
   limit=min(limit,offset/max(.05,dot(plane,block)));
  }
  v=block*limit*(.89+.10*random);
 }else{
  vec3 cut=(.025+.088*(degree-1.)+.445*tip)*(.28+random*.87);
  v*=1.-min(vec3(.79),scale*cut);
 }
 int corner=(p.x>0.?1:0)+(p.y>0.?2:0)+(p.z>0.?4:0);
 if(degree==3.&&(int(nodes[2].y)&(1<<corner))!=0)v*=.48;
 return position+rot(v*nodes[0]);
}
vec2 sbPaneCorner(int j){
 int a=2*j,b=a+1;
 return vec2(nodes[a/3][a%3],nodes[b/3][b%3]);
}
void main(){
 chipped=0.;
 bool rim=stone.x< -1.5;
 bool shard=stone.x== -1.25;
 int divs=rim?8:shard?((int(stone.w)==2||int(stone.w)==3)?4:2):1;
 int face=(gl_VertexID/(6*divs*divs))%6,k=gl_VertexID%6;
 float x=(k==1||k==2||k==4)?1.:-1., y=(k==2||k>=4)?1.:-1.;
 if(divs>1){
  int tile=(gl_VertexID/6)%(divs*divs);
  x=(2.*float(tile%divs)+1.+x)/float(divs)-1.;
  y=(2.*float(tile/divs)+1.+y)/float(divs)-1.;
 }
 surfaceAxis=face/2;
 int u=(surfaceAxis+1)%3,v=(surfaceAxis+2)%3;
 vec3 n=vec3(0);n[face/2]=(face%2==0?1.:-1.);
 splitEdges=rim?vec4(sbOpening(u,0,n),sbOpening(u,1,n),sbOpening(v,0,n),sbOpening(v,1,n)):vec4(0.);
 vec3 a=n.yzx,b=cross(n,a);
 vec3 p=n+x*a+y*b;
 meta=stone;paintColor=pigment;
 fractureData=vec4((int(detail.y)&(64<<face))!=0?detail.x:0.,float((int(detail.y)>>face)&1),detail.zw);
 if((int(detail.y)&(262144<<face))!=0)fractureData.y=2.;
 particleTint=nodes[1];
 if(stone.w< -2.5){
  vec3 r=rightAxis.xyz,u=upAxis.xyz;
  if(stone.w< -3.5){
   vec3 tangent=nodes[0]-forward.xyz*dot(nodes[0],forward.xyz);
   if(dot(tangent,tangent)>.00001){u=normalize(tangent);r=cross(forward.xyz,u);}
   u*=4.;
  }
  world=position+stone.x*(x*r+y*u);normal=forward.xyz;p=vec3(x,y,0.);
 }
 else if(stone.w<0.){world=vec3(x*180.,position.y,y*180.);normal=vec3(0.,1.,0.);}
 else if(stone.w>=9.){
  int tile=gl_VertexID/6;
  float az=(float(tile%40)+.5*(1.+x))*6.28318531/40.;
  float lat=((float(tile/40)+.5*(1.+y))/24.-.5)*3.14159265;
  p=vec3(cos(az)*cos(lat),sin(lat),sin(az)*cos(lat));
  world=position+stone.x*rot(p);normal=rot(p);
 }
 else if(rim&&gl_VertexID>=2304){
  world=strandPoint(gl_VertexID-2304,p);normal=n;
  surfaceAxis=0;fractureData.y=1.;chipped=1.;
 }
 else if(rim){world=rimPoint(p);normal=n;}
 else if(shard&&detail.z==6.){
  // Each sector has two cap triangles and a two-triangle edge.
  int sides=int(detail.y),edgeIndex=gl_VertexID/12,idx=gl_VertexID%12;
  vec2 start=sbPaneCorner(edgeIndex%sides),end=sbPaneCorner((edgeIndex+1)%sides);
  vec2 coord=idx<6?(idx%3==0?vec2(0.):idx%3==1?start:end):(x<0.?start:end);
  float side=idx<6?(idx<3?-1.:1.):y;
  if(edgeIndex>=sides){coord=vec2(0.);side=0.;}
  world=position+rot(vec3(coord,detail.x*side));
  normal=rot(idx<6?vec3(0.,0.,side):normalize(vec3(end.y-start.y,start.x-end.x,0.)+vec3(0.,0.,1.e-9)));
  p=vec3(idx<6&&idx%3==0?1.:0.,idx<6?0.:1.,side);
  fractureData=vec4(0.,0.,6.,detail.w);
 }
 else if(shard){world=shardPoint(p);normal=n;}
 else if(stone.x<0.){
  world=cornerAt(p);
  vec3 start=cornerAt(n-a-b),end=cornerAt(n+a+b);
  vec3 side=k<3?cornerAt(n+a-b):cornerAt(n-a+b);
  vec3 faceNormal=k<3?cross(side-start,end-start):cross(end-start,side-start);
  normal=dot(faceNormal,faceNormal)>1.e-14?normalize(faceNormal):n;
 }else if(detail.z==5.){
  // Eight facets with two end caps. The same geometry casts shadows.
  int id=gl_VertexID%12;
  bool cap=id>=6;
  float side=cap?(id>=9?1.:-1.):y;
  float angle=(float(gl_VertexID/12)+(cap?(id%3==2?1.:0.):.5*(1.+x)))*.7853981634;
  vec2 uv=vec2(cos(angle),sin(angle));
  vec3 radial=uv.x*nodes[1]+uv.y*nodes[2];
  if(cap&&id%3==0)radial=vec3(0.);
  world=position+side*nodes[0]+radial;
  normal=normalize(cap?side*nodes[0]:radial);
  p=vec3(nodes[3].x+(1.+side)*nodes[3].y,uv);
 }else if(detail.z==4.){
  world=position+rot(p*nodes[0]);normal=rot(n);
 }else if(detail.z>=2.){
  // Collapse the two upper corners of each end face to its apex.
  p.x*=.5*(1.-p.y);
  if(abs(n.x)>.5)n=normalize(vec3(2.*n.x,1.,0.));
  vec3 localPoint=p+vec3(0.,1./3.,0.);
  if(detail.z>2.5){localPoint=localPoint.zyx;n=n.zyx;}
  world=position+rot(localPoint*stone.x);normal=rot(n);
 }else {world=position+rot(p*stone.x);normal=rot(n);}
 localPos=p;
 vec3 light=normalize(vec3(-.59,1.,.8));
 vec3 lx=normalize(cross(light,vec3(0.,0.,1.))),ly=cross(lx,light);
 vec3 w=world-vec3(0,5,0);
 lightpos=vec3(dot(w,lx)/28.,dot(w,ly)/28.,-dot(w,light)/70.);
 vec3 d=world-eye.xyz;
 float z=dot(d,forward.xyz);
 gl_Position=pass==1?vec4(lightpos,1.):vec4(dot(d,rightAxis.xyz)*rightAxis.w+eye.w*z,
 dot(d,upAxis.xyz)*upAxis.w,1.0007532*z-.24009,z);
}
)GL";
static const char fs3d[]=R"GL(#version 330 core
in vec3 localPos,world,normal,lightpos;
in float chipped;
flat in vec4 fractureData;
flat in vec4 paintColor;
flat in vec4 splitEdges;
flat in int surfaceAxis;
flat in vec3 particleTint;
flat in vec4 meta;
out vec4 color;
uniform vec4 eye;
uniform sampler2D shadows;
uniform vec4 workspace,mist;
float sbStoneHash(vec3 p){
 p=fract(p*.1031);p+=dot(p,p.yzx+33.33);return fract((p.x+p.y)*p.z);
}
float sbCloud(vec2 p,float seed){
 vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);
 return mix(mix(sbStoneHash(vec3(i,seed)),sbStoneHash(vec3(i+vec2(1,0),seed)),f.x),
            mix(sbStoneHash(vec3(i+vec2(0,1),seed)),sbStoneHash(vec3(i+vec2(1),seed)),f.x),f.y);
}
// Piecewise-linear offsets keep sharp kinks. The sample is attached to
// the damaged face, so the trace stays put when a piece rotates or rewinds.
float sbTrace(float t,float seed){
 float i=floor(t);
 return mix(sbStoneHash(vec3(i,seed,3.8)),sbStoneHash(vec3(i+1.,seed,3.8)),fract(t))-.5;
}
float sbJoints(float t,float seed){
 return .24*sbTrace(t*5.,seed)+.115*sbTrace(t*14.,seed+2.)+
        .049*sbTrace(t*36.,seed+4.)+.016*sbTrace(t*83.,seed+6.);
}
vec3 sbCrack(vec3 c,vec2 uv,float seed,float damage,float aa,int mat){
 float run=1.-uv.y;
 float len=(.45+1.23*fract(seed*7.31))*damage;
 if(run>=len||aa>.2)return c;
 float base=1.21*fract(seed*3.71)-.605;
 float slope=1.65*fract(seed*5.19)-.825-.55*base;
 float bend=mat==2?.20:mat==4?.44:1.;
 float fade=(1.-smoothstep(.08*len,len,run))*damage;
 float path=uv.x-base-slope*run-sbJoints(run,seed)*bend;
 float width=(.011+.015*fract(seed*1.41))*fade;
 // A branch shares the parent path up to its fork.
 float split=.081+.31*fract(seed*2.7);
 float d=run-split;
 if(d>0.&&mat!=2&&d<.62){
  float side=fract(seed*6.37)>.5?1.:-1.;
  float branch=uv.x-base-slope*split-sbJoints(split,seed)*bend;
  branch-=side*d*(.42+.68*fract(seed*8.9))+.63*bend*(sbJoints(d,seed+7.)-sbJoints(0.,seed+7.));
  float taper=1.-smoothstep(.04,.62,d);
  if(abs(branch)<abs(path)){path=branch;width*=.57*taper;}
 }
 // Filter both lips over the projected pixel instead of drawing solid
 // one-pixel black strokes at every zoom level.
 float cover=min(1.,width/aa);
 float line=cover*(1.-smoothstep(max(0.,width-aa),width+aa,abs(path)));
 float rim=cover*(1.-smoothstep(0.,aa+width,abs(path-width*1.64)));
 float cavity=cover*(1.-smoothstep(0.,aa+width*3.1,abs(path)));
 return c*(1.-.54*line-.20*cavity)+vec3(.15,.13,.11)*rim;
}
float shade(){
 vec3 st=lightpos*.5+.5;
 if(max(abs(lightpos.x),abs(lightpos.y))>.997)return 1.;
 float s=0.;
 for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++){
  float d=texture(shadows,st.xy+vec2(i,j)/2048.).r;
  s+=smoothstep(-.00020,.0002,d-st.z+.00070);
 }
 return s/9.;
}
// Squared view cosine is nearly linear in screen distance at the
// silhouette. Measure it in pixels to keep even a small shot legible.
vec3 sbSelection(vec3 base,vec3 n){
 float pixels;
 if(meta.w>=9.){
  float facing=dot(normalize(eye.xyz-world),n);
  float edge=facing*facing;
  pixels=edge/max(fwidth(edge),.00001);
 }else{
  vec3 p=abs(localPos);
  float edge=min(max(p.x,p.y),min(max(p.x,p.z),max(p.y,p.z)));
  pixels=(1.-edge)/max(fwidth(edge),.00001);
 }
 // The dark inner keyline also separates the orange rim from hot values.
 vec3 inner=mix(vec3(.19,.10,.045),base,smoothstep(2.6,4.,pixels));
 return mix(vec3(1.,.405,.035),inner,smoothstep(1.7,2.7,pixels));
}
void main(){
 if(meta.w< -2.5){
  float r=dot(localPos.xy,localPos.xy);
  if(r>1.)discard;
  float opacity=meta.y*(1.-r)*(1.-mist.z*smoothstep(mist.x,mist.y,length(eye.xyz-world)));
  if(meta.w< -3.5)color=vec4(1.,.51+.45*(1.-r),.1,opacity);
  else {
   float seed=fractureData.w*73.;
   vec2 xy=localPos.xy;
   float cloud=.57*sbCloud(xy*3.,seed)+.29*sbCloud(xy*7.,seed)+.14*sbCloud(xy*17.,seed);
   color=vec4(particleTint*(.94+.10*xy.y+.12*cloud),opacity*(1.-r)*(.14+1.35*cloud));
  }
  return;
 }
 vec3 n=normalize(normal),c;
 if(meta.x< -1.1){
  vec3 facet=cross(dFdx(world),dFdy(world));
  if(dot(facet,facet)>1.e-16)n=normalize(facet);
 }
 vec3 sun=normalize(vec3(-.59,1.,.8));
 float lighting=shade()*min(1.,1.24*max(dot(n,sun),0.));
 float distanceToEye=length(eye.xyz-world);
 if((int(meta.w)==4||int(meta.w)==8)&&paintColor.w<1.5&&meta.z<3.&&
    (fractureData.z==6.||meta.x>=-1.)){
  vec3 ray=normalize(world-eye.xyz),rr=reflect(ray,n);
  float grazing=pow(1.-clamp(abs(dot(n,ray)),0.,1.),4.);
  bool shard=fractureData.z==6.;
  float line;
  if(shard)line=localPos.y>.5?0.:abs(localPos.x)/max(.000001,fwidth(localPos.x));
  else{
   vec3 gap=(1.-abs(localPos))/max(fwidth(localPos),vec3(.000001));
   line=min(max(gap.x,gap.y),min(max(gap.x,gap.z),max(gap.y,gap.z)));
  }
  float lip=1.-smoothstep(.15,1.08,line);
  float sheen=pow(max(0.,dot(rr,sun)),80.);
  float strip=1.-smoothstep(.01,.12,abs(rr.y-.19));
  vec3 tint=paintColor.w>0.?paintColor.rgb:vec3(.43,.79,.84);
  vec3 sky=mix(vec3(.18,.28,.32),vec3(.82,.93,.99),smoothstep(.0,.13,rr.y));
  vec3 base=mix(tint,sky,.30+.50*grazing)+.45*strip+.86*sheen;
  vec3 cut=mix(vec3(.035,.22,.24),vec3(.84,1.,1.),smoothstep(.12,.49,rr.y+.16*fractureData.w));
  if(shard&&localPos.y>.5)cut=mix(vec3(.05,.29,.31),vec3(.8,.96,1.),clamp(.19+.7*lighting+.32*n.y,0.,1.));
  float alpha=clamp((shard?.145:.084)+.68*grazing+.32*strip+.6*sheen,.07,.87);
  c=mix(base,cut,lip);
  if(meta.z>0.)c=mix(c,meta.z==1.?vec3(1.,.44,.09):vec3(.06,.91,.85),.7);
  color=vec4(c,mix(alpha,.88,lip));return;
 }
 if(meta.w<0.){
  vec2 uv=world.xz/workspace.z;
  vec2 cells=world.xz/.60-workspace.xy+.5;
  vec2 scale=max(fwidth(uv),vec2(.0001));
  vec2 l=abs(fract(uv+.5)-.5)/scale;
  vec2 h=abs(fract(uv*.2+.5)-.5)*5./scale;
  float grid=1.-min(1.,min(l.x,l.y)), thick=1.-min(1.,min(h.x,h.y)*.65);
  c=mix(vec3(.33,.405,.48),vec3(.69,.75,.799),lighting*1.25);
  c+=vec3(.078*grid+.067*thick)*(1.-smoothstep(25.,65.,distanceToEye))*(1.-smoothstep(49.9,50.,max(abs(uv.x),abs(uv.y))));
  if(workspace.w>0.){
   vec2 axis=abs(world.xz)/max(fwidth(world.xz),vec2(.0001));
   float rim=max(abs(cells.x),abs(cells.y));
   c=mix(c,vec3(.30,.38,.45),.48*smoothstep(39.9,40.,rim));
   if(rim<40.){
    vec2 gap=abs(fract(cells+.5)-.5)/max(fwidth(cells),vec2(.0001));
    float guides=1.-min(1.,min(gap.x,gap.y));
    if(workspace.w<1.5)c=mix(c,vec3(.22,.37,.45),.30*guides);
    c=mix(c,vec3(.88,.96,1.),(.21*grid+.12*thick)*(1.-smoothstep(.26,1.,max(scale.x,scale.y))));
    c=mix(c,vec3(1.,.29,.17),.68*max(0.,1.-axis.y*.65));
    c=mix(c,vec3(.10,.51,.84),.68*max(0.,1.-axis.x*.65));
   }
  }
  if(meta.w< -1.5){
   float a=clamp(grid*.38+thick*.3,0.,.65);
   if(a<.03||max(abs(cells.x),abs(cells.y))>40.)discard;
   color=vec4(.15,.43,.58,a);return;
  }
 }else if(fractureData.z==5.){
  vec3 viewDir=normalize(eye.xyz-world);
  float spec=pow(max(0.,dot(n,normalize(sun+viewDir))),32.);
  c=paintColor.rgb*(.58+.59*lighting+.13*n.y);
  if(meta.w==3.)c+=.07*reflect(-viewDir,n).y+.49*spec;
  if(fractureData.w>0.){
   // Follow the strand along the curve. Fade the twist before it aliases.
   float twist=localPos.x*3.+4.*atan(localPos.y,localPos.z);
   float fade=1.-smoothstep(.2,1.3,fwidth(localPos.x));
   c*=(1.+fade*(.135*sin(twist)-.08*cos(2.*twist)));
  }
 }else if(paintColor.w>1.5){
  // The scale supplies the hue. Only a small neutral change in
  // brightness is needed for shape, contact shadows and depth.
  c=paintColor.rgb*(.80+.15*lighting+.05*max(0.,n.y));
  if(meta.z==1.)c=sbSelection(c,n);
 }else if(meta.w>=9.){
  vec3 viewDir=normalize(eye.xyz-world);
  // Object-space grain and sky/ground reflections stay stable on rewind.
  int mat=int(meta.w)-9;
  float aa=1.-smoothstep(.007,.062,length(fwidth(localPos)));
  float grit=aa*(sbStoneHash(floor(localPos*97.))-.5);
  float patches=sbTrace(localPos.y*4.2+localPos.x*2.+localPos.z*3.,3.);
  vec3 coat=vec3(.26,.285,.32);
  float gloss=.42,metal=.38;
  if(mat==0){coat=vec3(.71,.675,.61)+.14*grit+.08*patches;gloss=.1;metal=0.;}
  if(mat==1){coat=vec3(.67,.295,.176)+.12*grit+.08*patches;gloss=.09;metal=0.;}
  if(mat==2){
   float growth=length(localPos.xz+vec2(.65,.12))+.03*patches;
   coat=vec3(.72,.445,.218)*(.91+.085*sin(85.*growth)+.05*grit);gloss=.29;metal=0.;
  }
  if(mat==3){coat=vec3(.55,.59,.65)+.035*grit;gloss=.76;metal=.87;}
  if(mat==4||mat==8){coat=vec3(.29,.64,.68);gloss=.98;metal=.23;}
  if(mat==5){coat=vec3(.119,.13,.15)+.025*grit;gloss=.14;metal=0.;}
  if(mat==6){coat=vec3(.51,.472,.435)+.25*grit+.15*patches;gloss=.13;metal=0.;}
  if(mat==7){coat=vec3(.59,.805,.89)+.075*patches;gloss=.74;metal=.1;}
  if(paintColor.w>0.)coat=paintColor.rgb+.065*grit;
  vec3 reflection=reflect(-viewDir,n);
  float band=smoothstep(-.28,.19,reflection.y);
  vec3 environment=mix(vec3(.32,.33,.365),vec3(.88,.93,1.)-.36*max(0.,reflection.y),band);
  float rim=pow(1.-clamp(dot(viewDir,n),0.,1.),4.);
  float spec=pow(max(0.,dot(n,normalize(sun+viewDir))),12.+195.*gloss*gloss);
  c=coat*(.42+.59*lighting+.17*n.y)*(1.-.7*metal);
  c+=environment*(metal*(.38+.43*band)+rim*(.12+gloss*.43));
  c+=vec3(1.,.945,.851)*lighting*spec*gloss;
  c*=mix(.60,1.,smoothstep(0.,1.4*meta.x,world.y));
  if(meta.z==1.)c=sbSelection(c,n);
  else if(meta.z>0.){
   vec3 tint=meta.z==4.?vec3(1.,.19,.10):vec3(.04,.9,.78);
   color=vec4(mix(c,tint,.31+.69*rim),meta.z>=3.?.52+.48*rim:1.);return;
  }
 }else{
  vec3 p=abs(localPos);
  float e=min(max(p.x,p.y),min(max(p.x,p.z),max(p.y,p.z)));
  float edge=smoothstep(.87,.99,e);
  if(fractureData.z>.5||fractureData.y>.5)edge=0.;
  float grain=(sbStoneHash(floor(localPos*40.5))-.5)*.043+(sbStoneHash(floor(localPos*5.7))-.5)*.023;
  c=mix(vec3(.395,.407,.46),vec3(1.,.90,.765),lighting);
  c+=vec3(.065,.065,.09)*n.y;
  c=c*meta.y+grain*.78+.052*edge;
  int mat=int(meta.w);
  c*=mix(1.,.85,fract(meta.w)*2.);
  vec3 albedo=vec3(1.);
  if(mat==1)albedo=vec3(1.02,.52,.39)+grain*1.6;
  if(mat==2){
   float longitudinal=localPos.x;
   vec2 crossSection=localPos.yz+vec2(.65,1.37)+fractureData.w*.38;
   float ring=length(crossSection)+.012*sin(longitudinal*2.7+4.*crossSection.y);
   if(surfaceAxis!=0){
    float across=surfaceAxis==1?localPos.z:localPos.y;
    ring=across+.011*sin(2.4*longitudinal+across*5.+fractureData.w*14.)+.17*fractureData.w;
   }
   float lines=ring*43.+sbTrace(ring*6.,3.2)*2.;
   float fibre=sbTrace(ring*115.+.26*sin(longitudinal*4.),fractureData.w*7.);
   float fade=1.-smoothstep(.38,2.,fwidth(lines));
   float streaks=(.032*sin(lines)+.21*(fibre-.5)-.068*pow(max(0.,cos(lines)),7.))*fade;
   float torn=max(chipped,min(1.,fractureData.y));
   albedo=mix(vec3(.945,.61,.32),vec3(1.14,.86,.54),torn)*(1.+streaks*(1.+torn));
  }
  if(mat==3){
   float bare=max(chipped,min(1.,fractureData.y));
   albedo=mix(vec3(.58,.73,.87),vec3(.675,.72,.81),bare);
   float horizon=reflect(normalize(world-eye.xyz),n).y;
   c+=mix(vec3(-.052),vec3(.11,.125,.146),smoothstep(-.2,.25,horizon));
   c+=.09*bare*pow(max(0.,1.-abs(horizon-.31)),6.);
  }
  if(mat==4||mat==8)albedo=vec3(.41,1.05,1.26);
  if(mat==5)albedo=vec3(.23,.27,.39);
  if(mat==6)albedo=vec3(.66,.65,.68)+grain*2.;
  if(mat==7)albedo=vec3(.75,1.14,1.38);
  if(paintColor.w>0.){
   float textureGain=mat==2?albedo.r/.945:1.;
   albedo=paintColor.rgb*vec3(1.19,1.31,1.49)*textureGain;
  }
  c*=albedo;
  if(mat==3||mat==4||mat==7){
   vec3 viewDir=normalize(eye.xyz-world);
   float gain=mat==3?.47:1.;
   c+=gain*(.25*pow(1.-clamp(dot(viewDir,n),0.,1.),3.)+.5*pow(max(0.,dot(n,normalize(sun+viewDir))),24.));
  }
  c+=.038*max(dot(n,vec3(-1.,0.,0.)),0.);
  if(fractureData.z<.5&&fractureData.y<.5)c*=1.-.27*smoothstep(.89,1.,e);
  float aa=clamp(.48*length(fwidth(localPos)),.001,.3);
  float nearGrain=1.-smoothstep(.023,.102,aa);
  if(mat!=2&&mat!=3&&(fractureData.y>.5||chipped>.005)){
   vec3 anchor=localPos+fractureData.w*7.;
   float aggregate=sbStoneHash(floor(anchor*16.+.8*sbStoneHash(floor(anchor*39.))));
   float bite=smoothstep(.24,.80,chipped+.42*(aggregate-.5)*nearGrain);
   float mineral=(.19*(aggregate-.5)+.12*(sbStoneHash(floor(anchor*54.))-.5))*nearGrain;
   float fresh=max(bite,min(1.,fractureData.y));
   c+=fresh*((c*mineral)+vec3(.042,.036,.027));
   c*=1.-.16*bite;
   if(fractureData.y>1.5)c*=.56+.12*aggregate;
   else if(meta.x< -1.5&&fractureData.y>.5)c*=.71+.14*max(0.,n.y)+.10*lighting;
   if(meta.x== -1.25){
    float crevice=smoothstep(.70,1.05,e);
    c*=.81+.16*n.y+.09*lighting-.085*crevice;
    c+=vec3(.09,.082,.068)*smoothstep(.76,1.,localPos.y)*max(0.,n.y);
   }
  }
  if(meta.x== -1.25){
   float seed=fractureData.w;
   float chip=sbStoneHash(floor(localPos*6.+seed*71.));
   float grit=sbStoneHash(floor(localPos*25.+seed*113.));
   float edgeLight=pow(1.-clamp(abs(dot(n,normalize(eye.xyz-world))),0.,1.),3.);
   if(mat==0){
    c*=.93+(.36*(chip-.5)+.22*(grit-.5))*nearGrain;
   }else if(mat==1){
    c*=vec3(.99,.97,.86)*(.88+.21*seed+.24*(grit-.5)*nearGrain);
    c*=1.-.39*step(.91,chip)*nearGrain;
   }else if(mat==6){
    c*=.83+.24*seed+.36*(chip-.5)*nearGrain;
    c+=vec3(.21,.22,.24)*step(.89,grit)*nearGrain;
   }else if(mat==2){
    c*=1.-.23*abs(localPos.x);
    c+=vec3(.10,.059,.022)*step(.76,abs(localPos.x));
   }else if(mat==4||mat==8){
    vec3 reflected=reflect(normalize(world-eye.xyz),n);
    float band=smoothstep(.12,.22,reflected.y);
    vec3 glass=paintColor.w>0.?paintColor.rgb:vec3(.29,.80,.85);
    c=mix(glass*(.44+.51*band),vec3(.91,.995,1.),.21+.53*edgeLight);
    c+=.36*pow(max(0.,1.-abs(reflected.y-.16)),23.);
    c+=.29*smoothstep(.82,1.,e);
   }else if(mat==7){
    float frost=.12+.34*edgeLight+.19*smoothstep(.6,1.,e)+.12*chip*nearGrain;
    c=mix(c,vec3(.91,.979,1.),frost);
   }
  }
  if(mat!=2&&mat!=3&&(fractureData.x>0.||meta.x< -1.5)&&fractureData.y<.5){
   vec2 xy=surfaceAxis==2?localPos.xy:surfaceAxis==0?localPos.yz:localPos.zx;
   float seed=fractureData.w*23.71+float(surfaceAxis)*5.31+step(0.,localPos[surfaceAxis])*3.17;
   // Only branch from failed joints bordering this particular face.
   if(meta.x< -1.5){
    for(int k=0;k<4;k++){
     float opening=splitEdges[k];
     if(opening==0.)continue;
     vec2 uv=k<2?xy.yx:xy;
     if((k&1)==1)uv.y=-uv.y;
     float s=seed+float(k)*13.11;
     float worn=smoothstep(.81,1.,uv.y+.22*sbTrace(uv.x*10.,s));
     c*=1.-opening*worn*(.15+.24*sbTrace(uv.x*32.,s));
     if(fract(s*5.35)>.25)c=sbCrack(c,uv,s,opening,aa,mat);
    }
   }
   if(fractureData.x>0.){
    if(mat!=2&&fract(seed)<.5)xy=xy.yx;
    if(fract(seed*13.)<.5)xy.y=-xy.y;
    c=sbCrack(c,xy,seed+27.,fractureData.x,aa,mat);
   }
  }
  if(mat==3)c=min(c,vec3(.70))+.27*(1.-exp(-3.2*max(c-.70,vec3(0.))));
  c*=mix(.72,1.,smoothstep(0.,.78,world.y));
  if(meta.z==1.)c=mix(c,vec3(1.,.405,.035),.23+.77*smoothstep(.78,.93,e));
  if(meta.z==2.)c=mix(c,vec3(.10,.84,1.),.20+.68*smoothstep(.78,.93,e));
  if(meta.z>=3.){
   vec3 tint=meta.z==4.?vec3(1.,.19,.10):vec3(.04,.9,.78);
   color=vec4(mix(c,tint,.28+.72*edge),.54+.46*edge);return;
  }
 }
 c=mix(c,vec3(.795,.884,.968),mist.z*smoothstep(mist.x,mist.y,distanceToEye));
 float opacity=paintColor.w>0.&&paintColor.w<.5?paintColor.w:1.;
 if(meta.x== -1.25&&(int(meta.w)==4||int(meta.w)==8)&&paintColor.w<1.5){
  opacity=.41+.52*pow(1.-clamp(abs(dot(n,normalize(eye.xyz-world))),0.,1.),2.);
 }
 color=vec4(c,opacity);
}
)GL";
static const char vs2d[]=R"GL(#version 330 core
layout(location=0) in vec2 xy;
layout(location=1) in vec2 uv;
layout(location=2) in vec4 tint;
uniform vec4 size;
out vec2 st;
out vec4 col;
void main(){
 gl_Position=vec4(xy*vec2(2.,-2.)/size.xy+vec2(-1.,1.),0.,1.);
 st=uv/1024.;col=tint;
}
)GL";
static const char fs2d[]=R"GL(#version 330 core
in vec2 st;
in vec4 col;
uniform sampler2D atlas;
out vec4 color;
void main(){color=vec4(col.rgb,col.a*texture(atlas,st).r);}
)GL";

struct Point{float x,y;};
struct Camera {
 V p,r,u,d;float yaw,tilt,speed,xoff,focal;
 void frame(int id){
  if(id==4){yaw=.45f;tilt=-.235f;speed=10;basis();p=V{0,8.9f,0}-d*36;return;}
  yaw=id==1?.66f:.38f;tilt=id==1?-.22f:-.25f;speed=9;
  basis();p=V{0,id==1?8.35f:id==2?5.10f:3.f,0}-d*(id==2?36.5f:id==1?34.f:19.f);
 }
 void basis(){
  d=V{float(sin(yaw)*cos(tilt)),float(sin(tilt)),float(-cos(yaw)*cos(tilt))};
  r=unit(cross(d,{0,1,0}));u=cross(r,d);
 }
 Point project(V v,float width,float height){
  V a=v-p;float z=dot(a,d);if(z<.04f)return {-500,-500};
  return {width*(.5f+.5f*xoff)+height*focal*dot(a,r)/z,height*.5f-height*focal*dot(a,u)/z};
 }
 V ray(float x,float y,float width,float height){
  return unit(d+r*((x-width*(.5f+.5f*xoff))/(height*focal))+u*((height*.5f-y)/(height*focal)));
 }
};
#include "fixtures.hpp"
#include "fastener_visuals.hpp"
struct Vertex {float x,y,u,v;u32 rgb;};
struct Glyph {int x,y,w,h,dx,dy;float advance;};
static Glyph table[12000];static byte atlas[1024*1024];
static Vertex triangles[140000];static int nv;
static float W,Ht,S;
inline void push(float x,float y,u32 c,float u=.5f,float v=.5f){
 if(nv<140000)triangles[nv++]={x,y,u,v,((c&255)<<16)|(c&0xff00)|((c>>16)&255)|((c>>24)?(c&0xff000000):0xff000000)};
}
static void tri(Point a,Point b,Point d,u32 c){push(a.x,a.y,c);push(b.x,b.y,c);push(d.x,d.y,c);}
static void rect(float x,float y,float w,float h,u32 c){
 push(x,y,c);push(x+w,y,c);push(x+w,y+h,c);push(x,y,c);push(x+w,y+h,c);push(x,y+h,c);
}
static void line(float x,float y,float x2,float y2,float stroke,u32 c){
 float dx=x2-x,dy=y2-y,f=.5f*stroke/maxv(.0001f,root(dx*dx+dy*dy));dx*=f;dy*=f;
 Point a{x-dy,y+dx},b{x+dy,y-dx},d{x2+dy,y2-dx},e{x2-dy,y2+dx};tri(a,b,d,c);tri(a,d,e,c);
}
static void circle(float x,float y,float r,u32 c){
 Point prev={x+r,y};
 for(int i=1;i<=28;i++){float a=i*.22439948f;Point next={x+r*float(cos(a)),y+r*float(sin(a))};tri({x,y},prev,next,c);prev=next;}
}
static void box(float x,float y,float w,float h,u32 c,float r=5){
 r=minv(r,minv(h,w)*.49f);
 rect(x+r,y,w-2*r,h,c);rect(x,y+r,r,h-2*r,c);rect(x+w-r,y+r,r,h-2*r,c);
 for(int j=0;j<4;j++){
  float cx=j==0||j==3?x+w-r:x+r,cy=j<2?y+h-r:y+r;
  Point prev={cx+r*float(cos(j*1.57079633)),cy+r*float(sin(j*1.57079633))};
  for(int i=1;i<=6;i++){float a=(6*j+i)*.261799388f;Point pt={cx+r*float(cos(a)),cy+r*float(sin(a))};tri({cx,cy},prev,pt,c);prev=pt;}
 }
}
static int readChar(const char*& p){
 int a=byte(*p++);if(a<128)return a;int n=a<224?1:2;a&=n==1?31:15;
 while(n--&&*p)a=(a<<6)+(byte(*p++)&63);return a<12000?a:63;
}
static float width(const char*s,float size){float x=0;while(*s)x+=table[readChar(s)].advance;return x*size/32;}
static void label(float x,float cy,const char*s,float size=15,u32 color=0xf2f5fa,int align=0){
 if(align)x-=width(s,size)*align*.5f;
 float f=size/32;
 while(*s){
  auto g=table[readChar(s)];float l=x+f*g.dx,t=cy+size*.35f+g.dy*f,r=l+g.w*f,b=t+g.h*f;
  float u=g.x,v=g.y,U=u+g.w,B=v+g.h;
  push(l,t,color,u,v);push(r,t,color,U,v);push(r,b,color,U,B);
  push(l,t,color,u,v);push(r,b,color,U,B);push(l,b,color,u,B);
  x+=g.advance*f;
 }
}
#include "debris_fx.hpp"
struct Renderer {
 DebrisFx debrisFx;
 Instance clouds[1200];
 FastenerVisuals hardware;
 u32 offscreen,targets[2];
 void releaseTarget(){
  glBindFramebuffer(0x8d40,0);
  if(offscreen)glDeleteFramebuffers(1,&offscreen);
  glDeleteTextures(2,targets);
  offscreen=targets[0]=targets[1]=0;
 }
 bool createTarget(int w,int h){
  glGenFramebuffers(1,&offscreen);glBindFramebuffer(0x8d40,offscreen);
  glGenTextures(2,targets);
  for(int j=0;j<2;j++){
   glBindTexture(3553,targets[j]);
   glTexImage2D(3553,0,j?0x81a6:0x8058,w,h,0,j?0x1902:0x1908,j?0x1405:0x1401,nullptr);
   glTexParameteri(3553,0x2801,0x2600);glTexParameteri(3553,0x2800,0x2600);
   glFramebufferTexture2D(0x8d40,j?0x8d00:0x8ce0,3553,targets[j],0);
  }
  glDrawBuffer(0x8ce0);glReadBuffer(0x8ce0);
  bool ok=glCheckFramebufferStatus(0x8d40)==0x8cd5;
  glBindFramebuffer(0x8d40,0);return glGetError()==0&&ok;
 }
 Atmosphere air;
 u32 sky,main,glassProgram,shadow,flat,vao,buffer,depth,fb,ui,vertices,font;
 const Pose* shadowPoses;double shadowTime;
 Instance balls[2*MAX_N+MAX_SHOTS];
 Instance all[12*MAX_N+maxLeaves+10002],rims[4*MAX_N],panes[4*MAX_N+1024];int rimCount,wedges;
#include "visible_selection.hpp"
 bool init(){
#define LOAD(ret,name,...) if(!(gl##name=(decltype(gl##name))glAddress("gl"#name))){report("OpenGL 3.3 required: gl"#name);return false;}
  FUNCTIONS(LOAD)
#undef LOAD
  glassProgram=program(glassVertex,glassFragment);
  main=program(vs3d,fs3d);shadow=program(vs3d,"#version 330 core\nvoid main(){}");flat=program(vs2d,fs2d);
  sky=program(R"GL(#version 330 core
out float y;
void main(){
 vec2 v=vec2(gl_VertexID==1?3.:-1.,gl_VertexID==2?3.:-1.);
 y=v.y;gl_Position=vec4(v,0.,1.);
})GL",R"GL(#version 330 core
in float y;
out vec4 color;
void main(){color=vec4(mix(vec3(.795,.884,.968),vec3(.49,.70,.90),smoothstep(.42,1.12,y)),1.);}
)GL");
  if(!sky||!main||!shadow||!flat||!glassProgram)return false;
  glGenVertexArrays(1,&vao);glBindVertexArray(vao);glGenBuffers(1,&buffer);glBindBuffer(0x8892,buffer);
  for(int i=0;i<3;i++){glEnableVertexAttribArray(i);glVertexAttribPointer(i,i?4:3,0x1406,0,sizeof(Instance),i==0?0:i==1?12:28);glVertexAttribDivisor(i,1);}
  glGenTextures(1,&depth);glBindTexture(3553,depth);
  glTexImage2D(3553,0,0x81a6,2048,2048,0,0x1902,0x1405,nullptr);
  glTexParameteri(3553,0x2801,0x2600);glTexParameteri(3553,0x2800,0x2600);
  for(int k=0;k<8;k++){
   glEnableVertexAttribArray(3+k);glVertexAttribPointer(3+k,3,0x1406,0,sizeof(Instance),44+k*sizeof(V));glVertexAttribDivisor(3+k,1);
  }
  glEnableVertexAttribArray(11);glVertexAttribPointer(11,4,0x1406,0,sizeof(Instance),44+8*sizeof(V));glVertexAttribDivisor(11,1);
  for(int k=0;k<2;k++){
   glEnableVertexAttribArray(12+k);glVertexAttribPointer(12+k,3,0x1406,0,sizeof(Instance),44+8*sizeof(V)+sizeof(Q)+k*sizeof(V));glVertexAttribDivisor(12+k,1);
  }
  glEnableVertexAttribArray(14);glVertexAttribPointer(14,3,0x1406,0,sizeof(Instance),sizeof(Instance)-sizeof(V)-sizeof(Q));glVertexAttribDivisor(14,1);
  glEnableVertexAttribArray(15);glVertexAttribPointer(15,4,0x1406,0,sizeof(Instance),sizeof(Instance)-sizeof(Q));glVertexAttribDivisor(15,1);
  glGenFramebuffers(1,&fb);glBindFramebuffer(0x8d40,fb);
  glFramebufferTexture2D(0x8d40,0x8d00,3553,depth,0);glDrawBuffer(0);glReadBuffer(0);
  if(glCheckFramebufferStatus(0x8d40)!=0x8cd5){report("Depth buffer unavailable");return false;}
  if(!initPicking()){report("Selection buffer unavailable");return false;}
  glBindFramebuffer(0x8d40,0);
  glGenVertexArrays(1,&ui);glBindVertexArray(ui);glGenBuffers(1,&vertices);glBindBuffer(0x8892,vertices);
  for(int i=0;i<3;i++){glEnableVertexAttribArray(i);glVertexAttribPointer(i,i==2?4:2,i==2?0x1401:0x1406,i==2,sizeof(Vertex),i*8);}
  atlas[0]=255;int index=0;
  for(usize i=0;i<sizeof(glyphs);){
   const byte* a=glyphs+i;int c=a[0]+256*a[1];
   Glyph& g=table[c];g={2+48*(index%20),2+48*(index/20),a[2],a[3],a[4]-128,a[5]-128,a[6]*.25f};i+=7;
   for(int y=0;y<g.h;y++)for(int x=0;x<g.w;x++)atlas[(g.y+y)*1024+g.x+x]=glyphs[i++];index++;
  }
  glGenTextures(1,&font);glBindTexture(3553,font);
  glTexImage2D(3553,0,0x8229,1024,1024,0,0x1903,0x1401,atlas);
  glTexParameteri(3553,0x2801,0x2601);glTexParameteri(3553,0x2800,0x2601);
  return true;
 }
 void vec(u32 pr,const char* name,V v,float w){glUniform4f(glGetUniformLocation(pr,name),v.x,v.y,v.z,w);}
 // Expand recorded impacts into a deterministic, depth-tested particle
 // field at playback time. No integration state depends on the frame rate.
 int effects(Instance* out,const ShardWorld& d,float time){
  int count=0;const auto& log=d.log;
  int end=log.first(time+.000001f);
  for(int j=maxv(log.first(time-2.25f),end-2400);j<end;j++){
   auto& c=log.cues[j];float age=time-c.time;
   if(c.type==CRACK)continue; // a seam opening is not a dust emitter
   bool sparks=c.type==SPARK;
   if(!sparks&&(!d.opt.air.factor()||!d.opt.detail.dust||c.kind==3||c.kind==5))continue;
   if(!sparks&&c.type==STRIKE&&c.power<.2f)continue;
   if(age<0||age>(sparks?.46f:2.25f))continue;
   float strength=c.power*(c.type==STRIKE?.45f:1.f);
   int amount=sparks?12:2+int(9*strength);
   for(int a=0;a<amount&&count<10000;a++){
    u32 seed=j*2371479u+a*61u;
    float life=(sparks?.46f:2.25f)*(.45f+.55f*rnd(seed));
    if(age>=life)continue;
    float t=age/life,fade=1-t;
    V v={2*rnd(seed+1)-1,2*rnd(seed+2)-.75f,2*rnd(seed+3)-1};
    v=(v+c.normal*.32f)*(sparks?3+4*rnd(seed+4):.25f+1.5f*strength);
    float air=d.opt.air.factor();
    V p=c.p+v*(sparks?age:(.075f+.10f*rnd(seed+9)+age/(1+age*1.6f*air)));
    p.y+=sparks?-4.9f*age*age:.35f*age;
    if(p.y<0&&sparks)continue;
    float size=sparks?.013f+.008f*fade:(.09f+.47f*strength)*(.5f+1.25f*t)*(.68f+.6f*rnd(seed+5));
    float opacity=sparks?fade:minv(.11f,.014f+.055f*strength)*fade*fade*minv(1.f,air);
    auto& fx=out[count++];fx={};fx.pose.p=p;fx.half=size;fx.shade=opacity;fx.mode=sparks?-4.f:-3.f;
    fx.nodes[0]=v+V{0,-9.8f*age,0};
    fx.nodes[1]=c.kind==1?V{.8f,.49f,.31f}:glazing(c.kind)||c.kind==7?V{.79f,.95f,1}:V{.84f,.78f,.69f};
   }
  }
  return count;
 }
 // Render-only stitching for a continuous wall with the grid switched off.
 // A pin belongs to at most eight cells. Use the original joint endpoints
 // and their recorded failure times, never the solver's final neighbour list.
 struct Stitch {
  int root;V sum;int count;
 } vertices3d[MAX_N*8];
 int group(int id)const{
  while(vertices3d[id].root!=id)id=vertices3d[id].root;
  return id;
 }
 void stitch(const Masonry& graph,const NodeShape* cells,const FractureLog& log,float time,int count,const Scene& scene,bool hideGrid){
  for(int i=0;i<8*count;i++)vertices3d[i]={i,{},0};
  for(int k=0;k<graph.count;k++){
   const auto& j=graph.joints[k];
   bool graphSteel=scene.surface[j.a].kind==3&&scene.surface[j.b].kind==3;
   if(!hideGrid&&!graphSteel)continue;
   if((cells[j.a].broken|cells[j.b].broken)&NodeShape::rubble)continue;
   if(log.marks[j.a].face[2*j.axis]<=time)continue;
   for(int q=0;q<4;q++){
    if(log.lost[j.a][2*j.axis][q]<=time)continue;
    int a=NodeLattice::corner(j.axis,q),b=a^(1<<j.axis);
    V gap=cells[j.a].p[a]-cells[j.b].p[b];
    if(!graphSteel&&dot(gap,gap)>.024f*.024f)continue;
    int left=group(8*j.a+a),right=group(8*j.b+b);
    vertices3d[right].root=left;
   }
  }
  for(int i=0;i<count;i++){
   V center=cells[i].center();
   for(int q=0;q<8;q++){
    auto& vertex=vertices3d[group(8*i+q)];
    V p=cells[i].p[q];
    vertex.sum+=p+(p-center)*((pitch-blockSide)/blockSide);
    vertex.count++;
   }
  }
 }
 // Along a slender steel member, interpolate the two cross sections
 // with a common tangent on each joined end. Fully torn pins never
 // contribute to the curve. Evaluate from the sampled frame for seeking.
 bool curve(Instance& obj,int i,const Scene& s,const NodeShape* cells,const Masonry& graph,
            const FractureLog& log,float time){
  int axis=-1;
  V delta[2]={};
  obj.detail.x=0;obj.pose.p={};
  auto tangent=[](const NodeShape& cell,int a){
   V v={};
   for(int k=0;k<8;k++)v+=cell.p[k]*((k&(1<<a))?.25f:-.25f);
   return v;
  };
  for(int side=0;side<6;side++){
   int id=graph.link[i][side];if(id<0)continue;
   const auto& joint=graph.joints[id];int j=joint.a==i?joint.b:joint.a;
   if(s.surface[j].kind!=3||cells[j].broken&NodeShape::rubble||log.profile(i,side,time))continue;
   if(axis>=0&&axis!=joint.axis)return false;
   axis=joint.axis;
   V adjust=(tangent(cells[j],axis)-tangent(cells[i],axis))*.5f;
   delta[side&1]=adjust*minv(1.f,.23f/maxv(.00001f,len(adjust)));
  }
  if(axis<0||dot(delta[0],delta[0])+dot(delta[1],delta[1])<.000025f)return false;
  obj.detail.x=float(axis+1);obj.pose.p=delta[1];obj.bend=delta[0];
  return true;
 }
 void draw(Camera& cam,Pose* pose,const Scene& scene,int selected,int w,int h,MapEditor* edit=nullptr,const NodeShape* cells=nullptr,const ShardWorld* d=nullptr,double time=0,bool hideGrid=false,
           const Flight* flights=nullptr,const Options* settings=nullptr,const Masonry* graph=nullptr,u32 target=0,
           int selectedShot=-1,const Q* bodyColors=nullptr,const Q* shotColors=nullptr,const Connections* links=nullptr,bool live=false,const byte* liveEnds=nullptr){
  auto tint=[&](int slot)->Q{
   if(!scene.recipes.has(slot))return {};
   u32 c=scene.recipes.get(slot).color;
   return {(c>>16)/255.f,((c>>8)&255)/255.f,(c&255)/255.f,1.f};
  };
  // Instance pigment alpha normally encodes a material (0..1).
  // A value of 2 selects the map shader without changing the model.
  auto mapped=[](Q c){c.w=2;return c;};
  auto bodyTint=[&](int i){return bodyColors?mapped(bodyColors[i]):tint(scene.recipe[i]);};
  bool detailed=flights&&settings&&!settings->nodes&&!bodyColors&&!live&&!edit;
  bool physical=d&&!cells&&settings&&settings->slabChips();
  bool joined=cells&&d&&graph;
  if(joined)stitch(*graph,cells,d->log,time,scene.n,scene,hideGrid);
  int shots=0,ghosts=0,woodEnds=0;rimCount=wedges=0;
  if(settings)for(int k=0;k<scene.count;k++){
   auto e=live?scene.events[k]:scene.inWorld(scene.events[k]);if(!e.projectile)continue;
   if(flights&&(!flights[k].count||time<e.delay))continue;
   V center=flights?flights[k].sample(time,live?*settings:scene.inWorld(*settings)).p:launch(e).p;
   balls[shots++]={{center,{0,0,0,1}},e.ballRadius(),1,k==selectedShot?1.f:0.f,float(e.material?8+e.material:18)};
   if(scene.recipes.has(e.ball.recipe)){
    balls[shots-1].mode=float(9+scene.recipes.get(e.ball.recipe).surface.kind);
    balls[shots-1].tint=tint(e.ball.recipe);
   }
   if(shotColors)balls[shots-1].tint=mapped(shotColors[k]);
  }
  auto drawProfile=[&](Paint ink,Pose pose,float highlight,int start,Q color){
   Profile g=ink.profile();
   for(int k=0;k<g.count;k++){
    const auto& box=g.boxes[k];
    auto& v=all[start+k];
    v={{pose.p+rotate(pose.q,box.center),pose.q},.5f,1.f,highlight,float(ink.surface.kind)};
    v.detail.z=4;v.nodes[0]=box.half;v.tint=color;
   }
   return g.count;
  };
  int n=0,glass=0;
  // Canonicalise the material frame so X follows a member's grain.
  // The actual profile rectangles keep their individual offsets and voids.
  auto memberBox=[&](int i,Instance obj){
   int mat=scene.surface[i].kind;
   if(glazing(mat)&&!bodyColors){panes[glass++]=obj;return;}
   int axis=scene.member[i].axis();
   int mask=liveEnds?liveEnds[i]:detailed?debrisFx.exposed(i,time):0;
   int ends=(mask>>(2*(axis-1)))&3;
   V h=obj.nodes[0];
   Q turn=axis==2?axisTurn({0,0,1},1.570796327f):axis==3?axisTurn({0,1,0},-1.570796327f):Q{0,0,0,1};
   if(axis==2)h={h.y,h.x,h.z};
   if(axis==3)h={h.z,h.y,h.x};
   obj.pose.q=normalized(spin(obj.pose.q,turn));obj.nodes[0]=h;
   if(!ends||bodyColors){all[n++]=obj;return;}
   for(int k=0;k<8;k++)obj.nodes[k]=obj.pose.p+rotate(obj.pose.q,{k&1?h.x:-h.x,k&2?h.y:-h.y,k&4?h.z:-h.z});
   V home=rotate(unturn(spin(scene.rotation(i),turn)),scene.center(i));
   float rough=mat==2?1.f:mat==3?.7f:mat==5?.32f:.89f;
   obj.pose.q={float(fl(home.x/h.x+.5f)),float(fl(home.y/h.y+.5f)),float(fl(home.z/h.z+.5f)),rough};
   obj.half=-2;obj.detail={0,float(ends),4,rnd(87*i+19)};
   for(int side=0;side<2;side++)if(ends&(1<<side))obj.splits[side].x=16777215.f;
   if(mat==2){if(rimCount!=woodEnds)rims[rimCount]=rims[woodEnds];rimCount++;rims[woodEnds++]=obj;}
   else rims[rimCount++]=obj;
  };
  for(int i=0;i<scene.n;i++){
   if(physical&&d->replaced(i,time))continue;
   float highlight=selected==i?1.f:0.f;
   if(edit){
    Cell c=gridCell(scene.home[i],scene.phase);
    if(!edit->inSlice(scene,i))continue;
    if(edit->selected(scene,i))highlight=(edit->movingXZ||edit->transform.active||edit->dock.show)&&edit->blocked?4.f:2.f;
    if(edit->partBrush()&&edit->partTarget(i))highlight=edit->tool==ERASE?4.f:2.f;
    if(edit->tool==FIXTURE&&!edit->blocked&&!edit->overflow&&edit->object<5&&inside(c)&&edit->planned[address(c)])continue;
   }
   if(scene.member[i].profile()){
    int start=n,count=drawProfile(scene.paint(i),pose[i],highlight,n,bodyTint(i));
    for(int k=0;k<count;k++)memberBox(i,all[start+k]);
    continue;
   }
   if(scene.part[i]&&!(cells&&(cells[i].broken&NodeShape::rubble))){
    int start=n,paneStart=glass;
    drawFixture(all,n,panes,glass,scene.part[i],pose[i],cells?cells+i:nullptr,highlight,scene.diameter[i]?scene.diameter[i]:pitch);
    if(bodyColors){
     for(int j=start;j<n;j++)all[j].tint=bodyTint(i);
     for(int j=paneStart;j<glass;j++)panes[j].tint=bodyTint(i);
    }
    continue;
   }
   if(scene.form[i]==SPHERE){
    balls[shots++]={pose[i],.5f*scene.side(i),1,highlight,float(9+scene.surface[i].kind)};balls[shots-1].tint=bodyTint(i);
    continue;
   }
   if(!cells&&(scene.member[i].kind==BEAM||scene.member[i].kind==COLUMN)&&!scene.mitre[i].any()){
    Instance obj={pose[i],.5f,1.f,highlight,float(scene.surface[i].kind)};
    obj.detail={0,0,4,rnd(87*i+19)};obj.nodes[0]=scene.halfSize(i);obj.tint=bodyTint(i);
    memberBox(i,obj);continue;
   }
   float tone=scene.surface[i].kind+((scene.home[i].y>(scene.preset==2?9.6f:scene.preset==1?17.4f:50.f)||scene.home[i].y<.56f)?.5f:0.f);
   float shade=.94f+.12f*rnd(i*7547);
   if(physical&&scene.member[i].kind==SLAB){shade=1.f;tone=float(scene.surface[i].kind);}
   if(cells&&(cells[i].broken&NodeShape::rubble)){
    continue; // draw loose chips in the fragment batch
   }else{
    all[n]={pose[i],cells?-1.f:.5f*scene.side(i),shade,highlight,tone};all[n].tint=bodyTint(i);
    int mask=d&&cells?(d->log.exposed(i,time)|(d->log.marks[i].crackFaces<<6)):0;
    bool torn=detailed&&(physical||debrisFx.style.secondary)&&scene.member[i].kind;
    if(torn){
     mask=debrisFx.exposed(i,time);
     if(mask)mask|=(63^(mask&63))<<6;
    }
    // Faces behind chipped lips are still inside the joined wall.
    // Avoid bright strips of exterior paint in a deep cavity.
    if(graph&&cells&&d)for(int side=0;side<6;side++)
     if(graph->link[i][side]>=0&&!(mask&(1<<side)))mask|=1<<(18+side);
    all[n].detail={d&&cells?d->log.crack(i,time):torn&&mask?.67f:0.f,float(mask),hideGrid?1.f:0.f,rnd(87*i+19)};
    bool metal=cells&&scene.surface[i].kind==3;
    if(metal)all[n].detail.z=1;
    if(hideGrid||metal){all[n].shade=1;all[n].mode=float(scene.surface[i].kind);if(!cells&&!scene.form[i]&&!scene.shifted(i))all[n].half=.3f;}
    if(scene.mitre[i].any()){
     all[n].half=-1;all[n].detail.z=4;mitreCorners(scene.paint(i),pose[i],all[n].nodes);
    }else if(scene.form[i]==CUBOID){all[n].detail.z=4;all[n].nodes[0]=scene.halfSize(i);}
    else if(prismForm(scene.form[i])){all[n].detail.z=float(scene.form[i]);all[n].half=.5f*scene.side(i);}
    if(cells)for(int j=0;j<8;j++){
     V p=cells[i].p[j];
     if(joined&&(hideGrid||metal)){
      const auto& vertex=vertices3d[group(8*i+j)];
      p=vertex.sum*(1.f/vertex.count);
     }
     all[n].nodes[j]=p;
    }
    int rim=d&&cells?d->log.rim(i,time):0;
    float rough=laws[scene.surface[i].kind].roughness;
    int opened=0;
    bool ductile=metal||scene.surface[i].kind==2;
    if(cells&&d&&(rough>=.20f||ductile)){
     for(int side=0;side<6;side++){
      int bits=d->log.profile(i,side,time);
      auto& v=all[n].splits[side&1];
      (side<2?v.x:side<4?v.y:v.z)=float(bits);
      opened|=bits;
     }
    }
    // The same torn-edge tessellation as the nodal model. Both sides
    // use matching coordinates in the original plate, even after rotation.
    bool slab=physical&&torn&&scene.member[i].kind==SLAB&&rough>=.20f&&scene.surface[i].kind!=3;
    if(slab&&(mask&63)){
     V h=scene.halfSize(i);
     for(int k=0;k<8;k++)all[n].nodes[k]=pose[i].p+rotate(pose[i].q,{k&1?h.x:-h.x,k&2?h.y:-h.y,k&4?h.z:-h.z});
     for(int side=0;side<6;side++)if(mask&(1<<side)){
      int j=debrisFx.neighbor[i][side];
      bool crushed=d->replaced(j,time);
      if(crushed)rim|=1<<side;
      // Reconstruct the four original attachment points on the two
      // lips independently. The 6-bit fields are shared with Nodes+.
      int axis=side/2,packed=0;
      V shift=directionOf(1+axis)*(component(scene.span[i],1+axis)*(side&1?-1.f:1.f));
      for(int q=0;q<4;q++){
       int bits=(side&1?0:1<<axis)|((q&1)<<(axis==0?1:0))|((q>>1)<<(axis==2?1:2));
       V r={bits&1?h.x:-h.x,bits&2?h.y:-h.y,bits&4?h.z:-h.z};
       V other=pose[j].p+rotate(pose[j].q,r-shift);
       float gap=len(all[n].nodes[bits]-other);
       float relative=gap/maxv(.001f,component(scene.span[i],axis+1));
       int amount=crushed?63:clamp(int(8+210*root(minv(1.f,relative))),8,63);
       packed|=amount<<(6*q);
      }
      auto& v=all[n].splits[side&1];
      (side<2?v.x:side<4?v.y:v.z)=float(packed);
      opened=1;
     }
    }
    bool curved=metal&&joined&&curve(all[n],i,scene,cells,*graph,d->log,time);
    if(opened||curved){
     auto& edge=rims[rimCount++];edge=all[n];
     edge.detail.y=float(mask|(rim<<12));
     edge.half=-2;
     V home=scene.home[i]*(2.f/pitch);
     if(slab){
      V p=rotate(unturn(scene.rotation(i)),scene.center(i)),h=scene.halfSize(i);
      home={p.x/h.x,p.y/h.y,p.z/h.z};
     }
     edge.pose.q={float(fl(home.x+.5f)),float(fl(home.y+.5f)),float(fl(home.z+.5f)),ductile?1.f:minv(1.f,rough*3.f)};
     if(scene.surface[i].kind==2&&(edge.splits[0].x||edge.splits[1].x)){
      Instance tmp=rims[woodEnds];rims[woodEnds++]=edge;edge=tmp;
     }
    }else if(glazing(scene.surface[i].kind)&&!bodyColors){
     panes[glass++]=all[n];panes[glass-1].mode=float(scene.surface[i].kind);
    }else n++;
   }
  }
  if(edit&&edit->tool==FIXTURE&&!edit->overflow)for(int k=0;k<edit->amount;k++){
   auto ink=edit->inks[k];if(!ink.part||(!edit->action(scene,k)&&edit->object>=5))continue;
   Pose at={solidCenter(position(edit->plan[k],scene.phase),ink),ink.rotation()};
   drawFixture(all,n,panes,glass,ink.part,at,nullptr,2,ink.diameter?ink.diameter:pitch);
  }
  // Only for dense live previews. At a diameter below four pixels the
  // chipped edge is subpixel. Keep the actual pose, material and extents.
  // Glazing always uses its cut polygon and the transparent pass.
  auto small=[&](const ShardWorld::Fragment& a){
   return !a.sides&&!glazing(scene.surface[a.owner].kind)&&
          a.radius*cam.focal*h<2*dot(a.pose.p-cam.p,cam.d);
  };
  bool dense=live&&d&&d->enabled&&d->live>=4096;
  if(dense)for(int k=0;k<d->used;k++){
   auto& a=d->parts[k];if(a.dead||!small(a))continue;
   auto& obj=all[n++];
   obj={a.pose,a.radius,.83f+.21f*rnd(u32(a.seed)*97),0,float(scene.surface[a.owner].kind)};
   obj.tint=bodyTint(a.owner);obj.nodes[0]=a.half;obj.detail.z=4;
  }
  all[n]={{{},{0,0,0,1}},0,1,0,-1};
  // This scratch range is reused for particles after both solid passes.
  int fragments=0,slivers=0,glassChips=0;
  Instance* tail=all+sizeof(all)/sizeof(*all);
  auto piece=[&](int owner,Pose at,V half,u32 seed,int missing,const ShardWorld::Fragment* shape=nullptr){
   int kind=scene.surface[owner].kind;
   auto& obj=(kind==2||kind==3)?*(tail-++slivers):all[n+1+fragments++];
   obj={at,-1.25f,.83f+.21f*rnd(seed),selected==owner?1.f:0.f,float(kind)};
   obj.tint=bodyTint(owner);obj.detail={0,63,1,rnd(seed+1)};
   if(!physical&&(glazing(kind)||kind==7))half.z*=.38f+.62f*rnd(seed+31);
   obj.nodes[0]=half;
   obj.nodes[1]=unit({rnd(seed+2)-.5f,rnd(seed+3)-.5f,rnd(seed+4)-.5f});
   obj.nodes[2]={minv(1.25f,laws[kind].roughness*3.2f),float(missing),0};
   if(shape&&shape->sides){
    obj.detail={shape->half.z,float(shape->sides),6,rnd(seed+1)};
    static_assert(sizeof(shape->edge)==sizeof(obj.nodes));
    memcpy(obj.nodes,shape->edge,sizeof(obj.nodes));
   }
   if(glazing(kind)&&!bodyColors){
    auto& first=all[n+1+glassChips++];
    Instance temp=first;first=obj;obj=temp;
   }
   if(kind==0||kind==1||kind==6||kind==7){
    wedges++;
    obj.nodes[2].z=1;
   }
  };
  if(d&&d->enabled){
   if(live){
    for(int k=0;k<d->used;k++){
     const auto& a=d->parts[k];
     if(!a.dead&&(!dense||!small(a)))piece(a.owner,a.pose,a.half,u32(a.seed)*97,a.cornerBit,&a);
    }
   }else for(int k=0;k<d->track.visible;k++){
    const auto& sample=d->track.view[k];auto& a=d->parts[sample.id];
    piece(a.owner,sample.pose,a.half,u32(a.seed)*97,a.cornerBit,&a);
   }
  }else if(cells){
   constexpr float r=NodeLattice::chip;
   for(int i=0;i<scene.n;i++)if(cells[i].broken&NodeShape::rubble)
    for(int j=0;j<8;j++)piece(i,{cells[i].p[j],{0,0,0,1}},{r,r,r},(8*i+j)*97,0);
  }
  if(detailed)debrisFx.render(scene,*settings,time,piece,clouds);
  int pending=0;
  if(edit){
   if(edit->level>0&&(!edit->onSurface||edit->slice))
    all[n+1+pending++]={{{0,edit->level*pitch+.002f,0},{0,0,0,1}},0,1,0,-2};
   for(int k=0;k<edit->amount;k++){
    if(edit->tool==FIXTURE&&!edit->blocked&&!edit->overflow&&!edit->removeAt(k))continue;
    if(!edit->action(scene,k)&&!edit->overflow&&!edit->blocked)continue;
    V p=position(edit->plan[k],scene.phase);
    int id=edit->at(edit->plan[k]);
    Paint ink=edit->tool==ERASE&&id>=0?scene.paint(id):edit->inks[k];
    if(id>=0&&scene.form[id]==CUBOID&&(edit->tool==ERASE||edit->tool==COAT||edit->tool==FILL))
     p=scene.home[id];
    float highlight=(edit->removeAt(k)||edit->blocked||edit->overflow)?4.f:3.f;
    p=solidCenter(p,ink);
    if(ink.member.profile()){
     pending+=drawProfile(ink,{p,ink.rotation()},highlight,n+1+pending,tint(ink.recipe));
    }else if(ink.form==SPHERE){
     auto& obj=balls[shots+ghosts++];
     obj={{p,ink.rotation()},ink.side()*.5f+.003f,1.f,highlight,float(9+ink.surface.kind)};
     obj.tint=tint(ink.recipe);
    }else{
     all[n+1+pending++]={{p,ink.rotation()},ink.side()*.5f+.003f,1.f,highlight,float(ink.surface.kind)};
     if(ink.mitre.any()){
      all[n+pending].half=-1;mitreCorners(ink,{p,ink.rotation()},all[n+pending].nodes);
     }else if(ink.form==CUBOID)all[n+pending].nodes[0]=ink.span*.5f;
     all[n+pending].detail.z=float(ink.form);all[n+pending].tint=tint(ink.recipe);
    }
   }
  }
  glBindVertexArray(vao);glBindBuffer(0x8892,buffer);
  auto drawDetails=[&](int skip){
   hardware.draw(scene,pose,edit,links,time);
   if(rimCount){
    glBufferData(0x8892,sizeof(Instance)*rimCount,rims,0x88e0);
    glDrawArraysInstanced(4,0,36*64,rimCount);
    if(woodEnds)glDrawArraysInstanced(4,36*64,2*49*9,woodEnds);
   }
   if(fragments>skip){
    glBufferData(0x8892,sizeof(Instance)*(fragments-skip),all+n+1+skip,0x88e0);
    glDrawArraysInstanced(4,0,36*4,fragments-skip);
   }
   if(slivers){
    glBufferData(0x8892,sizeof(Instance)*slivers,tail-slivers,0x88e0);
    glDrawArraysInstanced(4,0,36*16,slivers);
   }
   if(!shots)return;
   glBufferData(0x8892,sizeof(Instance)*shots,balls,0x88e0);
   glDrawArraysInstanced(4,0,40*24*6,shots);
  };
  // The light projection is fixed in world space. Orbiting a published
  // preview does not move the light or the objects. A new snapshot,
  // editor draw or replay invalidates the depth map.
  bool reuse=live&&shadowPoses==pose&&shadowTime==time;
  shadowPoses=live?pose:nullptr;shadowTime=time;
  glEnable(0x0b71);glDisable(0x0be2);
  if(!reuse){
   glBindFramebuffer(0x8d40,fb);glViewport(0,0,2048,2048);
   glClear(0x100);glUseProgram(shadow);glUniform1i(glGetUniformLocation(shadow,"pass"),1);
   drawDetails(glassChips);
  }
  glBufferData(0x8892,sizeof(Instance)*(n+1+pending),all,0x88e0);
  if(!reuse)glDrawArraysInstanced(4,0,36,n);
  glBindFramebuffer(0x8d40,target);glViewport(0,0,w,h);
  glClearColor(.675f,.801f,.924f,1);glClear(0x4100);glDisable(0xb71);glUseProgram(sky);glDrawArrays(4,0,3);glEnable(0xb71);glUseProgram(main);
  glBindTexture(3553,depth);vec(main,"eye",cam.p,cam.xoff);vec(main,"forward",cam.d,0);
  vec(main,"rightAxis",cam.r,2.f*cam.focal*h/w);vec(main,"upAxis",cam.u,2.f*cam.focal);
  vec(main,"mist",{air.start/scene.dims.unit(),air.end/scene.dims.unit(),float(air.fog)},0);
  V shift=lattice(scene.phase);vec(main,"workspace",{shift.x,shift.z,scene.dims.grid/scene.dims.unit()},edit?(edit->construction||edit->continuous()||edit->tool==SELECT?2.f:1.f):0.f);
  glDrawArraysInstanced(4,0,36,n+1);drawDetails(glassChips);
  // Multiply the background by per-channel transmission, then add
  // surface reflections. No readback and no double tint at the exit.
  auto optical=[&](const Instance* items,int count,int vertices){
   glUseProgram(glassProgram);
   vec(glassProgram,"eye",cam.p,cam.xoff);vec(glassProgram,"forward",cam.d,0);
   vec(glassProgram,"rightAxis",cam.r,2.f*cam.focal*h/w);vec(glassProgram,"upAxis",cam.u,2.f*cam.focal);
   vec(glassProgram,"optics",{scene.dims.unit(),0,0},0);
   glBufferData(0x8892,sizeof(Instance)*count,items,0x88e0);
   glEnable(0x0be2);glDepthMask(0);
   for(int pass=0;pass<2;pass++){
    glUniform1i(glGetUniformLocation(glassProgram,"reflection"),pass);
    glBlendFunc(pass?1:0,pass?1:0x0300);
    glDrawArraysInstanced(4,0,vertices,count);
   }
   glDepthMask(1);glDisable(0x0be2);glBlendFunc(0x0302,0x0303);glUseProgram(main);
  };
  if(glass&&!bodyColors)optical(panes,glass,36);
  else if(glass){
   // Blending readings through a pane would create a spurious third value.
   if(!bodyColors){glEnable(0x0be2);glBlendFunc(0x0302,0x0303);glDepthMask(0);}
   glBufferData(0x8892,sizeof(Instance)*glass,panes,0x88e0);
   glDrawArraysInstanced(4,0,36,glass);glDepthMask(1);glDisable(0x0be2);
  }
  if(glassChips&&physical)optical(all+n+1,glassChips,144);
  else if(glassChips){
   glEnable(0x0be2);glBlendFunc(0x0302,0x0303);glDepthMask(0);
   glBufferData(0x8892,sizeof(Instance)*glassChips,all+n+1,0x88e0);
   glDrawArraysInstanced(4,0,36*4,glassChips);
   glDepthMask(1);glDisable(0x0be2);
  }
  if((d||detailed)&&!bodyColors){
   int particles=detailed?debrisFx.clouds:effects(all+n+1,*d,time);
   if(particles){
    glEnable(0x0be2);glBlendFunc(0x0302,0x0303);glDepthMask(0);
    glBufferData(0x8892,sizeof(Instance)*particles,detailed?clouds:all+n+1,0x88e0);
    glDrawArraysInstanced(4,0,6,particles);glDepthMask(1);
   }
  }
  if(ghosts){
   glEnable(0x0be2);glBlendFunc(0x0302,0x0303);
   glBufferData(0x8892,sizeof(Instance)*ghosts,balls+shots,0x88e0);
   glDrawArraysInstanced(4,0,40*24*6,ghosts);
  }
  if(pending){
   glEnable(0x0be2);glBlendFunc(0x0302,0x0303);
   glBufferData(0x8892,sizeof(Instance)*pending,all+n+1,0x88e0);
   glDrawArraysInstanced(4,0,36,pending);
  }
 }
 void overlay(){
  glDisable(0x0b71);glEnable(0x0be2);glBlendFunc(0x0302,0x0303);
  glUseProgram(flat);vec(flat,"size",{W,Ht,0},0);glBindTexture(3553,font);glBindVertexArray(ui);
  glBindBuffer(0x8892,vertices);glBufferData(0x8892,nv*sizeof(Vertex),triangles,0x88e0);glDrawArrays(4,0,nv);nv=0;
 }
};
