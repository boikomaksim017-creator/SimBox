#pragma once
// Draw the entry surface once. All dimensions in the instance buffer are
// solver lengths. The fragment program converts the optical path to metres.
static const char glassVertex[]=R"GL(#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec4 rotation;
layout(location=2) in vec4 stone;
layout(location=3) in vec3 nodes[8];
layout(location=11) in vec4 detail;
layout(location=15) in vec4 pigment;
uniform vec4 eye,forward,rightAxis,upAxis;
out vec3 localPoint;
flat out vec3 extent,faceNormal,localEye;
flat out mat3 basis;
flat out vec4 paint;
flat out float mark;
flat out int count;
flat out vec4 polygon[6];
vec3 rotatePoint(vec3 p){
 return p+2.*cross(rotation.xyz,cross(rotation.xyz,p)+rotation.w*p);
}
vec2 vertex2(int i){
 int a=i*2,b=a+1;
 return vec2(nodes[a/3][a%3],nodes[b/3][b%3]);
}
void main(){
 basis=mat3(rotatePoint(vec3(1,0,0)),rotatePoint(vec3(0,1,0)),rotatePoint(vec3(0,0,1)));
 vec3 center=position;
 count=detail.z==6.?int(detail.y):0;
 mark=stone.z;paint=pigment;
 int k=gl_VertexID%6;
 float x=k==1||k==2||k==4?1.:-1.,y=k==2||k>=4?1.:-1.;
 vec3 at;
 if(count>0){
  for(int j=0;j<6;j++)polygon[j]=vec4(vertex2(2*j),vertex2(2*j+1));
  int id=gl_VertexID%12,i=gl_VertexID/12;
  vec2 a=vertex2(i%count),b=vertex2((i+1)%count);
  vec2 p=id<6?(id%3==0?vec2(0.):id%3==1?a:b):(x<0.?a:b);
  float z=id<6?(id<3?-1.:1.):y;
  extent=vec3(0.,0.,detail.x);
  localPoint=i<count?vec3(p,z*detail.x):vec3(0.);
  faceNormal=id<6?vec3(0.,0.,z):normalize(vec3(b.y-a.y,a.x-b.x,1.e-12));
  at=center+basis*localPoint;
 }else{
  int face=gl_VertexID/6;
  faceNormal=vec3(0);faceNormal[face/2]=face%2==0?1.:-1.;
  vec3 u=faceNormal.yzx;
  vec3 p=faceNormal+x*u+y*cross(faceNormal,u);
  if(stone.x<0.){
   // Fixtures and deformed cells retain their actual eight vertices.
   // Their optical volume uses the local edge lengths.
   center=.5*(nodes[0]+nodes[7]);
   vec3 a=nodes[1]-nodes[0],b=nodes[2]-nodes[0],c=nodes[4]-nodes[0];
   extent=max(.5*vec3(length(a),length(b),length(c)),vec3(1.e-6));
   basis=mat3(a/(2.*extent.x),b/(2.*extent.y),c/(2.*extent.z));
   at=nodes[(p.x>0.?1:0)+(p.y>0.?2:0)+(p.z>0.?4:0)];
  }else{
   extent=detail.z==4.?nodes[0]:vec3(stone.x);
   at=center+basis*(p*extent);
  }
  localPoint=p*extent;
 }
 localEye=transpose(basis)*(eye.xyz-center);
 vec3 d=at-eye.xyz;float z=dot(d,forward.xyz);
 gl_Position=vec4(dot(d,rightAxis.xyz)*rightAxis.w+eye.w*z,
                  dot(d,upAxis.xyz)*upAxis.w,1.0007532*z-.24009,z);
}
)GL";
static const char glassFragment[]=R"GL(#version 330 core
in vec3 localPoint;
flat in vec3 extent,faceNormal,localEye;
flat in mat3 basis;
flat in vec4 paint;
flat in float mark;
flat in int count;
flat in vec4 polygon[6];
uniform vec4 optics;
uniform int reflection;
out vec4 color;
vec2 corner(int i){
 vec4 pair=polygon[i/2];return i%2==0?pair.xy:pair.zw;
}
void main(){
 vec3 ray=normalize(localPoint-localEye);
 float incidence=-dot(ray,faceNormal);
 // Trace inside the solid to the nearest exit plane. A convex prism
 // may be much narrower at the impact tip than at its centroid.
 vec3 travel=refract(ray,faceNormal,1./1.52);
 float path=1.e6,edge=1.e6;
 for(int k=0;k<3;k++){
  if(count>0&&k!=2)continue;
  float v=travel[k];
  if(abs(v)>1.e-7)path=min(path,(sign(v)*extent[k]-localPoint[k])/v);
  if(abs(faceNormal[k])<.5)
   edge=min(edge,(extent[k]-abs(localPoint[k]))/max(fwidth(localPoint[k]),1.e-7));
 }
 for(int j=0;j<count;j++){
  vec2 a=corner(j),b=corner((j+1)%count);
  vec2 n=vec2(b.y-a.y,a.x-b.x)/max(length(b-a),1.e-9);
  float gap=dot(n,a-localPoint.xy),v=dot(n,travel.xy);
  if(v>1.e-7)path=min(path,gap/v);
  if(dot(n,faceNormal.xy)<.99)edge=min(edge,gap/max(fwidth(gap),1.e-7));
 }
 if(incidence<=0.)discard;
 float metres=max(0.,path)*optics.x;
 float lip=1.-smoothstep(.05,1.1,edge);
 float F=.042+.958*pow(1.-clamp(incidence,0.,1.),5.);
 float reflectance=2.*F/(1.+F);
 vec3 sigma=vec3(3.35,1.02,1.60);
 if(paint.w>0.)sigma+=2.4*(1.-paint.rgb);
 vec3 transmittance=exp(-metres*sigma);
 float selected=mark>0.?.54:0.;
 if(reflection==0){
  color=vec4(transmittance*((1.-reflectance)*(1.-.49*lip)*(1.-selected)),1.);
 }else{
  vec3 reflected=basis*reflect(ray,faceNormal);
  vec3 sky=mix(vec3(.17,.24,.25),vec3(.86,.95,1.),smoothstep(-.07,.20,reflected.y));
  float sun=pow(max(0.,dot(reflected,normalize(vec3(-.59,1.,.8)))),120.);
  vec3 glint=sky*reflectance+vec3(.82*sun);
  vec3 cut=mix(vec3(.022,.15,.145),vec3(.62,.92,.92),smoothstep(.0,.68,reflected.y));
  vec3 body=vec3(.018,.075,.061)*(1.-transmittance);
  vec3 tint=mark==1.?vec3(1.,.44,.09):vec3(.06,.91,.85);
  color=vec4(mix(mix(glint+body,cut,.49*lip),tint,selected),0.);
 }
}
)GL";
