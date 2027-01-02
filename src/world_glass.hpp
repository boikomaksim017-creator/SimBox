// Inside ShardWorld. A sheet is cut in its material plane. Each point
// belongs to one footprint, extruded through the actual sheet thickness.
struct Polygon {
 V p[20];int n;
 void rect(V h){n=4;p[0]={-h.x,-h.y,0};p[1]={h.x,-h.y,0};p[2]=h;p[2].z=0;p[3]={-h.x,h.y,0};}
 void clip(V origin,V normal){
  V out[20];int m=0;
  for(int j=0;j<n;j++){
   V a=p[j],b=p[(j+1)%n];float da=dot(a-origin,normal),db=dot(b-origin,normal);
   if(da<=0)out[m++]=a;
   if((da<0&&db>0)||(da>0&&db<0))out[m++]=a+(b-a)*(da/(da-db));
  }
  n=m;for(int j=0;j<n;j++)p[j]=out[j];
 }
};
bool pane(Fragment parent,float load){
 int i=parent.owner,start=used;
 auto& c=cells[i];V h=parent.half;
 int depth=minv(3,opt.detail.depth);
 int budget=minv(opt.detail.limit-live,maxPieces-used-1);
 if(budget<8)return false;
 bool hardened=scene->surface[i].kind==tempered;
 V origin=rotate(unturn(parent.pose.q),c.contact);
 origin={clamp(origin.x,-.986f*h.x,.986f*h.x),clamp(origin.y,-.986f*h.y,.986f*h.y),0};
 float area=4*h.x*h.y;
 u32 salt=2971u*i+91;
 double total=0;
 auto emit=[&](Polygon poly){
  if(poly.n<3)return true;
  if(poly.n>12||used-start>=budget)return false;
  // Integrate area, first moments and in-plane covariance on a fan.
  // Local coordinates avoid cancellation on small edge fragments.
  double A=0,X=0,Y=0,XX=0,YY=0,XY=0;
  for(int k=1;k+1<poly.n;k++){
   V a=poly.p[k]-poly.p[0],b=poly.p[k+1]-poly.p[0];
   double x=a.x,y=a.y,z=b.x,w=b.y,s=.5*(x*w-y*z);
   A+=s;X+=s*(x+z)/3;Y+=s*(y+w)/3;
   XX+=s*(x*x+x*z+z*z)/6;YY+=s*(y*y+y*w+w*w)/6;
   XY+=s*(2*x*y+x*w+y*z+2*z*w)/12;
  }
  if(A<area*1.e-9)return true;
  X/=A;Y/=A;XX=XX/A-X*X;YY=YY/A-Y*Y;XY=XY/A-X*Y;
  V center=poly.p[0]+V{float(X),float(Y),0};
  float theta=.5f*float(atan2(2*XY,XX-YY));
  Q rot=axisTurn({0,0,1},theta);
  double gap=sqrt((XX-YY)*(XX-YY)+4*XY*XY);
  auto& f=parts[used++];f={};f.owner=i;f.level=depth;f.seed=used-1;f.sides=byte(poly.n);
  // A diagonal box with matching principal moments for the rigid solver.
  // The actual outline is retained for contact, drawing and Alembic.
  f.half={root(maxv(1.e-10f,float(1.5*(XX+YY+gap)))),root(maxv(1.e-10f,float(1.5*(XX+YY-gap)))),h.z};
  V r=rotate(parent.pose.q,center);
  f.pose={parent.pose.p+r,normalized(spin(parent.pose.q,rot))};f.axes();
  for(int k=0;k<poly.n;k++){
   V v=rotate(unturn(rot),poly.p[k]-center);
   f.edge[k]={v.x,v.y};f.radius=maxv(f.radius,len(V{v.x,v.y,h.z}));
  }
  total+=A;f.mass=float(A);f.beginLife(substep);
  return true;
 };
 bool ok=true;
 if(hardened){
  // Tempering supplies residual stress across the entire sheet. Jittered
  // Voronoi sites have bounded spacing and do not inherit grid seams.
  int goal=minv(budget,depth==1?112:depth==2?384:920);
  float span=(depth==1?.135f:depth==2?.073f:.043f)/opt.unitScale;
  goal=minv(goal,maxv(12,int(minv(1000.f,area/(span*span)))));
  int nx=clamp(int(root(goal*h.x/h.y)+.5f),1,goal),ny=goal/nx;
  // Keep the tempered pattern even at the minimum global limit.
  // A rounded 3 by 2 lattice would leave two of eight slots unused.
  if(nx*ny<8){nx=h.x>=h.y?4:2;ny=8/nx;}
  float dx=2*h.x/nx,dy=2*h.y/ny;
  auto site=[&](int x,int y){
   u32 k=salt+131*(y*nx+x);
   return V{dx*(x+.12f+.76f*rnd(k))-h.x,dy*(y+.12f+.76f*rnd(k+7))-h.y,0};
  };
  // All points are within this radius of a site in their own tile.
  float reach=1.77f*root(dx*dx+dy*dy);
  int rx=minv(nx,int(reach/dx)+1),ry=minv(ny,int(reach/dy)+1);
  for(int y=0;y<ny&&ok;y++)for(int x=0;x<nx&&ok;x++){
   V here=site(x,y);Polygon poly;poly.rect(h);
   for(int a=maxv(0,y-ry);a<=minv(ny-1,y+ry)&&ok;a++)
    for(int b=maxv(0,x-rx);b<=minv(nx-1,x+rx);b++){
     if(a==y&&b==x)continue;
     V other=site(b,a);
     if(len(other-here)>reach)continue;
     poly.clip((here+other)*.5f,other-here);
     if(poly.n>18){ok=false;break;}
    }
   if(ok)ok=emit(poly);
  }
 }else{
  // Diverging radial cracks meet shorter transverse cracks. Spacing
  // increases away from the contact. Long outer blades remain intact.
  int rays=minv(budget,(depth==1?8:depth==2?12:19)+int(minv(load,4.f)));
  int layers=minv(budget/rays,depth+(load>2?1:0));
  auto ray=[&](int k){
   k%=rays;float t=6.2831853f*(k+.64f*rnd(salt+k*937))/rays;
   return V{float(cos(t)),float(sin(t)),0};
  };
  for(int j=0;j<rays&&ok;j++){
   V a=ray(j),b=ray(j+1),mid=unit(a+b);
   Polygon rest;rest.rect(h);
   rest.clip(origin,{a.y,-a.x,0});rest.clip(origin,{-b.y,b.x,0});
   for(int k=1;k<layers&&rest.n>=3;k++){
    float fraction=float(k)/layers;
    float span=minv(h.x,h.y)*fraction*fraction*(.84f+.32f*rnd(salt+17*j+k));
    V point=origin+mid*span,normal=mid+V{-mid.y,mid.x,0}*(.68f*rnd(salt+j*27+k)-.34f);
    Polygon nearPart=rest;nearPart.clip(point,normal);rest.clip(point,normal*(-1));
    if(!emit(nearPart)){ok=false;break;}
   }
   // A secondary crack can leave a transverse crack at an angle and
   // split a wide outer blade. It must end at an existing boundary.
   if(ok&&layers>1&&rest.n>=3&&budget>=rays*(layers+1)&&rnd(salt+j*27)>.36f){
    V at=origin+mid*(minv(h.x,h.y)*.33f);
    V axis=V{-mid.y,mid.x,0}+mid*((rnd(salt+j*151)-.5f)*2.8f/rays);
    Polygon branch=rest;branch.clip(at,axis);rest.clip(at,axis*(-1));
    ok=emit(branch);
   }
   if(ok)ok=emit(rest);
  }
 }
 if(!ok||used-start<2||ab(float(total/area)-1)>.0001f){used=start;return false;}
 live+=used-start;c.leaves=used-start;deepest=maxv(deepest,depth);
 // Concentrate the dissipated contact work near the projectile. Remove
 // the bulk translation and rotation before adding the parent's motion.
 V mean={},moment={};double norm=0;
 V center=parent.pose.p+rotate(parent.pose.q,origin);
 float patch=maxv(c.patch,.07f*minv(h.x,h.y));
 for(int k=start;k<used;k++){
  auto& f=parts[k];f.mass*=float(parent.mass/total);
  V r=f.pose.p-center;
  float local=1/(1+dot(r,r)/(patch*patch));
  V axis={rnd(19*k+1)-.5f,rnd(19*k+2)-.5f,rnd(19*k+3)-.5f};
  float spread=hardened?.044f:.014f;
  f.v=c.normal*local+(unit(r)*.19f+axis*.24f)*local+axis*spread;
  f.spin=axis*((.43f*local+spread)/maxv(.005f,f.radius));
  mean+=f.v*(f.mass/parent.mass);
  moment+=cross(f.pose.p-parent.pose.p,f.v)*f.mass+f.angularMomentum();
 }
 V bulk=parent.invI(moment);
 for(int k=start;k<used;k++){
  auto& f=parts[k];f.v=f.v-mean-cross(bulk,f.pose.p-parent.pose.p);f.spin=f.spin-bulk;
  norm+=f.kinetic();
 }
 float factor=root(float(.62*c.compaction/maxv(norm,1.e-15)));
 for(int k=start;k<used;k++){
  auto& f=parts[k];f.v=parent.v+cross(parent.spin,f.pose.p-parent.pose.p)+f.v*factor;
  f.spin=parent.spin+f.spin*factor;
 }
 return true;
}
