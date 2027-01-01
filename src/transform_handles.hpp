#pragma once
// The same projections drive both picking and drawing. Only the handles
// are screen-sized. All edits use the original 3D frame of the selection.
struct TransformHandles {
 using Frame=MapEditor::TransformFrame;
 Camera& cam;
 Frame frame;
 bool turn;
 Point center;
 float radius;
 static constexpr float tau=6.28318530718f;
 static constexpr int steps=96;
 TransformHandles(Camera& camera,MapEditor& m,const Scene& s):
  cam(camera),frame(m.transform.active&&m.handleMode==m.TURN_TOOL?m.transform.frame:
    m.transformFrame(m.showTransform()?m.history.temp:s,m.handleMode)),turn(m.handleMode==m.TURN_TOOL){
  center=cam.project(frame.center,W,Ht);
  radius=dot(frame.center-cam.p,cam.d)*109.f/(Ht*cam.focal);
 }
 static bool inside(Point p){return p.x>250&&p.x<W-318&&p.y>82&&p.y<Ht-122;}
 bool visible()const{return frame.count&&radius>.01f&&inside(center);}
 static V radial(int axis,float angle){
  return directionOf(axis%3+1)*float(cos(angle))+directionOf((axis+1)%3+1)*float(sin(angle));
 }
 Point ring(int axis,float a){return cam.project(frame.center+radial(axis,a)*radius,W,Ht);}
 // Choose an exposed place for the letter on each ring, even if a ring
 // is seen edge on. Prefer a point away from the crossings.
 float mark(int axis){
  float best=-1.e6f,phase=0;
  for(int j=0;j<steps;j+=2){
   float a=tau*j/steps;
   Point p=ring(axis,a);
   float dx=p.x-center.x,dy=p.y-center.y;
   float score=(axis==1?-dx-dy:axis==2?dy-.35f*dx:dx-.55f*dy);
   if(!inside(p))score-=1000;
   score+=40.f*minv(ab(float(cos(a))),ab(float(sin(a))));
   if(score>best){phase=a;best=score;}
  }
  return phase;
 }
 Point grip(int axis){
  if(turn)return ring(axis,mark(axis));
  V dir=frame.direction(axis);
  float nearDepth=dot(frame.center-cam.p,cam.d);
  Point ref=cam.project(frame.center+dir*radius,W,Ht);
  float x=ref.x-center.x,y=ref.y-center.y,d=root(x*x+y*y);
  if(d<5)return {-500,-500};
  // Separate opposite grips on thin sheets while keeping them on the
  // projected local axis. The press offset is removed when dragging.
  float half=component(frame.half,axis),depth=nearDepth+half*dot(dir,cam.d);
  float extent=depth>.05f?d*half/radius*(nearDepth+radius*dot(dir,cam.d))/depth:500.f;
  float span=clamp(extent+19.f,65.f,260.f);
  Point p;
  do{
   p={center.x+x*span/d,center.y+y*span/d};
   if(inside(p))return p;
   span-=12;
  }while(span>=40);
  return {-500,-500};
 }
 int hit(float& phase){
  if(!visible())return 0;
  float best=16*16;int pick=0;
  for(int i=turn?1:-3;i<=3;i++)if(i){
   Point p=grip(i);if(!inside(p))continue;
   float x=p.x-input.x,y=p.y-input.y;
   if(x*x+y*y<best){best=x*x+y*y;pick=i;}
  }
  if(pick||!turn){if(turn&&pick)phase=mark(pick);return pick;}
  best=9*9;
  for(int i=1;i<=3;i++){
   Point p=ring(i,0);
   for(int j=1;j<=steps;j++){
    Point q=ring(i,tau*j/steps);
    float dx=q.x-p.x,dy=q.y-p.y;
    float x=input.x-p.x,y=input.y-p.y;
    float t=clamp((x*dx+y*dy)/maxv(.0001f,dx*dx+dy*dy),0.f,1.f);
    x-=dx*t;y-=dy*t;
    if(x*x+y*y<best){best=x*x+y*y;pick=i;phase=tau*(j-1+t)/steps;}
    p=q;
   }
  }
  return pick;
 }
 void draw(MapEditor& m){
  if(!visible())return;
  const u32 colors[]={0xff8061,0x68ebb3,0x6bbaff};
  const char* names[]={"X","Y","Z"};
  float phase=0;
  int hot=m.transform.active?m.transform.axis:hit(phase);
  V eye=cam.p-frame.center;
  if(turn){
   for(int front=0;front<2;front++)for(int i=1;i<=3;i++){
    Point p=ring(i,0);
    for(int j=1;j<=steps;j++){
     float a=tau*j/steps;
     Point q=ring(i,a);
     if(inside(p)&&inside(q)&&int(dot(radial(i,a),eye)>=0)==front){
      float w=hot==i?4.5f:front?2.8f:1.9f;
      line(p.x,p.y,q.x,q.y,w+2.7f,0x98101a23);
      line(p.x,p.y,q.x,q.y,w,hot==i?white:colors[i-1]|(front?0:0xb0000000));
     }
     p=q;
    }
   }
   if(m.transform.active){
    Point p=ring(hot,m.dragPhase+m.transform.angle);
    if(inside(p)){
     line(center.x,center.y,p.x,p.y,2.2f,white);
     circle(p.x,p.y,5.f,white);
    }
   }
  }else{
   Point corners[8];
   for(int j=0;j<8;j++){
    V p=frame.center;
    for(int i=0;i<3;i++)p+=frame.direction(i+1)*(component(frame.half,i+1)*((j>>i)&1?1.f:-1.f));
    corners[j]=cam.project(p,W,Ht);
    for(int k=1;k<=4;k*=2)if(j&k){
     Point a=corners[j^k],b=corners[j];
     if(inside(a)&&inside(b))line(a.x,a.y,b.x,b.y,1.4f,m.blocked?0xff6345:0xb3ffffff);
    }
   }
   for(int i=-3;i<=3;i++)if(i){
    Point p=grip(i);
    if(!inside(p))continue;
    line(center.x,center.y,p.x,p.y,4.6f,0xb6151c24);
    line(center.x,center.y,p.x,p.y,hot==i?3.4f:2.f,colors[axisIndex(i)-1]);
   }
  }
  for(int i=turn?1:-3;i<=3;i++)if(i){
   Point p=grip(i);
   if(!inside(p))continue;
   float r=hot==i?13.f:11.f;
   u32 c=hot==i?white:colors[axisIndex(i)-1];
   if(turn){
    circle(p.x,p.y,r+2,0x111921);circle(p.x,p.y,r,c);
   }else{
    box(p.x-r-2,p.y-r-2,2*r+4,2*r+4,0x111921,4);
    box(p.x-r,p.y-r,2*r,2*r,c,3);
   }
   label(p.x,p.y,names[axisIndex(i)-1],14,0x101921,1);
  }
  circle(center.x,center.y,6,0x111921);circle(center.x,center.y,3.5f,white);
 }
 // Intersect a rotation plane unless the eye is almost in the plane.
 // In that case the projected tangent still gives a stable drag axis.
 static V onPlane(V dir,V eye,V ray){
  float k=dot(dir,ray);
  if(ab(k)<.00001f)return {};
  float d=-dot(dir,eye)/k;
  return d>0?unit(eye+ray*d):V{};
 }
 static bool along(V dir,V eye,V ray,float& value){
  float k=dot(dir,ray),d=1-k*k;
  if(d<.0004f)return false;
  value=(dot(dir,eye)-k*dot(ray,eye))/d;return true;
 }
 bool start(MapEditor& m,const Scene& s,V ray){
  float phase=0;
  int axis=hit(phase);
  if(!axis||!m.beginTransform(s,m.handleMode,axis))return false;
  m.dragPhase=phase;m.dragRadians=0;
  m.pressX=input.x;m.pressY=input.y;
  V dir=frame.direction(axis),eye=cam.p-frame.center;
  if(!turn){
   if(!along(dir,eye,ray,m.gripPosition)){m.cancel();return false;}
  }else{
   m.previousDir=onPlane(dir,eye,ray);
   m.edgeOn=ab(dot(dir,unit(eye)))<.13f||len(m.previousDir)<.5f;
   Point p=ring(axis,phase-.06f),q=ring(axis,phase+.06f);
   float dx=q.x-p.x,dy=q.y-p.y;
   m.tangent=dx*dx+dy*dy<1?V{1,0,0}:unit({dx,dy,0});
  }
  return true;
 }
 static void drag(Application& app,V ray){
  auto& m=app.map;auto& t=m.transform;
  V dir=t.frame.direction(t.axis),eye=app.cam.p-t.frame.center;
  if(t.mode==m.TURN_TOOL){
   if(m.edgeOn)m.dragRadians=dot(m.tangent,{input.x-m.pressX,input.y-m.pressY,0})/109.f;
   else{
    V next=onPlane(dir,eye,ray);
    if(len(next)>.5f){
     float sign=dot(cross(m.previousDir,next),dir);
     float chord=.5f*len(next-m.previousDir);
     // asin(chord) expressed via acos for the portable build.
     float delta=3.14159265f-2*float(acos(clamp(chord,0.f,1.f)));
     if(chord>1.e-7f)m.dragRadians+=sign<0?-delta:delta;
     m.previousDir=next;
    }
   }
   float step=tau/24;
   m.previewTransform(app.scene,input.key[16]?rounded(m.dragRadians/step)*step:m.dragRadians);
  }else{
   float value;
   if(!along(dir,eye,ray,value)){m.cancel();return;}
   float factor=1+(value-m.gripPosition)/(2*component(t.frame.half,t.axis));
   m.previewTransform(app.scene,factor,input.key[16]);
  }
  if(!input.hold){
   if(m.finishTransform(app.scene))app.mapChanged();
   else if(t.error)app.notify(t.error);
  }
 }
};
