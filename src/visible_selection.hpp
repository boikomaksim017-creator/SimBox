// Part of Renderer. Render the same pieces into an integer ID attachment.
// The depth buffer is scratch space here, before draw() builds the shadow
// map. Read only the marquee (tiled for displays larger than 2048 pixels).
 u32 picker,idTexture;
 byte visible[MAX_N];
 unsigned short samples[2048*2048];
 bool initPicking(){
  picker=program(vs3d,R"GL(#version 330 core
flat in vec4 meta;
layout(location=0) out uint id;
void main(){id=uint(meta.z);}
)GL");
  if(!picker)return false;
  glGenTextures(1,&idTexture);glBindTexture(3553,idTexture);
  glTexImage2D(3553,0,0x8234,2048,2048,0,0x8d94,0x1403,nullptr); // R16UI
  glTexParameteri(3553,0x2801,0x2600);glTexParameteri(3553,0x2800,0x2600);
  glFramebufferTexture2D(0x8d40,0x8ce0,3553,idTexture,0);
  return glCheckFramebufferStatus(0x8d40)==0x8cd5;
 }
 void pickVisible(const Scene& scene,const MapEditor& m,Camera& cam,int w,int h,
                  float x0,float y0,float x1,float y1){
  static_assert(MAX_N<65536);
  memset(visible,0,sizeof(visible));
  int left=clamp(int(minv(x0,x1)*S),0,w-1),right=clamp(int(maxv(x0,x1)*S),0,w-1);
  int bottom=h-1-clamp(int(maxv(y0,y1)*S),0,h-1),top=h-1-clamp(int(minv(y0,y1)*S),0,h-1);
  // Cull expensive sphere tessellation and off-screen profile sections
  // before submitting candidates. Depth still decides each visible ID.
  float x=w*(.5f+.5f*cam.xoff),y=h*.5f,f=h*cam.focal;
  ScreenMarquee area(cam.p,cam.r,cam.u,cam.d,(left-x)/f,(right+1-x)/f,
                      (bottom-y)/f,(top+1-y)/f);
  int n=0,shots=0,glass=0;
  for(int i=0;i<scene.n;i++){
   if(!m.inSlice(scene,i)||(scene.form[i]!=BLOCK&&!area.hits(scene,i)))continue;
   Pose pose=scene.pose(i);
   float id=float(i+1); // zero is the background
   if(scene.part[i]){
    drawFixture(all,n,panes,glass,scene.part[i],pose,nullptr,id,scene.diameter[i]?scene.diameter[i]:pitch);
   }else if(scene.form[i]==SPHERE){
    balls[shots++]={pose,scene.side(i)*.5f,1,id,9};
   }else if(scene.mitre[i].any()){
    auto& v=all[n++];v={pose,-1,1,id,0};v.detail.z=4;mitreCorners(scene.paint(i),pose,v.nodes);
   }else if(scene.form[i]==CUBOID){
    Profile profile=orientedBoxes(scene.home[i],scene.paint(i));
    for(int k=0;k<profile.count;k++){
     auto& box=profile.boxes[k];auto& v=all[n++];
     v={{box.center,pose.q},.5f,1,id,0};v.detail.z=4;v.nodes[0]=box.half;
    }
   }else{
    // Match click picking on lattice cubes. The solver's tiny clearance
    // between adjacent cells must not reveal a strip of the back wall.
    float side=scene.form[i]==BLOCK&&!scene.shifted(i)?pitch:scene.side(i);
    all[n]={pose,side*.5f,1,id,0};
    all[n++].detail.z=float(scene.form[i]);
   }
  }
  glBindFramebuffer(0x8d40,fb);glDrawBuffer(0x8ce0);glReadBuffer(0x8ce0);
  glBindVertexArray(vao);glBindBuffer(0x8892,buffer);
  glEnable(0x0b71);glDisable(0x0be2);glDepthMask(1);glUseProgram(picker);
  vec(picker,"eye",cam.p,cam.xoff);vec(picker,"forward",cam.d,0);
  vec(picker,"rightAxis",cam.r,2.f*cam.focal*h/w);vec(picker,"upAxis",cam.u,2.f*cam.focal);
  auto batch=[&](Instance* data,int count,int vertices){
   if(!count)return;
   glBufferData(0x8892,sizeof(Instance)*count,data,0x88e0);
   glDrawArraysInstanced(4,0,vertices,count);
  };
  for(int y=bottom;y<=top;y+=2048)for(int x=left;x<=right;x+=2048){
   int dx=minv(right+1-x,2048),dy=minv(top+1-y,2048);
   glViewport(-x,-y,w,h);
   const u32 empty[4]={};
   glClearBufferuiv(0x1800,0,empty);glClear(0x100);
   batch(all,n,36);batch(panes,glass,36);batch(balls,shots,40*24*6);
   glReadPixels(0,0,dx,dy,0x8d94,0x1403,samples);
   int stride=(dx+1)&~1; // default GL_PACK_ALIGNMENT = 4
   for(int row=0;row<dy;row++)for(int col=0;col<dx;col++){
    int i=samples[row*stride+col]-1;
    if(i>=0&&i<scene.n)visible[i]=1;
   }
  }
  glDrawBuffer(0);glReadBuffer(0);glBindFramebuffer(0x8d40,0);glViewport(0,0,w,h);
 }
