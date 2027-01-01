#pragma once
static int membersSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto save=[&](const char* name){
  if(!app.file.encode(s,app.options)||app.file.data.version!=12)return false;
  if(!getenv("SIMBOX_PACKAGE_EXAMPLES"))return true;
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  return !app.file.exists()&&app.file.write()&&app.file.read();
 };
 app.options.defaults();app.options.nodes=true;app.options.duration=2;app.load(0);app.enterStudio();
 m.defaults();m.replace=false;app.setForm(BLOCK);click(290,28);
 key('K');if(!m.framing()||m.brush.member.kind!=BEAM)return 290;
 click(94,226);if(m.brush.member.kind!=I_BEAM||m.brush.surface.kind!=3)return 291;
 click(155,435);key('1');key('2');key(13);
 if(ab(m.brush.member.wall*s.dims.unit()-.012f)>.00001f)return 292;
 click(199,394);if(m.brush.member.axis()!=3)return 293;
 float kg=m.brush.kg;key('J');if(ab(kg-m.brush.kg)>.01f||ab(m.meters.x-.6f)>.001f)return 294;
 key('R');click(625,401);
 if(s.n!=1||s.member[0].axis()!=1||app.options.nodes||ab(s.density(0)-7850)>.5f)return 295;
 key('Z');if(s.n)return 296;
 key('Y');if(s.n!=1||s.member[0].kind!=I_BEAM)return 297;
 key('K');if(m.brush.form!=BLOCK||m.framing())return 298;
 auto put=[&](int kind,Cell at,V meters,int axis,float mm=0.f){
  m.chooseMember(s,kind);m.brush.member.align(axis);m.meters=meters;m.wallMM=mm;
  if(kind==CHANNEL&&at.x>0)m.brush.member.u=-m.brush.member.u; // mirrored edge rails
  m.resizeBar(s,false);m.brush.kg=densities[m.brush.surface.kind]*paintVolume(m.brush,s.dims.edge);
  m.preview(s,at,at);bool ok=m.apply(s);m.cancel();return ok;
 };
 if(!app.options.flex)return 313;
 app.options.flex=0; // Legacy rigid examples must stay SBX12.
 s.make(3);m.reset(s);
 for(int i=0;i<5;i++)if(!put(I_BEAM+i,{-7+3*i,0,-3},{1.15f,1.65f,3.6f},3,105.f))return 299;
 app.mapChanged(true);app.cam.yaw=-.14f;app.cam.tilt=-.21f;app.cam.basis();
 app.cam.p=V{-.3f,.8f,0}-app.cam.d*10.8f;
 app.mouseX=40;app.mouseY=30;app.clock+=10;frame();shot("profiles");
 V view=s.center(4)+V{0,0,4};V dir={0,0,-1};
 if(pick(app.poses,s.n,view,dir,&s)!=-1||hitCell(s,m,view,dir).index!=-1)return 300;
 if(pick(app.poses,s.n,view+V{.53f,0,0},dir,&s)!=4||!save("Profiles.sbx"))return 301;

 // A slab dropped above a grid of loose columns, I beams and timber.
 s.make(3);m.reset(s);
 for(int x=-5;x<=5;x+=10)for(int z=-4;z<=4;z+=8)
  if(!put(COLUMN,{x,0,z},{.5f,3.f,.5f},2))return 302;
 for(int z=-4;z<=4;z+=8)
  if(!put(I_BEAM,{-6,5,z},{7.8f,.60f,.52f},1,56))return 303;
 for(int x=-6;x<=6;x+=2){
  int kind=x==-6||x==6?CHANNEL:x==0?TUBE:BEAM;
  if(!put(kind,{x,6,-5},{.38f,.46f,6.6f},3,46))return 304;
 }
 if(!put(SLAB,{-6,9,-5},{7.8f,.24f,6.6f},2))return 305;
 m.chooseMember(s,I_BEAM);app.mapChanged(true);
 app.cam.yaw=-.68f;app.cam.tilt=-.29f;app.cam.basis();
 app.cam.p=V{0,2.7f,0}-app.cam.d*14.1f;
 frame();shot("frame-members");
 app.options.sub=4;app.options.iterations=4;
 if(!save("Frame.sbx"))return 306;
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 307;
 app.playing=false;app.t=.27;frame();
 if(app.poses[s.n-1].p.y>=s.center(s.n-1).y-.2f)return 308;
 for(int i=0;i<s.n;i++)if(!(len(app.sim.now[i].p)<100))return 309;
 // Watch both supports through the entire replay, including after impact.
 for(int i=0;i<app.sim.cache.frames;i++){
  if(!app.sim.cache.sample(double(i)/app.options.rate,app.options.rate,app.poses))return 310;
  for(int j=4;j<=5;j++)if(!(ab(app.poses[j].p.y-s.center(j).y)<.12f))return 311;
 }
 if(!(app.poses[s.n-1].p.y>4.f&&app.poses[s.n-1].p.y<4.4f))return 312;
 puts("Member picker, profile rotation, cavity picking, mixed frame and SBX12 PASS");
 return 0;
}
