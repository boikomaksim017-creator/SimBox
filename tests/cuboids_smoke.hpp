#pragma once
static int cuboidSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](int x,int y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 auto enter=[&](int y,const char* str){
  click(152,y);
  for(;*str;str++){int c=*str==','?188:*str=='.'?190:int(*str);input.set(c,true);input.set(c,false);}
  frame();key(13);
 };
 app.options.defaults();app.options.nodes=true;app.options.duration=2;
 app.load(0);app.enterStudio();click(290,28);
 m.replace=m.mirrorX=m.mirrorZ=false;m.radius=0;m.height=1;
 key('K');click(94,369);click(1335,180);frame();
 if(!m.placingBar())return 270;
 enter(529,"3,17");enter(567,"0.24");enter(604,"0.41");
 if(len(m.brush.span*s.dims.unit()-V{3.17f,.24f,.41f})>.0001f||
    ab(m.brush.kg-3.17f*.24f*.41f*7850.f)>.01f)return 271;
 key('R');click(660,403);
 if(s.n!=1||s.form[0]!=CUBOID||app.options.nodes||ab(s.span[0].z*s.dims.unit()-3.17f)>.0001f)return 272;
 key('Z');if(s.n)return 273;
 key('Y');if(s.n!=1||s.form[0]!=CUBOID)return 274;
 click(55,96);if(m.construction||m.brush.form!=BLOCK)return 275;
 click(800,403);if(s.n!=2||s.form[1]!=BLOCK)return 276;
 // Example: long, thin beams rest across piers of ordinary cubes.
 s.make(3);m.reset(s);app.setMaterial(0);
 for(int x=-5;x<=5;x+=10)for(int z=-3;z<=3;z+=6)
  for(int y=0;y<4;y++)m.put(s,{x,y,z},m.brush);
 auto bar=[&](Cell at,V size,int material){
  m.meters=size;app.setForm(CUBOID);app.setMaterial(material);
  m.preview(s,at,at);bool ok=m.apply(s);m.cancel();return ok;
 };
 for(int z=-3;z<=3;z+=6)if(!bar({-6,4,z},{7.6f,.59f,.42f},3))return 277;
 for(int x=-6;x<=6;x+=2)if(!bar({x,5,-4},{.32f,.28f,5.25f},2))return 278;
 if(!bar({-6,8,-4},{7.8f,.18f,5.4f},0))return 279;
 app.mapChanged(true);app.cam.yaw=-.63f;app.cam.tilt=-.33f;app.cam.basis();
 app.cam.p=V{0,2.4f,0}-app.cam.d*12.7f;
 app.mouseX=40;app.mouseY=30;app.clock+=10;frame();shot("cuboids");
 if(!app.file.encode(s,app.options)||app.file.data.version!=11)return 280;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Cuboids.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 281;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 282;
 app.playing=false;app.t=.2;frame();
 if(app.poses[s.n-1].p.y>=s.center(s.n-1).y-.05f)return 283;
 puts("Cuboid dimensions, rotation, undo, cube brush, mixed SBX11 and playback PASS");
 return 0;
}
