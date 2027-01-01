#pragma once
static int loadsSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 app.options.defaults();app.options.duration=2;app.options.sub=4;app.options.iterations=4;
 app.load(0);s.make(3);app.enterStudio();m.replace=false;
 app.meter.info=app.meter.loads=false;
 auto place=[&](Cell at){
  m.preview(s,at,at);bool ok=m.apply(s);m.cancel();return ok;
 };
 // The tops of the columns, beams and slab meet the next layer exactly.
 for(int x=-5;x<=5;x+=10)for(int z=-3;z<=3;z+=6){
  m.chooseMember(s,COLUMN);m.meters={.54f,3.f,.54f};m.resizeBar(s,true);
  if(!place({x,0,z}))return 320;
 }
 for(int z=-3;z<=3;z+=6){
  m.chooseMember(s,I_BEAM);m.meters={7.8f,.6f,.54f};m.wallMM=40;m.resizeBar(s,true);
  if(!place({-6,5,z}))return 321;
 }
 m.chooseMember(s,SLAB);m.meters={7.8f,.6f,5.4f};m.resizeBar(s,true);
 if(!place({-6,6,-4}))return 322;
 m.meters={1.8f,1.8f,1.8f};app.setForm(CUBOID);app.setMaterial(3);
 if(!place({-1,7,-1})||s.n!=8)return 323;
 app.mapChanged(true);app.cam.yaw=-.43f;app.cam.tilt=-.30f;app.cam.basis();
 app.cam.p=V{0,2.9f,0}-app.cam.d*13.8f;
 app.mouseX=40;app.mouseY=30;app.clock+=10;
 double weight=0;
 for(int i=0;i<s.n;i++)weight+=double(s.kg[i])*app.options.gravity;
 auto& loads=app.sim.loads;
 key('U');
 if(!app.meter.loads)return 324;
 for(int i=0;i<4;i++)if(!(ab(loads.item[i].ground-weight*.25)<weight*.001))return 325;
 key('U');if(app.meter.loads)return 326;
 // Move only the weight, using the same arrow-key nudges as the editor.
 key('9');m.onSurface=true;m.fullHeight=false;m.height=1;
 Point load=app.cam.project(s.center(7),1440,840);
 app.mouseX=load.x;app.mouseY=load.y;input.click=true;frame();
 if(m.selectionCount(s)!=1||!m.selected(s,7))return 338;
 app.mouseX=40;app.mouseY=30;
 for(int j=0;j<3;j++)key(39);
 if(ab(s.center(7).x-1.8f)>.0001f)return 327;
 m.chooseMember(s,I_BEAM);
 Point cursor=app.cam.project(s.center(3),1440,840);
 app.mouseX=cursor.x;app.mouseY=cursor.y;
 key('U');frame();
 double left=loads.item[0].ground+loads.item[1].ground;
 double right=loads.item[2].ground+loads.item[3].ground;
 if(!app.meter.loads||!(right>left&&left>0&&ab(left+right-weight)<weight*.001&&
    ab(loads.ground-weight)<weight*.001))return 328;
 if(app.meter.focus!=3)return 331;
 shot("load-transfer");
 input.click=true;frame();
 app.mouseX=40;app.mouseY=30;frame();
 if(app.meter.locked!=3||app.meter.focus!=3||s.n!=8)return 332;
 if(!app.file.encode(s,app.options)||app.file.data.version!=12)return 329;
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Load-Transfer.sbx";
  int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 330;
 }
 key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 333;
 app.playing=false;app.t=1.75;
 app.mouseX=930;app.mouseY=94;input.click=true;frame();
 if(!app.meter.loads||loads.unbalanced||ab(loads.ground-weight)>weight*.001)return 334;
 for(int i=0;i<4;i++)if(ab(app.readings[i].pascals*ProbeTrack::area(s,i)-loads.item[i].ground)>weight*.0001)return 335;
 app.t=0;frame();if(ab(loads.ground-weight)>weight*.001)return 336;
 key(27);if(app.mode!=PLAYBACK||app.meter.loads)return 337;
 printf("Load transfer: centred and shifted payload, left %.2f kN, right %.2f kN, total %.2f kN PASS\n",
        left*.001,right*.001,weight*.001);
 return 0;
}
