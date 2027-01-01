#pragma once
static int bearingSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](float x,float y,bool press=false){app.mouseX=x;app.mouseY=y;input.click=press;frame();};
 auto click=[&](V point){
  Point p=app.cam.project(point,1440,840);mouse(p.x,p.y,true);
 };
 app.options.defaults();app.options.duration=2;app.options.gravity=9.81f;
 app.load(0);s.make(3);s.dims.edge=1;app.enterStudio();app.meter.info=false;
 m.mirrorX=m.mirrorZ=m.replace=false;m.height=1;m.radius=0;m.alignMode=0;m.onSurface=true;
 m.chooseMember(s,SLAB);m.meters={5,.30f,5};m.resizeBar(s,true);
 m.put(s,{-5,0,-2},m.brush);m.put(s,{1,0,-2},m.brush);
 m.chooseMember(s,COLUMN);m.meters={1,3,1};m.resizeBar(s,true);m.put(s,{2,1,-1},m.brush);
 app.mapChanged(true);
 app.cam.yaw=-.14f;app.cam.tilt=-.42f;app.cam.basis();app.cam.p=V{0,.92f,0}-app.cam.d*8.6f;
 auto& l=app.sim.loads;
 key('U');click(s.center(2));mouse(40,25);
 if(!app.meter.loads||app.meter.locked!=2||l.item[2].connected||l.unbalanced!=1)return 370;
 auto gap=BearingGap::find(l,s.n,2);
 if(gap.below!=1||gap.touching||ab(gap.distance*s.dims.unit()-(s.dims.spacing()-.3f))>.0001f)return 371;
 shot("support-gap");
 // Select both endpoints from the diagnostic and close a legacy grid gap.
 mouse(1260,448,true);if(app.meter.loads||m.tool!=SELECT||m.selectionCount(s)!=2)return 372;
 mouse(1260,419,true);V seam;if(!jointContact(s,1,2,seam))return 373;
 // A desk, ball and cube share the same slab as the column. Each takes
 // the actual height of the top surface rather than a whole grid cell.
 V top=s.center(1)+V{0,s.halfSize(1).y,0};
 m.chooseObject(5);click(top+V{.74f,0,-.7f});
 if(s.n!=4||!s.part[3]||!s.shifted(3))return 374;
 app.changeTool(BRUSH);app.setForm(SPHERE);app.setMaterial(3);
 click(top+V{-.75f,0,.7f});
 if(s.n!=5||s.form[4]!=SPHERE||!s.shifted(4))return 375;
 app.setForm(BLOCK);app.setMaterial(1);click(top+V{.74f,0,.7f});
 if(s.n!=6||s.form[5]!=BLOCK||!s.shifted(5))return 376;
 if(!app.file.encode(s,app.options)||app.file.data.version!=13)return 377;
 app.file.unpack(s,app.options);app.mapChanged();m.reset(s);
 app.clock+=10;key('U');click(top);mouse(40,25);
 if(!app.meter.loads||l.unbalanced||l.excluded||app.meter.locked!=1)return 378;
 double extra=0;for(int i=2;i<s.n;i++)extra+=s.kg[i]*double(app.options.gravity);
 if(!(extra>0&&l.item[0].incoming==0&&ab(float(l.item[1].incoming-extra))<.01f&&
      ab(float(l.item[1].ground-l.item[0].ground-extra))<.01f&&ab(float(l.weight-l.ground))<.01f))return 379;
 shot("two-slabs");
 printf("Two identical slabs: %.2f and %.2f kN, payload %.2f kN, repaired gap %.2f mm PASS\n",
        .001*l.item[0].ground,.001*l.item[1].ground,.001*extra,gap.distance*s.dims.unit()*1000.);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Two-Slabs.sbx";int i=0;do{app.file.path[i]=PathChar(name[i]);}while(name[i++]);
  if(app.file.exists()||!app.file.write()||!app.file.read())return 380;
 }
 key('U');key(32);while(app.mode==BAKE)app.work();
 if(app.mode!=PLAYBACK)return 381;
 app.playing=false;app.t=1.;key('U');
 if(!app.meter.loads||l.excluded||l.unbalanced||ab(float(l.item[1].incoming-extra))>.1f)return 382;
 key(27);key(27);return 0;
}
