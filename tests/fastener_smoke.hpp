#pragma once
static int fastenerSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](float x,float y){app.mouseX=x;app.mouseY=y;input.click=true;frame();};
 app.options.defaults();app.load(0);s.make(3);app.enterStudio();
 m.defaults();m.history.clear();m.cancel();m.reset(s);
 app.meter.info=false;app.fault=nullptr;app.buildMode(true);
 auto part=[&](int mat,V center,V size){
  Paint p=palette[mat].paint;p.form=CUBOID;p.span=size;
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);Cell at;
  center.y+=m.floorPlane-.1f;
  if(!m.freePosition(s,center,p,at)||m.colliding(s,at,p)>=0)return false;
  m.append(s,at,p);return true;
 };
 // Flush timber door and jamb. Each hinge has an independent ultimate
 // load, but both rotate about the same vertical line at the front edge.
 if(!part(0,{-.9f,1.3f,0},{.5f,2.4f,.38f})||
    !part(2,{0,1.3f,0},{1.3f,2.32f,.16f})||
    !part(0,{.92f,1.3f,0},{.5f,2.4f,.38f})||
    !part(0,{0,2.65f,0},{2.4f,.3f,.38f}))return 650;
 app.mapChanged(true);app.cam.yaw=-.28f;app.cam.tilt=-.18f;app.cam.basis();
 app.cam.p=V{0,1.45f,0}-app.cam.d*4.85f;
 frame();key('9');
 auto select=[&](int i){Point p=app.cam.project(s.center(i),W,Ht);click(p.x,p.y);};
 select(1);input.key[16]=true;select(0);input.key[16]=false;
 if(m.selectionCount(s)!=2)return 651;
 click(1360,518);frame();if(!app.fastener.open)return 652;
 click(1200,278);click(1234,515); // hinge, U=100 V=21
 click(1340,594);key('1');key('5');key(13);click(1200,637);frame();
 if(s.jointCount!=1||s.joints[0].kind!=HINGE||s.joints[0].limit!=15||
    s.joints[0].u!=100||s.joints[0].v!=21||s.joints[0].axis!=2)return 653;
 click(1360,159);click(1340,594);key('9');key(13);click(1200,637);frame();
 if(s.jointCount!=2||s.joints[1].limit!=9||s.joints[1].v!=79)return 654;
 app.clock+=10;app.mouseX=40;app.mouseY=27;frame();shot("fasteners");
 // Edit the stop separately from the point and the pin rating.
 click(1190,98);frame();if(!app.fastener.tune)return 781;
 click(1330,235);frame();if(!app.fastener.stop.enabled())return 782;
 click(1230,417);frame();if(app.fastener.stop.low!=-110)return 783;
 click(1340,381);key('5');key('0');key(13);frame();shot("hinge-stop");
 click(1200,637);frame();
 if(s.joints[1].stop.capacity!=50||s.joints[0].stop.enabled()||s.joints[1].limit!=9)return 784;
 int undo=m.history.cursor;
 click(1234,515);click(1200,637);
 if(s.jointCount!=2||s.joints[1].v!=79||m.history.cursor!=undo)return 655;
 click(1160,158);click(1340,594);key('3');key(13);click(1200,637);
 if(s.joints[0].limit!=3||s.joints[1].limit!=9)return 656;
 click(1360,637);frame();if(s.jointCount!=1||s.joints[0].limit!=9)return 657;
 key('Z');if(s.jointCount!=2||!app.fastener.open)return 658;
 key(27);if(app.fastener.open||!app.building)return 659;
 m.limitKN=42;click(1200,600);
 if(s.jointCount!=2||s.joints[0].limit!=42||s.joints[1].limit!=42||
    s.joints[1].kind!=HINGE||s.joints[1].v!=79)return 660;
 // Start with just a layer. Adding a point must preserve the layer,
 // suggest unused sites and allow a different strength for each bolt.
 click(1360,600);frame();if(s.jointCount)return 661;
 click(1360,518);frame();click(1200,222);
 click(1340,594);key('4');key(13);click(1200,637);frame();
 if(s.jointCount!=1||s.joints[0].kind!=GLUE||s.joints[0].limit!=4)return 662;
 click(1360,159);frame();
 if(app.fastener.index!=-1||app.fastener.kind!=BOLT)return 663;
 click(1340,594);key('2');key('5');key(13);click(1200,637);frame();
 click(1360,159);click(1200,637);frame();
 if(s.jointCount!=3||s.joints[0].kind!=GLUE||s.joints[0].limit!=4||
    s.joints[1].kind!=BOLT||s.joints[2].kind!=BOLT||
    s.joints[1].limit!=25||s.joints[2].limit!=25||s.joints[1].v==s.joints[2].v)return 664;
 app.clock+=10;app.mouseX=40;app.mouseY=27;frame();shot("hybrid-fasteners");
 click(1360,159);click(1200,637);frame();
 if(s.jointCount!=4||s.joints[3].kind!=BOLT)return 665;
 undo=m.history.cursor;
 click(1340,194);click(1200,637);frame(); // second layer
 if(s.jointCount!=4||s.joints[3].kind!=BOLT||m.history.cursor!=undo)return 666;
 click(1200,194);click(1200,637);frame(); // legacy weld
 if(s.jointCount!=4||s.joints[3].kind!=BOLT||m.history.cursor!=undo)return 667;
 click(1290,159);click(1360,637);frame(); // wrap to the layer and remove it
 if(s.jointCount!=3||s.joints[0].kind!=BOLT)return 668;
 key('Z');frame();if(s.jointCount!=4||s.joints[0].kind!=GLUE)return 669;
 key('Y');frame();if(s.jointCount!=3||s.joints[0].kind!=BOLT)return 670;
 key(27);
 puts("Hybrid: create glue, add three bolts, reject conflicting layers, undo and redo layer removal PASS");
 puts("Fasteners: pick two parts, place coaxial hinges, reject duplicates, edit, remove, undo and bulk load PASS");
 return 0;
}

static int tetherSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto click=[&](float x,float y){app.mouseX=x*S;app.mouseY=y*S;input.click=true;frame();};
 app.options.defaults();app.load(0);s.make(3);app.enterStudio();
 m.defaults();m.history.clear();m.cancel();m.reset(s);
 app.meter.info=false;app.fault=nullptr;app.buildMode(true);
 for(int j=0;j<2;j++){
  Paint p=palette[j?2:0].paint;p.form=CUBOID;p.span={.4f,2.4f,.42f};
  p.kg=200;Cell at;
  if(!m.freePosition(s,{j?1.2f:-1.2f,1.2f+m.floorPlane,0},p,at))return 771;
  m.append(s,at,p);
 }
 app.mapChanged(true);app.cam.yaw=-.18f;app.cam.tilt=-.18f;app.cam.basis();
 app.cam.p=V{0,1.1f,0}-app.cam.d*5.25f;
 frame();key('9');
 auto select=[&](int i){Point p=app.cam.project(s.center(i),W,Ht);click(p.x,p.y);};
 select(1);input.key[16]=true;select(0);input.key[16]=false;
 if(m.selectionCount(s)!=2)return 772;
 auto panel=[&](float x,float y){click(W-304+x,75+y);};
 panel(76,525);frame();
 if(!app.fastener.open||app.fastener.kind!=ROPE)return 773;
 panel(132,156);panel(200,351);key('2');key('0');key(13);frame();
 panel(140,560);frame();
 if(s.jointCount!=1||s.joints[0].kind!=STEEL_CABLE||s.joints[0].axis!=20||
    app.renderer.hardware.visible!=1)return 774;
 app.clock+=10;app.mouseX=40;app.mouseY=27;frame();shot("tethers");
 // Move both ends on the visible front faces, then type a precise height.
 auto& f=app.fastener;
 auto place=[&](int i,float x,float y){
  Point p=app.cam.project(s.center(i)+V{x,y,.21f},W,Ht);
  click(p.x,p.y);
 };
 input.hold=true;place(f.a,0,.1f);
 Point drag=app.cam.project(s.center(f.a)+V{-.08f,.6f,.21f},W,Ht);
 app.mouseX=drag.x*S;app.mouseY=drag.y*S;frame();input.hold=false;frame();
 place(f.b,.08f,-.5f);frame();
 auto c=f.draft();
 if(c.u!=5||c.v!=5||!c.pointA.manual()||!c.pointB.manual()||
    ab(c.pointA.v()-7500)>40||ab(c.pointB.u()-7000)>120||s.joints[0].manual())return 781;
 click(170,595);key('3');key('0');key(13);frame();
 if(f.draft().pointB.v()!=3000)return 782;
 panel(64,560);frame();
 if(!s.joints[0].manual()||s.joints[0].pointB.v()!=3000)return 783;
 app.clock+=10;app.mouseX=40;app.mouseY=27;frame();shot("manual-anchors");
 panel(217,85);place(f.a,.05f,.3f);panel(64,560);frame();
 if(s.jointCount!=2||s.joints[0].pointA==s.joints[1].pointA)return 784;
 panel(216,562);frame();
 if(s.jointCount!=1)return 785;
 click(122,636);frame();if(f.draft().pointA.manual())return 787;
 // Restore the original facing centres before the calibrated break test.
 panel(28,246);panel(28,309);panel(62,560);frame();
 if(s.joints[0].manual())return 786;
 key(27);
 // Stretch through the slack, tear once, then seek through the transition.
 s.joints[0].limit=.1f;app.options.wear=WearSettings::standard();
 app.options.duration=1;app.options.gravity=0;app.options.drag=0;
 if(!app.sim.begin(s,app.options))return 775;
 app.sim.body[1].vx=2.f;app.sim.awake=true;
 while(app.sim.busy)if(!app.sim.step())return 776;
 double time=app.sim.connections.brokenAt[0];
 if(time<.15||time>.3||app.sim.lattice.debris.log.count!=1)return 777;
 app.startReplay(false);app.hidden=true;app.t=time-.02;frame();
 if(app.renderer.hardware.visible!=1)return 778;
 app.t=time;frame();if(app.renderer.hardware.visible!=0)return 779;
 app.t=time-.02;frame();if(app.renderer.hardware.visible!=1)return 780;
 app.hidden=false;key('B');frame();
 if(!app.fastenerMap()||app.heat.focus!=0||app.linkLost(0))return 788;
 click(148,215);frame();if(app.heat.channel!=1)return 789;
 click(214,182);frame();if(!app.heat.peaks||!app.linkLost(0))return 790;
 click(85,182);click(222,218);frame();
 if(app.heat.channel!=2||app.heat.peaks||app.linkLost(0))return 791;
 app.t=time;frame();
 if(!app.linkLost(0)||app.linkSample(0,nullptr).damage!=1)return 792;
 app.mouseX=0;app.mouseY=0;frame();shot("fastener-map");
 app.t=0;frame();
 if(app.linkLost(0)||app.linkSample(0,app.sim.fasteners.at(0)).damage!=0)return 793;
 key('B');if(app.fastenerMap())return 794;
 puts("Fastener map: frame, peak, wear, break and rewind PASS");
 app.edit();
 puts("Tethers: Shift pair, slack steel cable, synchronized failure and rewind PASS");
 return 0;
}
