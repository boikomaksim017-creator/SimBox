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
 puts("Fasteners: pick two parts, place coaxial hinges, reject duplicates, edit, remove, undo and bulk load PASS");
 return 0;
}
