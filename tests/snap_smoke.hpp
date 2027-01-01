#pragma once
static int snapSmoke(){
 auto& s=app.scene;auto& m=app.map;auto& cam=app.cam;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](V point,bool press,bool hold){
  Point p=cam.project(point,W,Ht);app.mouseX=p.x;app.mouseY=p.y;
  input.click=press;input.hold=hold;frame();
 };
 app.options.defaults();app.load(0);s.make(3);s.dims.edge=blockSide;app.enterStudio();
 m.defaults();m.history.clear();m.reset(s);app.buildMode(true);m.chooseMember(s,SLAB);
 m.alignMode=0;app.meter.info=false;app.fault=nullptr;
 // Match Corner.sbx. The roof starts 45 mm beyond each of two walls.
 auto panel=[&](int axis,V center,V size){
  Paint p=palette[axis==2?0:1].paint;p.form=CUBOID;p.span=size;
  p.member.kind=SLAB;p.member.align(axis);
  p.kg=densities[p.surface.kind]*paintVolume(p,s.dims.edge);Cell at;
  if(!m.freePosition(s,center+V{0,m.floorPlane,0},p,at)||m.colliding(s,at,p)>=0)return false;
  m.append(s,at,p);return true;
 };
 for(int i=-1;i<=1;i+=2)if(!panel(3,{0,1.2f,i*1.7f},{4.8f,2.4f,.2f}))return 731;
 for(int i=-1;i<=1;i+=2)if(!panel(1,{i*2.3f,1.2f,0},{.2f,2.4f,3.2f}))return 731;
 if(!panel(2,{.045f,2.49f,.045f},{4.8f,.18f,3.6f}))return 731;
 app.mapChanged(true);cam.yaw=-.74f;cam.tilt=-.47f;cam.basis();
 cam.p=V{0,1.19f,0}-cam.d*8.6f;app.mouseX=40;app.mouseY=29;key('9');frame();
 V start=s.center(4),size=s.span[4],target={0,start.y,0};
 V grip=start+V{1.7f,.09f,1.12f},raw={-.032f,0,-.035f};
 auto snapped=[&](){
  return m.movingXZ&&!m.blocked&&m.edgeSnap.mask==5&&!m.history.cursor&&
         len(app.poses[4].p-target)<.00001f&&len(s.center(4)-start)<.00001f;
 };
 input.key[17]=true;mouse(grip,true,true);
 if(!m.movingXZ||m.moveAxis||m.selectionCount(s)!=1||!m.selected(s,4))return 732;
 mouse(grip+raw,false,true);
 if(!snapped())return 733;
 shot("snap-corner");
 // Holding Alt releases both edges at the same pointer position.
 input.key[18]=true;frame();
 if(m.edgeSnap.mask||!m.movingXZ||len(app.poses[4].p-start-raw)>.00001f)return 734;
 input.key[18]=false;frame();
 if(!snapped())return 735;
 // At 30 mm an existing snap holds, but returning from 40 mm must
 // leave the pointer free until it re-enters the 25 mm capture band.
 V midway=grip-V{.015f,0,.015f};
 mouse(midway,false,true);if(!snapped())return 739;
 mouse(grip-V{.005f,0,.005f},false,true);if(m.edgeSnap.mask)return 740;
 mouse(midway,false,true);if(m.edgeSnap.mask)return 741;
 mouse(grip+raw,false,true);if(!snapped())return 742;
 mouse(grip+raw,false,false);input.key[17]=false;frame();
 if(m.movingXZ||m.history.cursor!=1||len(s.center(4)-target)>.00001f||
    len(s.span[4]-size)>.00001f||!app.file.encode(s,app.options))return 736;
 key('Z');if(m.history.cursor||len(s.center(4)-start)>.00001f)return 737;
 key('Y');if(m.history.cursor!=1||len(s.center(4)-target)>.00001f)return 738;
 puts("Snap: Ctrl-drag roof, flush both edges, hold Alt for free movement, hysteresis, undo and redo PASS");
 return 0;
}
