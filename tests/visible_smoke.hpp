#pragma once
static int visibleSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 auto key=[&](int k){input.press[k]=true;frame();};
 app.options.defaults();app.load(0);s.make(3);s.dims={1,1};app.enterStudio();
 m.history.clear();m.replace=false;app.fault=nullptr;app.meter.info=false;
 // A facade with a narrow window; the rear wall was built first.
 for(int layer=0;layer<2;layer++)for(int y=0;y<5;y++)for(int x=-3;x<=3;x++){
  if(layer&&x==0&&y>=1&&y<=3)continue;
  m.put(s,{x,y,layer?0:-3},palette[layer?0:1].paint);
 }
 app.cam.yaw=app.cam.tilt=0;app.cam.basis();app.cam.p=s.center(17)+V{0,0,8.4f};
 app.clock+=10;key('9');frame();
 auto pixel=[&](int x,int y){return app.cam.project(s.center(m.at({x,y,0})),W,Ht);};
 auto drag=[&](Point a,Point b,bool capture=false){
  mouse(a,true,true);mouse(b,false,true);
  if(capture)shot("visible-selection");
  mouse(b);
 };
 int front=m.at({1,2,0}),rear=m.at({1,2,-3});
 Point a=pixel(1,1),b=pixel(2,3);
 mouse(pixel(1,2),true);
 if(m.selectionCount(s)!=1||!m.selected(s,front)||m.selected(s,rear))return 450;
 // Includes the vertical and horizontal seams. Pulling across the wall
 // must select just the six front cubes, even inside a one-pixel strip.
 drag({a.x-18,a.y+18},{b.x+18,b.y-18},true);
 if(m.selectionCount(s)!=6)return 451;
 for(int i=0;i<35;i++)if(m.selected(s,i))return 452;
 drag(b,{b.x,a.y});
 if(m.selectionCount(s)!=3)return 453;
 input.key[16]=true;
 Point center=app.cam.project(s.center(17),W,Ht);
 drag({center.x+10,center.y+10},{center.x-10,center.y-10});
 input.key[16]=false;
 if(m.selectionCount(s)!=4||!m.selected(s,17)||m.selected(s,rear))return 454;
 // A previously hidden piece becomes selectable when the front is gone.
 drag(a,b);int n=s.n;key(46);
 if(s.n!=n-6)return 455;
 Point p=app.cam.project(s.center(rear),W,Ht);
 drag({p.x-6,p.y-6},{p.x+6,p.y+6});
 if(m.selectionCount(s)!=1||!m.selected(s,rear))return 456;
 key('Z');if(s.n!=n)return 457;
 puts("Visible selection: closed facade, seams, reverse Shift marquee, open window, delete and undo PASS");
 return 0;
}
