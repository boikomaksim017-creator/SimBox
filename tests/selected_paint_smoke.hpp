#pragma once
static int selectedPaintSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool press=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=press;input.hold=hold;frame();
 };
 app.options.defaults();app.load(0);s.make(3);s.dims={1,1};app.enterStudio();app.fault=nullptr;
 m.history.clear();m.strict=false;m.brush=palette[0].paint;app.meter.info=false;
 for(int y=0;y<4;y++)for(int x=-3;x<=3;x++)m.put(s,{x,y,0},palette[0].paint);
 app.cam.yaw=-.21f;app.cam.tilt=-.22f;app.cam.basis();
 app.cam.p=s.center(10)-app.cam.d*6.8f;app.clock+=10;key('9');frame();
 auto pixel=[&](int x,int y){return app.cam.project(s.center(m.at({x,y,0})),W,Ht);};
 auto mat=[&](int x,int y){return s.surface[m.at({x,y,0})].kind;};
 Point a=pixel(-1,1),b=pixel(1,2),outside=pixel(2,2);
 mouse(a,true,true);mouse(b,false,true);mouse(b);
 if(m.selectionCount(s)!=6)return 480;
 // Click the actual toolbar rows shown in the studio.
 mouse({109,270},true);mouse({1204,178},true);frame();
 if(m.groupTool!=COAT||m.brush.surface.kind!=2)return 481;
 mouse(outside,true);
 if(mat(2,2)!=0||m.history.cursor)return 482;
 mouse(a,true,true);mouse(pixel(0,1),false,true);mouse(outside);
 if(mat(-1,1)!=2||mat(0,1)!=2||mat(1,1)!=0||m.history.cursor!=1)return 483;
 mouse({109,338},true);mouse({1350,136},true);mouse(b,true);frame();
 if(m.groupTool!=FILL||mat(1,1)!=1||mat(-1,2)!=1||mat(-1,1)!=2||mat(2,2)!=0||m.history.cursor!=2)return 484;
 mouse({62,22});shot("selection-fill");
 key(13);if(mat(-1,1)!=1||mat(0,1)!=1||mat(2,2)!=0||m.history.cursor!=3)return 485;
 mouse({109,304},true);mouse(outside,true);
 if(m.groupTool!=ERASE||s.n!=28)return 486;
 mouse(a,true,true);frame();mouse(a);
 if(m.selectionCount(s)!=5||s.n!=27||m.at({-1,1,0})!=-1||m.history.cursor!=4)return 487;
 key(46);if(s.n!=22||m.selection.active||mat(2,2)!=0)return 488;
 key('Z');if(s.n!=27||m.selectionCount(s)!=5)return 489;
 key('Z');key('Z');if(s.n!=28||m.selectionCount(s)!=6||mat(-1,1)!=2)return 490;
 key('Z');key('Z');if(m.history.cursor||m.selectionCount(s)!=6||mat(0,1)!=0)return 491;
 key('5');mouse({1204,178},true);key(13);
 if(mat(-1,1)!=2||mat(1,2)!=2||mat(2,2)!=0||m.history.cursor!=1)return 492;
 key('9');if(m.tool!=SELECT||m.groupBrush()||m.selectionCount(s)!=6)return 493;
 puts("Toolbar paint, fill and eraser constrained to six selected cubes, bulk action, stroke undo PASS");
 return 0;
}
