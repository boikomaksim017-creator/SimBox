#pragma once
static int extendSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](float x,float y,bool press=false){
  app.mouseX=x;app.mouseY=y;input.click=press;frame();
 };
 app.options.defaults();app.load(0);s.make(3);s.dims={1.f,.5f};app.enterStudio();
 m.defaults();m.history.clear();m.reset(s);app.buildMode(true);m.chooseMember(s,SLAB);
 app.meter.info=false;app.fault=nullptr;
 float unit=s.dims.unit(),gap=.0027f/unit;
 auto slab=[&](int axis,V center,V size){
  Paint p=palette[0].paint;p.form=CUBOID;p.span=size*(1/unit);
  p.member.kind=SLAB;p.member.align(axis);
  p.kg=densities[0]*paintVolume(p,s.dims.edge);Cell at;
  if(!m.freePosition(s,center*(1/unit)+V{0,m.floorPlane,0},p,at)||m.colliding(s,at,p)>=0)return false;
  m.append(s,at,p);return true;
 };
 // Two precast walls anchored to the same floor, with a 2.7 mm gap.
 if(!slab(2,{0,.09f,1.65f},{6,.18f,3.8f})||
    !slab(3,{-1.2f,1.38f,0},{2.4f,2.4f,.18f})||
    !slab(3,{1.2027f,1.38f,0},{2.4f,2.4f,.18f})||
    !slab(1,{-2.49f,1.38f,1.11f},{.18f,2.4f,2.4f}))return 671;
 s.joints[s.jointCount++]={0,1,100};
 s.joints[s.jointCount++]={0,2,100};
 s.joints[s.jointCount++]={1,3,100};
 Connection glue={1,2,100,GLUE,2,50,50};JointSite site;
 if(jointSite(s,glue,site)||!app.file.encode(s,app.options))return 672;
 app.mapChanged(true);app.cam.yaw=-.38f;app.cam.tilt=-.34f;app.cam.basis();
 app.cam.p=V{0,1.25f,.2f}*(1/unit)-app.cam.d*(6.4f/unit);
 mouse(40,27);key('9');
 auto select=[&](int i){
  Point p=app.cam.project(s.center(i)+V{0,.3f,.09f}*(1/unit),W,Ht);
  mouse(p.x,p.y,true);
 };
 V original[]={s.center(1),s.center(2)};
 float width=s.span[1].x;
 for(int pass=0;pass<2;pass++){
  int first=1+pass,second=2-pass;
  select(first);input.key[16]=true;select(second);input.key[16]=false;
  if(m.selectionCount(s)!=2||!m.selected(s,1)||!m.selected(s,2))return 673;
  // Reverse the pick order and use the alternative button under Fasteners.
  if(pass){
   mouse(1360,518,true);frame();if(!app.fastener.open)return 678;
   mouse(1200,222,true);
  }
  float buttonY=pass?530.f:242.f;
  app.clock+=10;mouse(1320,buttonY);
  const auto& plan=app.extension;
  if(!app.showingExtension||plan.error||plan.first!=first||plan.second!=second||
     plan.axis!=(pass?-1:1)||ab(plan.gap-gap)>.000005f||s.span[first].x!=width||m.history.cursor)return 674;
  if(!pass)shot("extend-preview");
  mouse(1320,buttonY,true);frame();
  auto filled=[&](){
   V delta={pass?-gap*.5f:gap*.5f,0,0};
   return ab(s.span[first].x-width-gap)<.000005f&&s.span[second].x==width&&
          len(s.center(first)-original[first-1]-delta)<.000005f&&
          len(s.center(second)-original[second-1])<.000005f&&
          s.jointCount==3&&jointSite(s,glue,site)&&!solidsOverlap(s,1,2);
  };
  if(!filled()||m.history.cursor!=1)return 675;
  if(!pass){
   key('Z');frame();
   if(jointSite(s,glue,site)||s.span[1].x!=width||m.selectionCount(s)!=2)return 676;
   key('Y');frame();if(!filled())return 677;
   key('Z');frame();
  }
 }
 // Apply the original glue draft without reselecting either panel.
 if(!app.fastener.open||app.fastener.kind!=GLUE)return 678;
 mouse(1200,637,true);
 if(s.jointCount!=4||s.joints[3].kind!=GLUE||!m.linksPair(s.joints[3],1,2)||
    !app.file.encode(s,app.options))return 679;
 app.clock+=10;mouse(40,27);shot("extend-glue");
 key(27);
 puts("Extend: Shift-select two wall panels in either order, preview, fixed far edge, undo, redo and glue PASS");
 return 0;
}
