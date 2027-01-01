#pragma once
static int modesSmoke(){
 auto& s=app.scene;auto& m=app.map;
 auto frame=[](){app.frame(1440,840,.016);if(glGetError()!=0)exit(2);};
 auto key=[&](int k){input.press[k]=true;frame();};
 auto mouse=[&](Point p,bool click=false,bool hold=false){
  app.mouseX=p.x;app.mouseY=p.y;input.click=click;input.hold=hold;frame();
 };
 auto project=[&](V p){return app.cam.project(p,W,Ht);};
 const Point cubes={55,96},parts={160,96};
 app.options.defaults();app.load(0);s.make(3);s.dims={1,1};app.enterStudio();
 m.defaults();m.history.clear();m.keepAxes=m.replace=m.mirrorX=m.mirrorZ=false;
 m.alignMode=0;m.tools[SLAB]={};
 app.fault=nullptr;app.hidden=app.materialTab=app.meter.info=false;
 app.setMaterial(1);
 float u=s.dims.unit();
 auto world=[&](V v){return v*(1/u)+V{0,m.floorPlane,0};};

 // One bridge, one scene. Ordinary masonry piers, two steel sections
 // and a timber deck with the last plank still to place.
 for(int x=-3;x<=3;x+=6)for(int z=-1;z<=1;z++)for(int y=0;y<3;y++){
  int mat=y==1?1:6;
  Paint p=palette[mat].paint;p.kg=densities[mat];
  m.put(s,{x,y,z},p);
 }
 auto piece=[&](int kind,int mat,V mid,V size){
  Paint p=palette[mat].paint;p.form=CUBOID;p.span=size*(1/u);
  p.member.kind=kind;p.member.align(kind==SLAB?2:1);
  if(p.member.profile())p.member.wall=.045f/u;
  p.kg=densities[mat]*paintVolume(p,s.dims.edge);Cell c;
  if(!m.freePosition(s,world(mid),p,c)||m.colliding(s,c,p)>=0)return false;
  m.append(s,c,p);return true;
 };
 float deck=2*s.dims.spacing()+1.56f;
 for(int z=-1;z<=1;z+=2)
  if(!piece(I_BEAM,3,{0,deck-.28f,z*s.dims.spacing()},{7.2f,.56f,.38f}))return 600;
 V plank={.9f,.18f,2.7f};
 for(int j=0;j<7;j++)
  if(!piece(SLAB,2,{(j-3.5f)*plank.x,deck+.09f,0},plank))return 601;
 int n=s.n;
 app.mapChanged(true);app.cam.yaw=-.38f;app.cam.tilt=-.48f;app.cam.basis();
 app.cam.p=world({0,2,0})-app.cam.d*(11.f/u);
 app.clock+=10;mouse({40,29});mouse(cubes,true);frame();
 if(m.construction||m.tool!=BRUSH||m.brush.form!=BLOCK)return 602;
 Point pier=project(s.center(m.at({3,1,1})));
 Point edge=project(world({2.7f,deck+.09f,.2f}));
 mouse(project(s.center(m.at({-3,1,1}))+V{0,0,.5f*blockSide}));frame();
 if(m.amount!=1||m.blocked||m.inks[0].form!=BLOCK)return 603;
 shot("mode-cubes");

 // All cube-only state must be parked before the first free placement.
 m.radius=2;m.height=3;m.level=4;m.mirrorX=m.replace=m.slice=true;m.onSurface=false;
 app.meter.densityInput=false;m.brush.kg=173.f;
 Paint brick=m.brush;mouse(parts,true);frame();
 if(!m.construction||!m.placingBar()||m.slice||m.level||m.mirrorX||m.replace||!m.onSurface)return 604;
 mouse({94,369},true);if(!m.placingBar()||m.brush.member.kind!=PLAIN)return 605;
 mouse({94,195},true);if(!m.framing()||m.brush.member.kind!=SLAB)return 606;
 m.meters=plank;app.setMaterial(2);frame();
 for(int k='2';k<='4';k++){
  key(k);if(!m.construction||m.tool!=BRUSH||m.brush.member.kind!=SLAB)return 607;
 }
 app.clock+=10;mouse(edge);frame();
 if(!m.flushRow||!m.freePlan||m.amount!=1||m.blocked||m.overflow)return 608;
 shot("mode-structures");
 m.keepAxes=true;m.alignMode=2;m.autoHeight=false;key('X');
 if(!m.atHeight||ab(m.heightM-deck)>.0001f)return 609;
 key('K');frame();
 if(m.construction||m.keepAxes||m.alignMode||!m.autoHeight||m.radius!=2||m.height!=3||m.level!=4||!m.mirrorX||!m.replace||
    !m.slice||m.onSurface||!samePaint(m.brush,brick)||app.meter.densityInput)return 610;
 if(s.n!=n||m.history.cursor)return 611;
 m.radius=0;m.height=1;m.level=0;m.mirrorX=m.replace=m.slice=false;m.onSurface=true;
 key('K');frame();
 if(!m.construction||!m.keepAxes||m.alignMode!=2||!m.atHeight||m.autoHeight||ab(m.heightM-deck)>.0001f||
    !app.meter.densityInput||m.brush.surface.kind!=2||len(m.meters-plank)>.0001f)return 612;
 m.alignMode=0;m.keepAxes=false;key('X');mouse(edge,true,true);
 if(!m.placingFree||m.blocked||s.n!=n)return 613;
 // Releasing the mouse in the same frame as K must not commit a ghost.
 input.hold=false;key('K');frame();
 if(m.construction||s.n!=n||m.placingFree||m.history.cursor)return 614;
 key('K');mouse(edge,true);mouse({40,29});
 if(s.n!=n+1||s.member[n].kind!=SLAB||m.history.cursor!=1||
    len(s.center(n)-world({3.15f,deck+.09f,0}))>.0001f)return 615;
 mouse(cubes,true);key('Z');
 if(m.construction||s.n!=n||m.history.cursor)return 616;
 key('Y');if(m.construction||s.n!=n+1||s.member[n].kind!=SLAB)return 617;

 // The eyedropper samples another family's material, never its shape.
 Point board=project(s.center(n));
 for(int k='5';k<='7';k++){
  key(k);mouse(board,true);
  if(s.n!=n+1||s.surface[n].kind!=2||m.history.cursor!=1)return 627;
 }
 key('8');mouse(board,true);
 if(m.construction||m.tool!=BRUSH||m.brush.form!=BLOCK||m.brush.surface.kind!=2)return 618;
 key('K');
 for(int k='5';k<='7';k++){
  key(k);mouse(pier,true);
  if(s.n!=n+1||m.history.cursor!=1||m.partCount)return 628;
 }
 m.replace=true;key('1');mouse(pier,true);m.replace=false;
 if(s.n!=n+1||m.history.cursor!=1)return 629;
 key('8');mouse(pier,true);
 if(!m.construction||!m.placingBar()||m.brush.member.kind!=SLAB||
    m.brush.surface.kind!=1||len(m.meters-plank)>.0001f)return 619;
 key('9');mouse(board,true);
 if(m.selectionCount(s)!=1||!m.selected(s,n)||!m.construction)return 620;
 key(13);if(!m.itemEdit.open||m.itemEdit.id!=n)return 621;
 key(27);if(m.itemEdit.open||!m.construction||m.tool!=SELECT)return 622;
 key('K');if(m.construction||m.tool!=SELECT||!m.selected(s,n))return 623;
 key('K');if(!m.construction||m.tool!=SELECT||!m.selected(s,n))return 624;
 key('1');if(!m.construction||!m.placingBar()||m.brush.member.kind!=SLAB)return 625;
 key('9');mouse(parts,true);
 if(!m.construction||!m.placingBar()||m.brush.member.kind!=SLAB||s.n!=n+1||m.history.cursor!=1)return 626;
 // Changing cube physics is reversible. Keep mixed scenes, the structural
 // bending switch and custom masses intact.
 mouse(cubes,true);app.options.flex=1;
 m.history.clear();m.dirty=false;app.sim.estimate=1;
 app.setMaterial(1);float savedMass=s.kg[0];
 if(app.options.realisticCubes||ab(m.brush.kg-densities[1])>.001f)return 630;
 mouse({1348,581},true);frame();
 if(!app.options.realisticCubes||!app.options.flex||!m.dirty||app.sim.estimate!=0||m.history.cursor!=1)return 631;
 mouse({1348,581},true);if(m.history.cursor!=1)return 632;
 key('Z');if(app.options.realisticCubes||!app.options.flex)return 633;
 key('Y');if(!app.options.realisticCubes||s.n!=n+1||s.kg[0]!=savedMass)return 634;
 app.clock+=10;mouse(pier);key('I');frame();shot("realistic-cubes");key('I');
 key('K');key('K');if(!app.options.realisticCubes||!app.options.flex)return 635;
 key('B');mouse({1350,219},true);frame();
 if(app.options.realisticCubes||!app.options.flex)return 636;
 mouse({1350,219},true);if(!app.options.realisticCubes||!app.options.flex)return 637;
 // Free forms reject node solvers. A cube-only scene may switch to
 // either solver, including through the fracture settings shortcut.
 mouse({1220,189},true);if(!app.options.realisticCubes||app.options.nodes)return 638;
 app.load(0);mouse({1374,189},true);
 if(!app.options.local()||app.options.realisticCubes)return 639;
 key('B');mouse({1348,581},true);
 if(!app.options.realisticCubes||app.options.nodes||app.options.impact.enabled)return 640;
 key('B');mouse({1208,139},true);mouse({1240,227},true);
 if(!app.options.nodes||app.options.realisticCubes)return 641;
 puts("Cube material mode: editor, undo, mixed frames, physics tab and node transitions PASS");
 puts("Editor modes: independent brushes, free placement, cancel on switch, shared scene, undo, eyedropper and inspection PASS");
 return 0;
}
