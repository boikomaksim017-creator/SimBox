#pragma once
// A new draft never replaces the selected fastener. Prefer mirrored
// positions, then other free sites. Keep hinges on the same axis.
inline bool Application::FastenerEdit::another(const Scene& scene){
 read(scene,index);
 if(kind==WELD)return false;
 if(flexible()){
  if(draft().manual()){index=-1;return true;}
  // Try parallel runs across the same two faces first. Auto can alias
  // an explicit face, so compare the resolved pair at both ends.
  auto take=[&](int x,int y){
   auto c=draft();c.u=x;c.v=y;
   V start,end;
   if(!tetherEnds(scene,c,start,end)||MapEditor::tetherOccupied(scene,c))return false;
   faceA=x;faceB=y;index=-1;return true;
  };
  if(take(0,0))return true;
  const int faces[]={3,4,5,6,1,2};
  for(int x:faces)if(take(x,x))return true;
  for(int x:faces)for(int y:faces)if(x!=y&&take(x,y))return true;
  // Even when every face centre is taken, allow a custom site.
  index=-1;return true;
 }
 bool occupied[101][101]={};
 for(int k=0;k<scene.jointCount;k++){
  auto c=scene.joints[k];
  if(MapEditor::linksPair(c,a,b)&&pointJoint(c.kind))occupied[c.u][c.v]=true;
 }
 auto take=[&](int x,int y){
  if(occupied[x][y])return false;
  if(surfaceJoint(kind))kind=BOLT;
  u=x;v=y;index=-1;return true;
 };
 if(kind==HINGE){
  JointSite site;
  if(!jointSite(scene,draft(),site))return false;
  V pin=rotate(scene.rotation(a),directionOf(axis));
  bool horizontal=ab(dot(site.u,pin))>.99f;
  bool vertical=ab(dot(site.v,pin))>.99f;
  if(horizontal||vertical){
   auto along=[&](int t){return horizontal?take(t,v):take(u,t);};
   int t=horizontal?u:v;
   if(along(t==50?80:100-t)||along(50))return true;
   for(int i=10;i<100;i+=10)if(along(i))return true;
   for(int i=0;i<=100;i++)if(along(i))return true;
   return false;
  }
 }
 if(point()&&(take(u,v==50?80:100-v)||take(100-u,v)||take(100-u,100-v)))return true;
 const int positions[]={20,80,50};
 for(int x:positions)for(int y:positions)if(take(x,y))return true;
 for(int x=0;x<=100;x++)for(int y=0;y<=100;y++)if(take(x,y))return true;
 return false;
}

inline void Application::extendButton(float x,float y,float w,float h){
 bool apply=btn(x,y,w,h,"Удлинить до грани",1,13);
 if(!hover(x,y,w,h))return;
 showingExtension=true;
 if(!apply){extension=map.extendPreview(scene);return;}
 if(const char* issue=map.extendToFace(scene,&extension)){notify(issue);return;}
 showingExtension=false;
 mapChanged();
 static char message[144];
 formatText(message,"Деталь № %d удлинена на %.4g мм. Можно установить крепёж",
            extension.first+1,double(extension.gap*scene.dims.unit()*1000));
 notify(message);
}

inline void Application::drawExtension(){
 auto& e=extension;
 constexpr u32 fixed=0x65efda;
 V n=e.from.normal;
 Point a=cam.project(e.contact,W,Ht),b=cam.project(e.contact+n*e.gap,W,Ht);
 // Use the projected normal even if both contact points round to one pixel.
 V ray=e.contact-cam.p;
 V tangent=n*dot(ray,cam.d)-ray*dot(n,cam.d);
 float dx=dot(tangent,cam.r),dy=-dot(tangent,cam.u);
 float length=float(sqrt(dx*dx+dy*dy));
 if(length>.0001f){dx/=length;dy/=length;}else dx=dy=0;
 float spread=maxv(0.f,2.f-((b.x-a.x)*dx+(b.y-a.y)*dy)*.5f);
 auto face=[&](MapEditor::PickFace f,u32 color,float shift){
  Point v[4];
  for(int j=0;j<4;j++){
   v[j]=cam.project(f.center+f.u*(j==1||j==2?1.f:-1.f)+f.v*(j<2?-1.f:1.f),W,Ht);
   v[j].x+=shift*dx;v[j].y+=shift*dy;
   if(v[j].x<248||v[j].x>W-314||v[j].y<166||v[j].y>Ht-120)return;
  }
  tri(v[0],v[1],v[2],0x38000000|color);tri(v[0],v[2],v[3],0x38000000|color);
  for(int j=0;j<4;j++){
   Point p=v[j],q=v[(j+1)%4];
   line(p.x,p.y,q.x,q.y,4,0x95111c27);line(p.x,p.y,q.x,q.y,2,color);
  }
 };
 face(e.from,orange,-spread);face(e.to,fixed,spread);
 if(length<=.0001f||a.x<0||b.x<0)return;
 float x=(a.x+b.x)*.5f,y=(a.y+b.y)*.5f;
 if(x<350||x>W-416||y<246||y>Ht-204)return;
 auto at=[&](float t,float side=0.f){return Point{x+dx*t-dy*side,y+dy*t+dx*side};};
 Point p=at(-38),q=at(36);
 line(p.x,p.y,q.x,q.y,9,0x131a22);line(p.x,p.y,q.x,q.y,4,orange);
 tri(at(43),at(22,12),at(22,-12),0x131a22);
 tri(at(38),at(25,7),at(25,-7),orange);
 auto tag=[&](Point t,int id,u32 color){
  char text[24];formatText(text,"№ %d",id+1);
  float w=width(text,14)+16;
  box(t.x-w*.5f,t.y-13,w,26,0x131a22);label(t.x,t.y,text,14,color,1);
 };
 tag(at(-64),e.first,orange);tag(at(64),e.second,fixed);
 char size[32];formatText(size,"+%.4g мм",double(e.gap*scene.dims.unit()*1000));
 float w=width(size,15)+20;
 Point t=ab(dx)>.7f?Point{x,y-39}:Point{x+w*.5f+24,y};
 if(t.x+w*.5f<W-314){
  box(t.x-w*.5f,t.y-14,w,28,0x131a22);
  label(t.x,t.y,size,15,white,1);
 }
}

inline void Application::tetherPointer(){
 auto& f=fastener;
 if(!input.hold||input.click)f.dragEnd=0;
 if(!f.flexible()||f.a<0||f.b<0||f.a>=scene.n||f.b>=scene.n)return;
 f.pinFaces(scene);
 if(hidden||input.right||input.blurred||meter.loads||meter.ruler||field.active()||
    overInstruments()||input.x<=247||input.x>=W-315||input.y<170||input.y>Ht-122){
  f.dragEnd=0;return;
 }
 if(!input.click&&!f.dragEnd)return;
 V ray=cam.ray(input.x,input.y,W,Ht);
 RayCell h=hitCell(scene,map,cam.p,ray,true);
 if(h.index!=f.a&&h.index!=f.b){
  if(input.click)notify("Щёлкните по одной из двух выделенных деталей");
  return;
 }
 int end=h.index==f.b;
 if(f.dragEnd&&f.dragEnd!=end+1)return;
 Paint p=scene.paint(h.index);
 if(p.part||(p.form!=BLOCK&&p.form!=CUBOID)){notify("Выберите плоскую грань детали");return;}
 int face=2*h.localAxis+(h.localSide>0?1:2);
 V local=rotate(unturn(p.rotation()),cam.p+ray*h.distance-p.stock(scene.home[h.index]));
 f.anchors[end].read(tetherPick(p,face,h.part,local));
 (end?f.faceB:f.faceA)=face;f.activeEnd=end;f.dragEnd=end+1;notice=nullptr;
}

inline void Application::anchorControls(float x,float y,float w){
 auto& f=fastener;
 if(f.a<0||f.b<0||f.a>=scene.n||f.b>=scene.n)return;
 for(int i=0;i<2;i++){
  if(btn(x+10+102*i,y+37,96,28,i?"Точка Б":"Точка А",f.activeEnd==i,13))f.activeEnd=i;
 }
 int end=f.activeEnd,face=f.resolved(scene,end);
 auto& a=f.anchors[end];
 if(scene.member[end?f.b:f.a].profile()&&!a.picked){
  label(x+12,y+91,"Щёлкните по полке",14,white);
  label(x+12,y+114,"или стенке профиля",14,muted);
 }else{
  const char* names[]={"","X, %","Y, %","Z, %"};
  number(x+10,y+72,w-20,names[tetherU(face)],a.u,0,100,1,"%.2f");
  number(x+10,y+105,w-20,names[tetherV(face)],a.v,0,100,1,"%.2f");
  f.pinFaces(scene);
 }
 if(btn(x+10,y+143,w-20,32,"Сбросить точку",0,13)){a.read({});notice=nullptr;}
}

inline bool Application::tetherControls(float x,float y,const bool* installed){
 auto& f=fastener;
 char text[96];
 for(int i=ROPE;i<FASTENER_COUNT;i++){
  float top=y+107+32*(i-ROPE);
  if(btn(x+12,top,264,28,fastenerName(i),i==f.kind,14)){
   f.kind=i;notice=nullptr;
  }
  if(installed[i])circle(x+24,top+14,3,0x65efce);
 }
 auto end=[&](float top,const char* name,int id,int side,int& face,u32 color){
  const char* names[]={"Авто","+X","-X","+Y","-Y","+Z","-Z"};
  auto& anchor=f.anchors[side];
  formatText(text,"%s    Деталь № %d",name,id+1);
  label(x+14,top,text,14,color);
  formatText(text,anchor.point().manual()?"Вручную %s":"Грань %s",names[f.resolved(scene,side)]);
  label(x+274,top,text,13,muted,2);
  for(int j=0;j<=6;j++){
   float left=x+12+(j?54+(j-1)*35:0);
   if(btn(left,top+14,j?32:51,29,names[j],j==face,13)){
    face=j;anchor.read({});f.activeEnd=side;notice=nullptr;
   }
  }
 };
 end(y+219,"А",f.a,0,f.faceA,orange);
 end(y+282,"Б",f.b,1,f.faceB,0x65efce);
 integer(x+14,y+340,260,"Запас длины, %",f.slack,0,100);
 box(x+12,y+380,264,76,0x0d151e,6);
 V a,b;
 auto c=f.draft();
 if(!tetherEnds(scene,c,a,b)){
  label(x+144,y+405,"Нет пролёта между точками",15,0xff947f,1);
  label(x+144,y+432,"Выберите другие грани",14,muted,1);
  label(x+14,y+480,"Подходят кубы, брусья и каркас",13,muted);
  return false;
 }
 float span=len(b-a)*scene.dims.unit();
 label(x+24,y+401,"Между точками",14,muted);
 formatText(text,"%.5g м",double(span));
 label(x+264,y+401,text,15,white,2);
 label(x+24,y+435,"Длина с запасом",14,muted);
 formatText(text,"%.5g м",double(span*(1.f+f.slack*.01f)));
 label(x+264,y+435,text,16,0x65efce,2);
 bool duplicate=map.tetherOccupied(scene,c,f.index);
 label(x+14,y+480,duplicate?"Эти точки уже соединены":
   f.slack?"Сначала связь свободно провисает":"Связь без провисания",13,duplicate?0xff947f:muted);
 return !duplicate;
}

inline bool Application::contactControls(float x,float y,const bool* installed){
 auto& f=fastener;char text[96];
 for(int i=0;i<ROPE;i++){
  if(btn(x+12+134*(i%2),y+107+28*(i/2),130,25,fastenerName(i),i==f.kind,13)){
   f.kind=i;notice=nullptr;
  }
  if(installed[i])circle(x+23+134*(i%2),y+119+28*(i/2),3,0x65efce);
 }
 rect(x+12,y+337,264,1,border);
 JointSite site;
 bool canInstall=jointSite(scene,f.draft(),site);
 if(!canInstall){
  label(x+14,y+360,"Нет контакта граней",15,0xff947f);
  label(x+14,y+391,"Для верёвки или троса откройте",14,muted);
  label(x+14,y+413,"вкладку «Гибкие связи».",14,muted);
  if(btn(x+12,y+438,94,37,"Вплотную",0,13)){
   if(map.closeGap(scene)){mapChanged();notify("Зазор закрыт");}
   else notify("Не удалось сблизить грани. Измените выделение");
  }
  extendButton(x+112,y+438,164,37);
 }else if(f.point()){
  label(x+14,y+355,"Точка на грани",14);
  label(x+276,y+355,"ЛКМ на схеме",13,muted,2);
  const float a=x+20,b=y+378,side=78;
  if(clicked(a-5,b-5,side+11,side+11)){
   f.u=clamp(int(100*(input.x-a)/side+.5f),0,100);
   f.v=clamp(int(100*(b+side-input.y)/side+.5f),0,100);
  }
  integer(x+115,y+383,160,"U, %",f.u,0,100);
  integer(x+115,y+421,160,"V, %",f.v,0,100);
  box(a-6,b-6,side+12,side+12,0x0d151e,6);
  for(int j=0;j<=4;j++){
   u32 tint=j==2?0x59758b:border;
   float t=j*side*.25f;
   line(a,b+t,a+side,b+t,1,tint);line(a+t,b,a+t,b+side,1,tint);
  }
  for(int k=0;k<scene.jointCount;k++){
   auto c=scene.joints[k];
   if(k!=f.index&&map.linksPair(c,f.a,f.b)&&pointJoint(c.kind))
    circle(a+side*c.u*.01f,b+side*(100-c.v)*.01f,3.5f,0x65efce);
  }
  circle(a+side*f.u*.01f,b+side*(100-f.v)*.01f,5,orange);
  if(f.kind==HINGE){
   formatText(text,"Ось детали № %d",f.a+1);
   label(x+14,y+484,text,13,muted);
   for(int i=1;i<=3;i++)
    if(btn(x+143+45*(i-1),y+470,42,27,i==1?"X":i==2?"Y":"Z",f.axis==i,13))f.axis=i;
  }else label(x+14,y+484,f.kind==BALL_JOINT?"Вращение вокруг точки":"Крепление в выбранной точке",13,muted);
 }else{
  label(x+14,y+364,f.kind?"По всей площади контакта":"Жёсткий стык в центре",15);
  float unit=scene.dims.unit();
  formatText(text,"Общая площадь     %.5g м²",site.area*unit*unit);
  label(x+14,y+399,text,14,0x86e5e8);
  if(f.kind==WELD){
   label(x+14,y+435,"Стык занимает всю пару.",14,muted);
   label(x+14,y+458,"Для болтов смените тип.",14,muted);
  }else{
   label(x+14,y+435,"Один слой на пару деталей.",14,muted);
   label(x+14,y+458,"Можно добавить точки крепежа.",14,muted);
  }
 }
 return canInstall;
}

inline void Application::fastenerPanel(int links){
 auto& f=fastener;
 const float x=W-304,y=75;
 char text[48];
 // Walk only the connectors carried by these two parts, preserving
 // endpoint order because percentages and the hinge axis are local to A.
 bool installed[FASTENER_COUNT]={};
 int first=-1,last=-1,previous=-1,next=-1,position=0;
 for(int k=0;k<scene.jointCount;k++){
  if(!map.linksPair(scene.joints[k],f.a,f.b))continue;
  installed[scene.joints[k].kind]=true;
  if(first<0)first=k;
  last=k;
  if(k<f.index)previous=k;
  if(k<=f.index)position++;
  else if(next<0)next=k;
 }
 if(f.index==-2||f.index>=scene.jointCount||
    (f.index>=0&&!map.linksPair(scene.joints[f.index],f.a,f.b))){
  if(first>=0){f.read(scene,first);position=1;}
  else f.index=-1;
 }
 box(x,y,288,592,panel,9);
 if(f.kind==HINGE){
  if(btn(x+12,y+9,108,29,f.tune?"К точке":"Ход и упор",f.tune||f.stop.enabled(),13))f.tune=!f.tune;
 }else label(x+13,y+23,"Крепёж",18);
 if(btn(x+126,y+9,150,29,"К выделению    Esc",0,13)){
  f.open=false;shownJoint=-1;notice=nullptr;return;
 }
 bool contact=btn(x+12,y+41,130,24,"На стыке",!f.flexible(),13);
 bool tether=btn(x+146,y+41,130,24,"Гибкие связи",f.flexible(),13);
 if((contact&&f.flexible())||(tether&&!f.flexible())){f.tune=false;f.switchTab();notice=nullptr;}
 if(btn(x+12,y+69,34,29,"<",0,15)&&links)f.read(scene,previous<0?last:previous);
 if(btn(x+140,y+69,34,29,">",0,15)&&links)f.read(scene,next<0?first:next);
 if(f.index<0)formatText(text,"Новое");else formatText(text,"%d из %d",position,links);
 label(x+93,y+83,text,minv(14.f,14.f*89/maxv(1.f,width(text,14))),white,1);
 bool canAdd=f.index>=0&&scene.joints[f.index].kind!=WELD;
 if(btn(x+180,y+69,96,29,"+ Ещё",canAdd?1:0,14)){
  if(!links||f.index<0)notify("Сначала установите крепление");
  else if(!canAdd)notify("Смените тип стыка и нажмите «Изменить»");
  else if(!f.another(scene))notify("Нет свободной точки. Выберите другое крепление");
  else notice=nullptr;
 }
 bool canInstall;
 if(f.kind==HINGE&&f.tune){stopPanel(x,y);canInstall=f.stop.valid();}
 else canInstall=f.flexible()?tetherControls(x,y,installed):contactControls(x,y,installed);
 number(x+14,y+507,260,"Прочность, кН",f.limit,.01f,1.e8f,1,"%.5g");
 bool apply=btn(x+12,y+547,f.index<0?264:158,34,
    options.nodes?"Включить «Блоки»":f.index<0?"Установить":"Изменить",canInstall?2:0,14);
 bool remove=f.index>=0&&btn(x+175,y+547,101,34,"Снять",0,14);
 if(!apply&&!remove)return;
 if(options.nodes){cubePhysics(0);return;}
 int index=f.index<0?scene.jointCount:f.index;
 if(const char* issue=map.editFastener(scene,f.draft(),f.index,remove)){notify(issue);return;}
 mapChanged();
 if(!remove)f.read(scene,index);
 notify(remove?"Крепление снято":"Крепление сохранено");
}

// A layer can share its centroid with a bolt. Draw it around the point
// and put its caption on the opposite side to keep both states visible.
static void layerMark(Point p,u32 color){
 for(int i=-1;i<=1;i+=2)for(int j=-1;j<=1;j+=2){
  float x=p.x+i*12,y=p.y+j*12;
  line(x,y,x-5*i,y,4,0x111921);line(x,y,x,y-5*j,4,0x111921);
  line(x,y,x-5*i,y,2,color);line(x,y,x,y-5*j,2,color);
 }
}
inline void Application::fastenerPreview(){
 auto& f=fastener;JointSite site;
 if(f.flexible()){
  V a,b;
  if(!tetherEnds(scene,f.draft(),a,b))return;
  TetherCurve cable(a,b,len(b-a)*(1.f+f.slack*.01f));
  // Clip before drawing. Either end can be off-screen at close zoom.
  auto segment=[&](V u,V v){
   float start=dot(u-cam.p,cam.d),end=dot(v-cam.p,cam.d);
   if(maxv(start,end)<.06f)return;
   if(start<.06f)u+=(v-u)*((.06f-start)/(end-start));
   else if(end<.06f)v+=(u-v)*((.06f-end)/(start-end));
   Point p=cam.project(u,W,Ht),q=cam.project(v,W,Ht);
   float lo=0,hi=1,dx=q.x-p.x,dy=q.y-p.y;
   auto clip=[&](float x,float d,float l,float r){
    if(ab(d)<.00001f)return x>=l&&x<=r;
    float i=(l-x)/d,j=(r-x)/d;
    lo=maxv(lo,minv(i,j));hi=minv(hi,maxv(i,j));return lo<hi;
   };
   if(!clip(p.x,dx,250,W-317)||!clip(p.y,dy,170,Ht-122))return;
   line(p.x+lo*dx,p.y+lo*dy,p.x+hi*dx,p.y+hi*dy,6,0x151d27);
   line(p.x+lo*dx,p.y+lo*dy,p.x+hi*dx,p.y+hi*dy,3,orange);
  };
  V prev=a;
  for(int i=1;i<=cable.steps;i++){
   V next=cable.at(float(i)/cable.steps);
   segment(prev,next);prev=next;
  }
  auto marker=[&](V v,const char* name,u32 color){
   Point p=cam.project(v,W,Ht);
   if(p.x<255||p.x>W-322||p.y<174||p.y>Ht-131)return;
   circle(p.x,p.y,13,0x151d27);circle(p.x,p.y,10,color);
   label(p.x,p.y,name,14,0x101923,1);
  };
  marker(a,"А",orange);marker(b,"Б",0x65efce);
  return;
 }
 if(!jointSite(scene,f.draft(),site))return;
 V origin=site.point;
 float depth=dot(origin-cam.p,cam.d);
 if(depth<=.1f)return;
 Point p=cam.project(origin,W,Ht);
 if(p.x<255||p.x>W-322||p.y<174||p.y>Ht-131)return;
 if(f.kind==HINGE){
  V d=rotate(scene.rotation(f.a),directionOf(f.axis))*(depth*.055f/cam.focal);
  auto a=cam.project(origin-d,W,Ht),b=cam.project(origin+d,W,Ht);
  line(a.x,a.y,b.x,b.y,5,0x111921);line(a.x,a.y,b.x,b.y,2.5f,orange);
 }
 if(surfaceJoint(f.kind))layerMark(p,orange);
 else{circle(p.x,p.y,11,0x141d29);circle(p.x,p.y,8,orange);circle(p.x,p.y,4,0x141d29);}
 char name[96];formatText(name,"%s    %.5g кН",fastenerName(f.kind),double(f.limit));
 float w=width(name,13)+19,c=clamp(p.x,249+w*.5f,W-316-w*.5f);
 float y=(p.y<211||(surfaceJoint(f.kind)&&p.y<Ht-161))?p.y+30:p.y-27;
 box(c-w*.5f,y-13,w,26,0xfa191e26);label(c,y,name,13,orange,1);
}

inline void Application::selectionPanel(){
 auto& m=map;
 const float x=W-304,w=288;
 float y=75;
 char s[120];
 int count=0,first=-1,last=-1,links=0,id=-1,slabs=0;
 double mass=0;
 for(int i=0;i<scene.n;i++)if(m.selected(scene,i)){if(!count)first=i;count++;last=i;mass+=scene.kg[i];slabs+=scene.member[i].kind==SLAB;}
 for(int k=0;k<scene.jointCount;k++){
  auto c=scene.joints[k];
  if(m.selected(scene,c.a)&&m.selected(scene,c.b)){links++;id=k;}
 }
 if(fastener.open){
  if(count==2&&m.linksPair(fastener.draft(),first,last)){fastenerPanel(links);return;}
  fastener.open=false;
 }
 if(links!=1)id=-1;
 if(id!=shownJoint&&id>=0)m.limitKN=scene.joints[id].limit;
 shownJoint=id;
 box(x,y,w,195,panel,9);
 label(x+15,y+23,"Выделение",17);
 formatText(s,"%d из %d",count,scene.n);
 label(x+w-15,y+23,s,14,0x86e5e8,2);
 if(count==1)formatText(s,"%s    /    %s",scene.objectTitle(last),scene.title(last));
 else if(count)formatText(s,"Общая масса    %.6g кг",mass);
 else formatText(s,"Щёлкните или обведите детали");
 label(x+15,y+52,s,minv(14.f,252*14/maxv(1.f,width(s,14))),muted);
 if(btn(x+12,y+76,129,32,"Выбрать всё",0,13))m.selectAll(scene);
 if(btn(x+147,y+76,129,32,"Снять выбор",0,13)){m.cancel();m.clearSelection();}
 if(btn(x+12,y+114,129,32,"Копировать",0,13)){
  if(m.copy(scene))changeTool(STAMP);else notify("Сначала выберите детали");
 }
 if(btn(x+147,y+114,129,32,"Удалить   Del",count?1:0,13))input.press[46]=true;
 if(count==1){
  if(btn(x+12,y+152,151,31,"Инспектор  Enter",1,14)||(!m.dragging&&input.press[13])){
   m.cancel();m.beginObject(scene,last);return;
  }
  if(btn(x+167,y+152,109,31,"Материал",0,13)){m.cancel();materialTab=true;}
 }else if(count==2&&m.screenMode&&!m.dock.mode){
  if(btn(x+12,y+152,94,31,"Материал",0,13)){m.cancel();materialTab=true;}
  extendButton(x+112,y+152,164,31);
 }else if(btn(x+12,y+152,264,31,"Изменить материал",0,13)){m.cancel();materialTab=true;}

 y=280;
 box(x,y,w,174,panel,9);
 if(m.dock.mode==m.CUT_DOCK){
  label(x+15,y+21,"Запил торца",17);
  label(x+15,y+49,"Щёлкните по грани опоры",14,0x77ead5);
  if(btn(x+12,y+68,129,32,"Без болта",!m.cutBolt,14))m.cutBolt=false;
  if(btn(x+147,y+68,129,32,"С болтом",m.cutBolt,14))m.cutBolt=true;
  if(m.dock.ready){
   auto p=m.history.temp.paint(m.dock.beam);
   formatText(s,"Длина по оси    %.5g м",double(component(p.span,p.member.axis())*scene.dims.unit()));
   label(x+15,y+122,s,14,0x77ead5);
  }else label(x+15,y+122,"Ближний торец подстроится",13,muted);
  label(x+15,y+149,"Дальний останется на месте",13,muted);
 }else if(m.screenMode&&count&&m.dock.mode==m.FACE_DOCK){
  label(x+15,y+21,"Стыковка граней",17);
  bool second=m.dock.source.valid();
  label(x+15,y+46,second?"2    Куда поставить выделение":"1    Какой гранью поставить",14,0x77ead5);
  if(btn(x+12,y+65,129,32,"По центру",!m.dockPoint,14))m.dockPoint=false;
  if(btn(x+147,y+65,129,32,"По точкам",m.dockPoint,14))m.dockPoint=true;
  if(btn(x+12,y+104,264,31,m.dockWeld?"Создать стык    Вкл":"Создать стык    Выкл",m.dockWeld,14))m.dockWeld=!m.dockWeld;
  label(x+15,y+153,m.dockWeld?"Предел прочности задаётся ниже":"Без крепления. Только контакт",13,muted);
 }else if(m.screenMode&&count&&m.selection.active&&m.handleMode){
  const bool turn=m.handleMode==m.TURN_TOOL;
  bool uniform=!turn&&m.transformFrame(scene,m.handleMode).proportional;
  label(x+15,y+22,turn?"Вращение вокруг центра":uniform?"Масштаб группы":"Размер по местным осям",16);
  label(x+15,y+49,turn?"Тяните кольцо или введите угол":uniform?"Все оси меняются одновременно":"Тяните грань или задайте процент",13,muted);
  if(turn)number(x+14,y+69,260,"Поворот, °",m.degrees,-3600,3600,1,"%.2f");
  else number(x+14,y+69,260,"Масштаб, %",m.percent,.01f,10000,1,"%.2f");
  const char* captions[]={"X","Y","Z"};
  const u32 colors[]={0xff8061,0x68ebb3,0x6bbaff};
  for(int i=0;i<3;i++){
   float left=x+12+89*i;
   if(btn(left,y+106,85,32,"")&&m.beginTransform(scene,m.handleMode,i+1)){
    m.previewTransform(scene,turn?m.degrees*TransformHandles::tau/360:m.percent*.01f);
    if(m.finishTransform(scene))mapChanged();
    else if(m.transform.error)notify(m.transform.error);
   }
   label(left+42,y+122,captions[i],15,colors[i],1);
  }
  label(x+15,y+154,turn?"Кнопка оси применит поворот":"Кнопка оси изменит размер",13,muted);
 }else{
 if(count>1){
  int ref=m.reference>0&&m.reference<=scene.n&&m.selected(scene,m.reference-1)?m.reference-1:last;
  formatText(s,"По высоте детали № %d",ref+1);label(x+14,y+20,s,15);
  for(int mode=-1;mode<=1;mode++)if(btn(x+12+89*(mode+1),y+39,85,29,mode<0?"Низ":mode>0?"Верх":"Центр",0,13)){
   if(m.alignY(scene,mode,ref)){mapChanged();notify("Выровнено по высоте");}
   else notify("Уже выровнено, пересечение или выход за границу");
  }
 }else{
  label(x+15,y+23,"Перемещение",17);
  label(x+15,y+52,"Стрелки   X / Z       PgUp / PgDn   Y",13,muted);
 }
 number(x+14,y+77,260,"Шаг с Shift, мм",m.fineMM,1,1000,1,"%.1f");
 bool pair=slabs==2&&count==2;
 if(btn(x+(pair?202:153),y+119,pair?74:123,40,"90°    R",0,14))input.press['R']=true;
 if(pair){
  if(btn(x+12,y+119,96,40,"Плиты в ряд",0,13)){
   int ref=m.reference>0&&m.reference<=scene.n&&m.selected(scene,m.reference-1)?m.reference-1:last;
   if(const char* issue=m.lineUpSlabs(scene,ref))notify(issue);
   else{mapChanged();notify("Плиты выровнены по кромке");}
  }
 }
 if(btn(x+(pair?114:12),y+119,pair?82:134,40,"Вплотную",0,pair?13:14)){
  if(m.closeGap(scene)){mapChanged();notify("Зазор закрыт");}
  else notify(count!=2?"Выберите две детали":"Нужны две грани с зазором до одной ячейки");
 }

 }
 y=464;
 box(x,y,w,203,panel,9);
 label(x+15,y+24,"Соединения",17);
 formatText(s,"%d из %d",links,scene.jointCount);
 label(x+w-15,y+24,s,14,0x86e5e8,2);
 bool span=false;
 if(id>=0)formatText(s,"%s    %.6g кН",fastenerName(scene.joints[id].kind),double(scene.joints[id].limit));
 else if(links>0)formatText(s,"Креплений    %d",links);
 else if(count==2){
  JointSite site;V a,b;
  bool touching=jointSite(scene,{first,last,1,GLUE,2,50,50},site);
  span=!touching&&tetherEnds(scene,{first,last,1,ROPE},a,b);
  formatText(s,touching?"Есть контакт граней":"Нет контакта граней");
 }
 else formatText(s,count==1?"Shift + ЛКМ по второй":"Выберите две детали");
 label(x+15,y+54,s,minv(13.f,13.f*163/maxv(1.f,width(s,13))),muted);
 auto openFastener=[&](bool flexible){
  // The last object clicked with Shift is end B. Marquee selections
  // use the scene order and installed connections keep their own order.
  bool reverse=m.reference==first+1;
  m.cancel();notice=nullptr;
  fastener={true,reverse?last:first,reverse?first:last,-2,BOLT,2,50,50,m.limitKN,0,0,0,ROPE};
  for(auto& anchor:fastener.anchors)anchor.read({});
  if(flexible)fastener.switchTab();
 };
 if(btn(x+185,y+40,91,28,"Крепёж",count==2,14)){
  if(count!=2)notify("Выберите первую деталь и с Shift щёлкните по второй");
  else{openFastener(false);return;}
 }
 number(x+14,y+75,260,"Прочность, кН",m.limitKN,.01f,1.e8f,1,"%.5g");
 const char* action=span?"Гибкая связь":count==2&&links?(links>1?"Обновить все":"Обновить"):"Соединить";
 bool join=btn(x+12,y+118,146,37,action,count>=2?2:0,14);
 if(join&&span){openFastener(true);return;}
 bool remove=btn(x+164,y+118,112,37,"Разъединить",0,13);
 if(join||remove){
  if(m.dock.mode)m.cancel();
  int result=m.connectSelected(scene,remove);
  if(result>0){
   mapChanged();
   static char answer[128];
   formatText(answer,remove?"Удалено стыков    %d":"Креплений    %d     /     %.6g кН",result,double(m.limitKN));
   notify(answer);
  }else if(result<0)notify("Превышен лимит соединений");
  else if(count<2)notify("Выберите от двух деталей с помощью Shift или рамки");
  else notify(remove?"Внутри группы нет соединений":"Нужен контакт граней. Выберите брус или каркас");
 }
 if(m.screenMode&&count&&m.selection.active){
  bool trim=count==1&&!m.dock.mode&&scene.form[first]==CUBOID&&scene.member[first].kind<=BEAM;
  const char* text=m.dock.mode==m.CUT_DOCK?"Отменить запил    Esc":m.dock.mode?"Отменить стыковку    Esc":
    trim?"Стыковать    C":"Стыковать по граням    C";
  if(btn(x+12,y+163,trim?135:264,30,text,m.dock.mode!=0,14)||
     (!input.key[17]&&input.press['C'])){
   if(m.dock.mode==m.CUT_DOCK)m.cancel();else m.toggleDock(m.FACE_DOCK);
   notice=nullptr;
  }else if(trim&&btn(x+153,y+163,123,30,"Запил",1,14)){
   m.toggleDock(m.CUT_DOCK);m.dock.beam=first;notice=nullptr;
  }
 }else label(x+15,y+179,"Разрыв при превышении предела",13,muted);
}

// Clip each guide to the canvas. At close zoom both endpoints may be
// outside the window even though the seam is directly under the cursor.
static void edgeGuides(Camera& camera,const MapEditor::EdgeSnap& e,float unit){
 constexpr u32 green=0x75ffae,ink=0x10232a;
 V eye=rotate(unturn(e.frame),camera.p-e.center);
 for(int axis=1;axis<=3;axis+=2){
  if(!(e.mask&(1<<(axis-1))))continue;
  int sides=e.sides[axis/2];
  bool positive=sides==2||(sides==3&&component(eye,axis)>0);
  V base=directionOf(axis)*(component(e.half,axis)*(positive?1.f:-1.f));
  base.y=e.half.y;
  V reach=directionOf(4-axis)*component(e.half,4-axis);
  V a=e.center+rotate(e.frame,base-reach),b=e.center+rotate(e.frame,base+reach);
  float nearA=dot(a-camera.p,camera.d),nearB=dot(b-camera.p,camera.d);
  if(maxv(nearA,nearB)<.06f)continue;
  if(nearA<.06f)a+=(b-a)*((.06f-nearA)/(nearB-nearA));
  else if(nearB<.06f)b+=(a-b)*((.06f-nearB)/(nearA-nearB));
  Point u=camera.project(a,W,Ht),v=camera.project(b,W,Ht);
  float dx=v.x-u.x,dy=v.y-u.y,lo=0,hi=1;
  auto clip=[&](float start,float step,float left,float right){
   if(ab(step)<.00001f)return start>=left&&start<=right;
   float t=(left-start)/step,r=(right-start)/step;
   lo=maxv(lo,minv(t,r));hi=minv(hi,maxv(t,r));return lo<hi;
  };
  if(!clip(u.x,dx,250,W-317)||!clip(u.y,dy,170,Ht-122))continue;
  Point p={u.x+lo*dx,u.y+lo*dy},q={u.x+hi*dx,u.y+hi*dy};
  line(p.x,p.y,q.x,q.y,6,0xc310232a);line(p.x,p.y,q.x,q.y,3,green);
  auto marker=[&](Point r){circle(r.x,r.y,6,ink);circle(r.x,r.y,3.8f,green);};
  if(lo==0)marker(p);
  if(hi==1)marker(q);
  float x=(p.x+q.x)*.5f,y=(p.y+q.y)*.5f;
  float mm=component(e.correction,axis)*unit*1000;
  char text[56];formatText(text,"%s   %+.1f мм",axis==1?"X":"Z",ab(mm)<.05f?0.:double(mm));
  float w=width(text,14)+22;
  if(x-w*.5f>247&&x+w*.5f<W-315&&y>178&&y<Ht-136&&
     (dx*dx+dy*dy)*(hi-lo)*(hi-lo)>w*w*1.25f){
   box(x-w*.5f,y-14,w,28,ink);label(x,y,text,14,green,1);
  }
 }
}

// The solid hardware is drawn separately, even with panels hidden.
// These locators reveal buried anchors. Data adds loads and break sites.
inline void Application::connectionOverlay(bool replay){
 if(replay&&(!meter.info||meter.loads||meter.ruler||heat.active))return;
 const u32 good=0x65efce,bad=0xff785c;
 int broken=0,fractures=0;
 struct Caption {float x,y,w;};
 Caption shown[8];int labels=0;
 int manual=replay&&segmented?sim.mesh.firstJoint:scene.jointCount;
 if(!replay&&map.showEdges())edgeGuides(cam,map.edgeSnap,scene.dims.unit());
 else if(!replay&&map.aligned&&!map.blocked&&!map.overflow&&map.amount){
  if(map.flushRow){
   Point a=cam.project(map.seamA,W,Ht),b=cam.project(map.seamB,W,Ht);
   if(minv(a.x,b.x)>248&&maxv(a.x,b.x)<W-315&&minv(a.y,b.y)>164&&maxv(a.y,b.y)<Ht-117){
    line(a.x,a.y,b.x,b.y,5,0xb4192026);line(a.x,a.y,b.x,b.y,2.4f,good);
    circle(a.x,a.y,4,good);circle(b.x,b.y,4,good);
   }
  }
  Point p=cam.project(map.snapMark,W,Ht);
  if(p.x>248&&p.x<W-315&&p.y>164&&p.y<Ht-117){
   circle(p.x,p.y,7,0x152531);circle(p.x,p.y,4,good);
  }
 }
 if(!scene.jointCount||(!replay&&map.tool!=SELECT))return;
 for(int k=0;k<scene.jointCount;k++){
  auto c=scene.joints[k];
  double when=replay?sim.connections.brokenAt[k]:-1;
  bool failed=when>=0&&when<=t;
  bool internal=k>=manual;
  if(internal&&!failed)continue;
  if(internal)fractures++;else if(failed)broken++;
  // Reserve UI space for the inspector. This budget does not affect
  // the depth-tested fittings or the counts in the diagnostics.
  if(nv>int(sizeof(triangles)/sizeof(*triangles))-32000)continue;
  if(!replay&&((map.slice&&(gridCell(scene.home[c.a],scene.phase).y>map.level||
                            gridCell(scene.home[c.b],scene.phase).y>map.level))||
      (map.selection.active&&!map.selected(scene,c.a)&&!map.selected(scene,c.b))))continue;
  if(!replay&&fastener.open&&k==fastener.index)continue;
  FastenerPose site;
  if(!site.get(scene,poses,k,replay?&sim.connections:nullptr))continue;
  for(int j=0;j<=int(failed||tetherJoint(c.kind));j++){
   Point p=cam.project(j?site.b:site.a,W,Ht);
   if(p.x<(replay?16:248)||p.x>W-315||p.y<(replay?125:164)||p.y>Ht-(replay?195:123))continue;
   bool layer=surfaceJoint(c.kind);
   if(layer)layerMark(p,failed?bad:good);
   else circle(p.x,p.y,8,0x111921);
   if(failed&&!layer){
    line(p.x-3,p.y-3,p.x+3,p.y+3,2,bad);
    line(p.x+3,p.y-3,p.x-3,p.y+3,2,bad);
   }else if(!layer){
    circle(p.x,p.y,5,good);circle(p.x,p.y,2,0x172b33);
   }
   bool showLabel=replay?(!j&&(c.kind||(scene.form[c.a]&&scene.form[c.b]))):
                          map.selected(scene,c.a)&&map.selected(scene,c.b);
   if(showLabel&&labels<8){
    char labelKN[128];formatText(labelKN,"%s    %.5g кН",fastenerName(c.kind),double(c.limit));
    if(internal)formatText(labelKN,"Излом  №%d    /    %.3f с",sim.mesh.source[c.a]+1,when);
    else if(failed)formatText(labelKN,"%s    %.3f с    %.4g / %.4g кН",fastenerName(c.kind),when,double(sim.connections.demand[k]),double(c.limit));
    else if(replay&&c.kind==HINGE){
     double stop=sim.connections.wear[k].stopAt;
     if(stop>=0&&stop<=t)formatText(labelKN,"Срыв упора  %.3f с",stop);
    }
    float size=width(labelKN,13)+18;
    float captionY=layer&&p.y<Ht-(replay?234:162)?p.y+30:p.y-26;
    bool free=true;
    for(int q=0;q<labels;q++)if(ab(shown[q].x-p.x)<(size+shown[q].w)*.5f+4&&ab(shown[q].y-captionY)<29)free=false;
    if(!free||labels==8)continue;
    shown[labels++]={p.x,captionY,size};
    box(p.x-size*.5f,captionY-12,size,25,0xf315202b);
    label(p.x,captionY,labelKN,13,failed?bad:good,1);
   }
  }
 }
 if(replay&&meter.info&&!showMass&&!heat.active){
  char msg[100];
  if(selected>=0)wearInspector(manual);
  if(segmented&&!manual)formatText(msg,"Изломы внутри деталей    %d",fractures);
  else if(segmented)formatText(msg,"Стыки    %d / %d       Изломы    %d",manual-broken,manual,fractures);
  else formatText(msg,"Целые стыки    %d       Разрывы    %d",manual-broken,broken);
  float size=width(msg,14)+32;
  box(18,122,size,34,panel);
  label(34,139,msg,14,(broken||fractures)?bad:good);
 }
}
