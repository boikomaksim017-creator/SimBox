#pragma once

// Keep the brace section independent of the beam length and normal brush.
// The first visit can inherit a custom section from the current beam.
static void beginBrace(MapEditor& m){
 m.toggleDock(m.BRACE_DOCK);
 if(m.braceWidthM<=0||m.braceHeightM<=0){
  m.braceWidthM=component(m.meters,m.brush.member.u);
  m.braceHeightM=component(m.meters,m.brush.member.v);
  if(ab(m.braceWidthM-.3f)<.00001f&&ab(m.braceHeightM-.6f)<.00001f)
   m.braceWidthM=m.braceHeightM=.16f;
 }
}

// Intersect the committed scene on every frame, including after a camera
// move. The first, raw hit is retained if an inferred face changes.
static void bracePointer(Application& app){
 auto& s=app.scene;auto& m=app.map;auto& d=m.dock;
 const bool cut=d.mode==m.CUT_DOCK,insert=d.mode==m.INSERT_DOCK;
 auto reject=[&](const char* reason){d.error=reason;m.blocked=true;};
 if(!m.braceTarget(s,d.hover)){reject("Выберите плоскую грань или землю");return;}
 if(!cut&&!d.source.valid()){
  if(input.click){
   d.source=d.hover;d.hover={};
   app.notice=app.fault=nullptr;
  }
  return;
 }
 Paint p=m.brush;float unit=s.dims.unit();
 p.member.align(1);p.span.y=m.braceHeightM/unit;p.span.z=m.braceWidthM/unit;
 auto plan=insert?m.insertPreview(s,d.source,d.hover):cut?m.cutPreview(s,d.beam,d.hover):m.bracePreview(s,d.source,d.hover,&p);
 if(plan.error){reject(plan.error);return;}
 if(!input.click){
  Scene& preview=m.history.temp;preview=s;
  if(auto error=m.applyBrace(preview,plan,true)){reject(error);return;}
  d.show=d.ready=true;
  d.firstPoint=plan.from.point;d.lastPoint=plan.to.point;
  for(int j=0;j<plan.bolts;j++){
   JointSite site;
   if(jointSite(preview,preview.joints[s.jointCount+j],site))
    (!cut&&preview.joints[s.jointCount+j].b==plan.from.id?d.firstPoint:d.lastPoint)=site.point;
  }
  return;
 }
 const bool first=!s.hasMembers();
 if(auto error=m.applyBrace(s,plan)){reject(error);return;}
 if(first&&s.hasMembers())app.options.flex=1;
 m.cancel();app.fault=nullptr;app.mapChanged();
 if(cut)app.notify(plan.bolts?"Торец подогнан. Болт установлен":"Торец подогнан");
 else{
  m.clearSelection();m.dock.mode=insert?m.INSERT_DOCK:m.BRACE_DOCK;
  if(insert)app.notify(plan.bolts?"Вставка закреплена":"Вставка установлена без крепежа");
  else app.notify(plan.bolts==2?"Подкос установлен. Два болта":"Подкос опирается на землю. Один болт");
 }
}

static void drawBrace(Application& app){
 auto& m=app.map;auto& d=m.dock;auto& cam=app.cam;
 auto marker=[&](V target,const char* name,u32 color){
  if(dot(target-cam.p,cam.d)<.06f)return;
  Point p=cam.project(target,W,Ht);
  if(p.x<259||p.x>W-327||p.y<174||p.y>Ht-134)return;
  circle(p.x,p.y,12,0x141d26);circle(p.x,p.y,9,color);
  if(name)label(p.x,p.y,name,13,0x131b24,1);
  else circle(p.x,p.y,4,0x141d26);
 };
 bool cut=d.mode==m.CUT_DOCK;
 if(!d.ready){
  if(d.source.valid())marker(d.source.point,"1",0x71edbb);
  if(d.hover.valid())marker(d.hover.point,cut?nullptr:d.source.valid()?"2":"1",d.error?0xff785c:orange);
  return;
 }
 const Scene& draft=m.history.temp;
 int id=cut?d.beam:draft.n-1;
 Paint ink=draft.paint(id);
 V stock=ink.stock(draft.home[id]);
 int axis=ink.member.axis();
 MitreHull hull=MitreHull::box(ink,{stock,ink.span*.5f});
 // Render the proposed bearing faces even when they are occluded by the
 // timber. The ordinary material pass renders the entire preview member.
 for(int high=0;high<=1;high++){
  if(cut&&((dot(d.lastPoint-stock,rotate(ink.rotation(),directionOf(axis)))>0)!=bool(high)))continue;
  Point q[4];bool visible=true;
  V face[4];hull.face(2*(axis-1)+high,face);
  for(int j=0;j<4;j++){
   V v=stock+face[j];
   q[j]=cam.project(v,W,Ht);
   if(dot(v-cam.p,cam.d)<.06f||q[j].x<250||q[j].x>W-317||q[j].y<166||q[j].y>Ht-122)visible=false;
  }
  if(!visible)continue;
  tri(q[0],q[1],q[2],0x5265efce);tri(q[0],q[2],q[3],0x5265efce);
  for(int j=0;j<4;j++){
   Point a=q[j],b=q[(j+1)%4];
   line(a.x,a.y,b.x,b.y,4,0xb0111c27);line(a.x,a.y,b.x,b.y,2,0x65efce);
  }
 }
 if(!cut)marker(d.firstPoint,"1",0x71edbb);
 marker(d.lastPoint,cut?nullptr:"2",0x71edbb);
}
