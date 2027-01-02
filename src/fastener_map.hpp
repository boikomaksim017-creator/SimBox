// Application / playback. Mark material anchors instead of averaging the
// strength of unrelated connectors on a whole part.
bool fastenerMap()const{return heat.active&&heat.metric==HeatMap::FASTENERS;}
bool hasSeats()const{return sim.opt.wear.progressive()&&(sim.opt.wear.flags&WearSettings::BASE);}
bool linkLost(int k)const{
 double when=sim.connections.brokenAt[k];
 return when>=0&&when<=(heat.peaks?sim.recordedTime():t);
}
FastenerTrack::Sample linkSample(int k,const FastenerTrack::Sample* row)const{
 // A rupture can fall between recording frames. The solver freezes
 // those readings at failure, so the exact transition remains inspectable.
 if(heat.peaks||linkLost(k))return FastenerTrack::sample(scene,sim.connections,k,heat.peaks);
 return row[k];
}
float linkValue(FastenerTrack::Sample v)const{
 return heat.channel==0?v.load:heat.channel==1?v.seat:v.damage;
}
static u32 linkColor(float ratio){
 return ratio>=1?0xff544b:ratio>=.8f?0xff963d:ratio>=.5f?0xffd453:0x50e1ac;
}
bool markVisible(Point p)const{
 return p.x>14&&p.x<W-14&&p.y>125&&p.y<Ht-197&&
        !(p.x<298&&p.y<585)&&!(p.x>W-322&&p.y<(selected<0?270:510));
}
// One pass for picking, another for drawing. The focused marker goes
// last so that a layer and a bolt can be inspected at the same site.
void linkMarkers(const FastenerTrack::Sample* row){
 auto& h=heat;int count=sim.fasteners.count;
 float best=15*15;int hit=-1;
 for(int pos=0;pos<=count;pos++){
  int k=pos==count?h.focus:pos;
  if(k<0||k>=count||(pos<count&&k==h.focus))continue;
  if(row&&k!=h.focus&&nv>int(sizeof(triangles)/sizeof(*triangles))-28000)continue;
  FastenerPose site;
  if(!site.get(scene,poses,k,&sim.connections))continue;
  bool lost=linkLost(k),active=h.focus==k;
  bool tether=tetherJoint(scene.joints[k].kind);
  Point a=cam.project(site.a,W,Ht),b=cam.project(site.b,W,Ht);
  float value=row?linkValue(linkSample(k,row)):0;
  u32 tint=lost?0xff6457:linkColor(value);
  bool caption=false;
  for(int j=0;j<=int(tether||lost);j++){
   Point p=j?b:a;
   if(!markVisible(p))continue;
   if(!row){
    float dx=input.x-p.x,dy=input.y-p.y,d=dx*dx+dy*dy;
    if(d<=best){hit=k;best=d;}
    continue;
   }
   if(active){
    circle(p.x,p.y,13,white);
    if(!caption){
     char msg[72];
     if(lost)formatText(msg,"№ %d    Разрыв",k+1);
     else formatText(msg,"№ %d    %.3g %%",k+1,double(100*value));
     float w=width(msg,13)+20,x=clamp(p.x-w*.5f,295.f,W-318-w);
     float y=p.y<165?p.y+18:p.y-44;
     box(x,y,w,26,0xfa121a22,5);label(x+w*.5f,y+13,msg,13,tint,1);
     caption=true;
    }
   }
   circle(p.x,p.y,active?11:8,0x101820);
   if(lost){
    line(p.x-4,p.y-4,p.x+4,p.y+4,3,tint);
    line(p.x-4,p.y+4,p.x+4,p.y-4,3,tint);
   }else circle(p.x,p.y,active?8:5,tint);
  }
 }
 if(hit>=0){h.focus=hit;input.click=false;selected=selectedShot=-1;}
}
void linkInput(){
 auto& h=heat;int n=sim.fasteners.count;
 if(!n)return;
 if(clicked(28,169,248,29))h.peaks=input.x>=152;
 for(int i=0;i<3;i++)if(clicked(28+i*84,204,80,28)){
  if((i==1&&!hasSeats())||(i==2&&!sim.opt.wear.progressive()))notify("Этот расчёт отключён в настройках физики");
  else h.channel=i;
 }
 if(clicked(28,296,34,30))h.focus=(maxv(h.focus,0)+n-1)%n;
 if(clicked(242,296,34,30))h.focus=(h.focus+1)%n;
 if(clicked(28,532,248,31))h.focus=-1;
}
void linkPanel(){
 auto& h=heat;auto& r=sim.connections;
 int n=sim.fasteners.count;
 int frame=int(replayFrame(t,options.rate,sim.cache.frames));
 auto row=sim.fasteners.at(frame);
 if(!row){label(152,195,"Нет показаний крепежа",14,muted,1);return;}
 int worst=0,broken=0;float highest=-1;
 for(int k=0;k<n;k++){
  bool dead=linkLost(k);broken+=dead;
  float v=linkValue(linkSample(k,row));
  if(v>highest){highest=v;worst=k;}
 }
 if(h.focus<0||h.focus>=n)h.focus=worst;
 int k=h.focus;auto c=scene.joints[k];bool dead=linkLost(k);
 auto sample=linkSample(k,row);
 char msg[120];
 btn(28,169,122,29,"Этот кадр",!h.peaks,13);
 btn(154,169,122,29,"Пики записи",h.peaks,13);
 const char* names[]={"Крепёж","Вырыв","Износ"};
 for(int i=0;i<3;i++){
  float x=28+i*84;
  if((i==1&&!hasSeats())||(i==2&&!sim.opt.wear.progressive()))label(x+40,218,names[i],13,inactive,1);
  else btn(x,204,80,28,names[i],h.channel==i,13);
 }
 for(int i=0;i<4;i++){
  float thresholds[]={0,.5f,.8f,1};
  const char* labels[]={"<50%","50-80","80-100","100%+"};
  rect(29+i*62,242,59,5,linkColor(thresholds[i]));
  label(58+i*62,259,labels[i],12,muted,1);
 }
 formatText(msg,"Разрывы    %d из %d",broken,n);
 label(30,282,msg,13,broken?0xff8979:muted);
 label(274,282,"×  Разрыв",12,0xff8979,2);
 btn(28,296,34,30,"<");btn(242,296,34,30,">");
 formatText(msg,"%s    № %d",fastenerName(c.kind),k+1);
 label(152,311,msg,minv(15.f,15.f*169/maxv(1.f,width(msg,15))),white,1);
 auto id=[&](int i){return (segmented?sim.mesh.source[i]:i)+1;};
 formatText(msg,"Детали № %d и № %d",id(c.a),id(c.b));label(152,342,msg,13,muted,1);
 if(dead){
  const char* reasons[]={"Разрыв","Перегрузка","Вырыв из основания","Усталость","Ползучесть"};
  formatText(msg,"%s    %.4g с",reasons[r.wear[k].cause],r.brokenAt[k]);
 }else formatText(msg,h.peaks?"Выдержал всю запись":"Крепление цело");
 label(152,366,msg,14,dead?0xff8979:0x62e1b5,1);
 label(30,390,h.peaks?"Пики и итоговый износ":dead?"В момент разрыва":"Нагрузка и предел",13,muted);
 auto gauge=[&](int i,const char* title,float ratio,float capacity,bool on){
  float y=412+i*43;
  label(30,y,title,13,h.channel==i?white:muted);
  if(!on){label(274,y,"Отключено",13,inactive,2);return;}
  if(i==2)formatText(msg,"%.4g %%",double(ratio*100));
  else formatText(msg,"%.4g / %.4g кН    %.3g %%",double(ratio*capacity),double(capacity),double(ratio*100));
  label(274,y,msg,minv(13.f,13.f*173/maxv(1.f,width(msg,13))),linkColor(ratio),2);
  box(30,y+12,244,6,0x384554,3);
  if(ratio>0)rect(30,y+12,244*minv(1.f,ratio),6,linkColor(ratio));
 };
 gauge(0,"Крепёж",sample.load,c.limit,true);
 gauge(1,"Вырыв",sample.seat,r.seatLaw[k].capacity,hasSeats());
 gauge(2,"Износ",sample.damage,1,sim.opt.wear.progressive());
 formatText(msg,"Максимум    № %d     %.3g %%",worst+1,double(highest*100));
 btn(28,532,248,31,msg,1,13);
 linkMarkers(row);
}
