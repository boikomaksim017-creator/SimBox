// Part of LoadPath. The high seat of a pitched beam may be above most
// of the beam, so sorting by bottom Y alone could send a reaction after
// its support had already been processed. Order by actual contacts.
bool hasIncline;
int rank[MAX_N];
void orderBearings(int n){
 memset(head,255,sizeof(head));
 int tail=0;
 for(int k=0;k<n;k++){
  int i=order[k];auto& r=item[i];
  depth[i]=r.end-r.begin;
  if(depth[i]==0)seen[tail++]=i;
  for(int t=r.begin;t<r.end;t++){
   int j=links[t].below;entries[t]={i,head[j]};head[j]=t;
  }
 }
 for(int p=0;p<tail;p++){
  for(int t=head[seen[p]];t>=0;t=entries[t].next){
   int j=entries[t].id;
   if(--depth[j]==0)seen[tail++]=j;
  }
 }
 // Keep a deterministic order inside mechanical loops. Only forward
 // reactions survive, so no weight can circulate or be counted twice.
 for(int k=0;k<n;k++)if(depth[order[k]])seen[tail++]=order[k];
 for(int k=0;k<n;k++){order[k]=seen[k];rank[seen[k]]=k;}
}
void contacts(int n,bool attached){
 if(!hasIncline){
  for(int k=0;k<n&&!overflow;k++){rank[order[k]]=k;index(order[k]);}
  return;
 }
 // Flat boxes need only their bearing plane. Slopes and open sections
 // can receive a load at several elevations, so index their full height.
 // If huge diagonal envelopes fill the fixed workspace, fall back to
 // broader height bins rather than dropping a candidate support.
 float scale=1.f/pitch;
 for(;;){
  for(int k=0;k<n&&!overflow;k++){
   int i=order[k];auto& a=shapes[i];
   if(!a.cap&&!a.inclined)continue;
   float lo=a.inclined||a.stock.count>1?a.bottom:a.top;
   bins(a.bounds,[&](int x,int z){
    for(int y=fl(lo*scale);y<=fl(a.top*scale);y++){
     if(used==limit){overflow=true;return;}
     int& h=head[key(x,y,z)];entries[used]={i,h};h=used++;
    }
   });
  }
  if(!overflow)break;
  if(!scale)return;
  scale=scale>.1f?scale*.25f:0;
  memset(head,255,sizeof(head));used=0;overflow=false;
 }
 for(int k=0;k<n;k++){
  int i=order[k];auto& a=shapes[i];auto& r=item[i];r.begin=count;
  float lo=a.bottom-.0011f-(a.gridCube?pitch-blockSide:0);
  float hi=(a.inclined||a.stock.count>1?a.top:a.bottom)+.0011f;
  if(!a.floor()||a.inclined)bins(a.bounds,[&](int x,int z){
   for(int y=fl(lo*scale);y<=fl(hi*scale);y++)for(int t=head[key(x,y,z)];t>=0;t=entries[t].next){
    int j=entries[t].id;
    if(j==i||seen[j]==i)continue;
    seen[j]=i;
    auto& b=shapes[j];
    if(a.inclined||b.inclined){
     if(a.bottom>b.top+.001f||b.bottom>a.top+.001f||
        a.bounds.x0>b.bounds.x1+.001f||b.bounds.x0>a.bounds.x1+.001f||
        a.bounds.z0>b.bounds.z1+.001f||b.bounds.z0>a.bounds.z1+.001f)continue;
     addContact(i,j);
    }else if(horizontalSeat(a,b))addContact(i,j);
   }
  });
  r.end=count;if(overflow)return;
 }
 if(!attached)orderBearings(n);
 for(int k=0;k<n;k++){
  int i=order[k];auto& r=item[i];int end=r.begin;
  r.connected=shapes[i].floor();
  for(int t=r.begin;t<r.end;t++){
   int j=links[t].below;
   if(rank[j]>=k||(!attached&&!item[j].connected))continue;
   links[end++]=links[t];r.connected=true;
  }
  r.end=end;
 }
}
