// Part of LoadPath. Only the U inspector uses this extension. The dynamics
// solver computes its own weld reactions, so feeding them a second time
// into the compression-only preload would double-count the weight.
 Entry weldEdge[2*MAX_CONNECTIONS];
 int depth[MAX_N];

 // A joint can carry a suspended or eccentric load. Prefer the lever rule
 // when several joints bracket the resultant. Otherwise share the vertical
 // force equally and leave the restraining moment to the dynamic solver.
 void sendThroughJoints(int i,const Pose* poses){
  auto& r=item[i];
  double force=r.own+r.incoming;
  r.balanced=true;
  if(!force)return;
  int n=r.end-r.begin;
  if(n>pointLimit){overflow=true;return;}
  for(int j=0;j<n;j++){
   auto& e=links[r.begin+j];
   points[j]={e.x,e.z,1,r.begin+j,0};
  }
  bool lever=n>1&&distribute(n,(r.own*poses[i].p.x+r.mx)/force,(r.own*poses[i].p.z+r.mz)/force);
  for(int j=0;j<n;j++){
   auto& e=links[r.begin+j];
   e.force=force*(lever?points[j].fraction:1./n);
   if(e.force<=0)continue;
   r.supports++;r.sent+=e.force;
   auto& dst=item[e.below];
   dst.incoming+=e.force;dst.mx+=e.force*e.x;dst.mz+=e.force*e.z;
  }
 }

 void solveAttached(const Scene& s,const Pose* poses,float gravity,const double* brokenAt,double time,
                    const V* anchors=nullptr,int anchorCount=0){
  solve(s,poses,gravity);
  if(overflow||!unbalanced||!s.jointCount||s.jointCount>MAX_CONNECTIONS)return;
  auto intact=[&](int k){
   auto c=s.joints[k];
   return !tetherJoint(c.kind)&&c.a>=0&&c.a<s.n&&c.b>=0&&c.b<s.n&&(!brokenAt||brokenAt[k]<0||time<brokenAt[k]);
  };
  bool bridge=false;
  for(int k=0;k<s.jointCount&&!bridge;k++)if(intact(k)){
   auto c=s.joints[k];
   bridge=item[c.a].eligible&&item[c.b].eligible&&(!item[c.a].balanced||!item[c.b].balanced);
  }
  if(!bridge)return;

  // Re-index every bearing including those on suspended members. Initially
  // accept all eligible faces. A reachability pass filters unsupported ones.
  int n=s.n-excluded;
  count=used=unbalanced=0;ground=0;
  memset(head,255,sizeof(head));memset(seen,255,s.n*sizeof(int));
  for(int k=0;k<n;k++){
   int i=order[k];auto& r=item[i];
   double own=r.own;r={};r.own=own;r.eligible=r.connected=true;
  }
  contacts(n,true);if(overflow)return;
  // Reuse the spatial index as adjacency lists, from supporters to loads.
  static_assert(buckets>=2*MAX_N);
  memset(head,255,sizeof(head));
  int end=0;
  for(int k=0;k<n;k++){
   int i=order[k];auto& r=item[i];
   depth[i]=shapes[i].floor()?0:-1;
   if(depth[i]==0)seen[end++]=i;
   for(int t=r.begin;t<r.end;t++){
    int j=links[t].below;entries[t]={i,head[j]};head[j]=t;
   }
  }
  for(int k=0;k<s.jointCount;k++)if(intact(k)){
   auto c=s.joints[k];
   if(!item[c.a].eligible||!item[c.b].eligible)continue;
   int& a=head[MAX_N+c.a];int& b=head[MAX_N+c.b];
   weldEdge[2*k]={c.b,a};a=2*k;
   weldEdge[2*k+1]={c.a,b};b=2*k+1;
  }
  // Minimize the number of joints on a path to ground. Exhaust all
  // vertical paths at this depth before stepping through another joint.
  for(int begin=0;begin<end;){
   for(int p=begin;p<end;p++){
    int i=seen[p];
    for(int t=head[i];t>=0;t=entries[t].next){
     int j=entries[t].id;
     if(depth[j]<0){depth[j]=depth[i];seen[end++]=j;}
    }
   }
   int next=end;
   for(int p=begin;p<next;p++){
    int i=seen[p];
    for(int t=head[MAX_N+i];t>=0;t=weldEdge[t].next){
     int j=weldEdge[t].id;
     if(depth[j]<0){depth[j]=depth[i]+1;seen[end++]=j;}
    }
   }
   begin=next;
  }

  // Every retained link decreases (depth, bearing order) lexicographically.
  // Thus cycles of welded parts cannot circulate or duplicate a load.
  count=0;
  for(int k=0;k<n;k++){
   int i=order[k];auto& r=item[i];
   r.connected=depth[i]>=0;
   int start=count;
   if(r.connected)for(int t=r.begin;t<r.end;t++)
    if(depth[links[t].below]==depth[i])links[count++]=links[t];
   r.begin=start;r.end=count;
  }
  // Stable counting sort preserves the original bearing order
  // within a layer. Isolated islands go last and carry no reactions.
  memset(head,0,(n+1)*sizeof(int));
  auto layer=[&](int i){return depth[i]<0?n:depth[i];};
  for(int k=0;k<n;k++)head[layer(order[k])]++;
  int offset=0;
  for(int k=0;k<=n;k++){int amount=head[k];head[k]=offset;offset+=amount;}
  for(int k=0;k<n;k++)seen[head[layer(order[k])]++]=order[k];
  for(int k=n-1;k>=0;k--){
   int i=seen[k];
   auto& r=item[i];
   transfer(i,poses);
   if(overflow)return;
   // A narrow seat may touch a beam yet be unable to balance its load
   // in compression. Only if the original transfer failed, try welds
   // leading to a preceding layer or a lower body in the same layer.
   if(r.balanced||depth[i]<0)continue;
   int first=count;
   for(int t=head[MAX_N+i];t>=0;t=weldEdge[t].next){
    int j=weldEdge[t].id;
    if(depth[j]>depth[i])continue;
    if(depth[j]==depth[i]&&(rank[j]>=rank[i]||shapes[j].bottom==shapes[i].bottom))continue;
    JointSite site;int k=t/2;
    if(anchors&&k<anchorCount)site.point=anchors[k];
    else if(!jointSite(s,s.joints[k],site))continue;
    V p=poses[j].p+rotate(spin(poses[j].q,unturn(s.rotation(j))),site.point-s.center(j));
    if(count==limit){overflow=true;return;}
    links[count++]={j,p.x,p.z,0,0,p.y};
   }
   if(count>first){
    r.begin=first;r.end=count;r.jointSupport=true;
    sendThroughJoints(i,poses);
    if(overflow)return;
   }
  }
  for(int k=0;k<n;k++){
   auto& r=item[seen[k]];
   for(int j=r.begin;j<r.end;j++)
    if(links[j].force>0&&!item[links[j].below].balanced)r.balanced=false;
   if(!r.balanced)unbalanced++;
  }
 }
