// Part of MapEditor. Use real surfaces for attachment and movement.
 int alignMode;
 float limitKN,fineMM;
 bool aligned;
 V snapMark;
 // axis = 0,1,2. A picked profile may have recessed surfaces, so its
 // actual ray intersection takes precedence over its outer dimensions.
 bool snapToFace(const Scene& s,int hit,int axis,int side,V cursor,Cell& target,Paint& ink){
  Paint base=s.paint(hit);
  if((base.form!=CUBOID&&base.form!=BLOCK)||ink.form!=CUBOID)return false;
  base.part=0; // placing on an object's physical collider creates no weld
  V desired=facePosition(s,hit,axis,side,cursor,ink,true);
  if(!freePosition(s,desired,ink,target))return false;
  return faceCentroid(s.home[hit],base,position(target,s.phase),ink,snapMark);
 }
 bool canShift(const Scene& s,V delta){
  if(!selection.active)return false;
  gatherObstacles(s,true);
  for(int i=0;i<s.n;i++)if(selected(s,i)){
   Paint ink=s.paint(i);ink.shift+=delta;
   if(!fitsMap(s,s.home[i],ink))return false;
   for(int k=0;k<obstacles;k++){
    int j=indices[k];
    if(solidsOverlap(s.home[i],ink,s.home[j],s.paint(j))){obstruction=j;return false;}
   }
  }
  return true;
 }
 bool fineMove(Scene& s,V delta){
  if(dot(delta,delta)<1.e-12f||!canShift(s,delta))return false;
  markSelection(s);
  for(int i=0;i<s.n;i++)if(selected(s,i))s.shift[i]+=delta;
  reindex(s);pruneJoints(s);s.preset=3;dirty=true;return true;
 }
 // Repair a gap in an older map. Move the upper part for a vertical gap,
 // or the later placed part for a horizontal gap.
 bool closeGap(Scene& s){
  int i=-1,j=-1;
  for(int k=0;k<s.n;k++)if(selected(s,k)){
   if(j>=0)return false;
   if(i<0)i=k;else j=k;
  }
  if(j<0)return false;
  if((s.turned(i)||s.turned(j))&&(s.form[i]==CUBOID||s.form[i]==BLOCK)&&
     (s.form[j]==CUBOID||s.form[j]==BLOCK))return closeOrientedGap(s,i,j);
  auto a=envelope(s.home[i],s.paint(i)),b=envelope(s.home[j],s.paint(j));
  V separation=b.center-a.center,extent=b.half+a.half,delta={};
  for(int axis=1;axis<=3;axis++){
   float d=component(separation,axis),gap=ab(d)-component(extent,axis);
   if(gap>pitch+.00001f)return false;
   if(gap>.00001f)delta+=directionOf(axis)*(d<0?gap:-gap);
  }
  if(dot(delta,delta)==0)return false;
  int moving=j;
  if(delta.y>0||(!delta.y&&s.form[j]!=CUBOID&&s.form[i]==CUBOID)){moving=i;delta=delta*(-1);}
  int other=moving==i?j:i;
  Paint ink=s.paint(moving);ink.shift+=delta;
  if(!fitsMap(s,s.home[moving],ink))return false;
  Paint ref=s.paint(other),body=ink;
  if(ref.form!=CUBOID&&ref.form!=BLOCK)return false;
  ref.part=body.part=0;
  if(body.form!=CUBOID){body.form=CUBOID;body.span=V{1,1,1}*blockSide;}
  V point;
  if(!faceCentroid(s.home[moving],body,s.home[other],ref,point))return false;
  for(int k=0;k<s.n;k++)if(k!=moving&&solidsOverlap(s.home[moving],ink,s.home[k],s.paint(k)))return false;
  markSelection(s);s.shift[moving]=ink.shift;reindex(s);pruneJoints(s);s.preset=3;dirty=true;return true;
 }
 SolidSweep sweep;
 int firstJoint[MAX_N],nextJoint[MAX_CONNECTIONS];
 Connection draftJoints[MAX_CONNECTIONS];
 static bool linksPair(Connection c,int a,int b){
  return (a==c.a&&b==c.b)||(a==c.b&&b==c.a);
 }
 static bool tetherOccupied(const Scene& s,Connection c,int except=-1){
  auto key=tetherSiteKey(s,c);
  for(int k=0;k<s.jointCount;k++){
   auto other=s.joints[k];
   if(k!=except&&tetherJoint(other.kind)&&linksPair(other,c.a,c.b)&&
      tetherSiteKey(s,other)==key)return true;
  }
  return false;
 }
 // Change one connector. The bulk controls below can still update all
 // limits without changing the types, locations or axes.
 const char* editFastener(Scene& s,Connection c,int index,bool remove=false){
  if(c.a<0||c.a>=s.n||c.b<0||c.b>=s.n||c.a==c.b||!selected(s,c.a)||!selected(s,c.b)||
     selectionCount(s)!=2)return "Выберите две детали с Shift";
  if(index< -1||index>=s.jointCount||(index>=0&&!linksPair(s.joints[index],c.a,c.b)))
   return "Выберите крепление заново";
  if(remove){
   if(index<0)return "Выберите крепление стрелками";
  }else{
   if(!c.validFastener()||!(c.limit>=.01f&&c.limit<=1.e8f))return "Проверьте параметры крепления";
   if(index<0&&s.jointCount>=MAX_CONNECTIONS)return "Превышен лимит соединений";
   JointSite site;
   if(!jointSite(s,c,site))return tetherJoint(c.kind)?
    "Укажите разные точки на двух блоках или деталях каркаса":"Выберите точку на общих гранях деталей";
   if(tetherJoint(c.kind)){
    // Auto suggests the facing sides only while placing the connector.
    // Store local face IDs so moving either end cannot move the anchors.
    Paint a=s.paint(c.a),b=s.paint(c.b);
    V d=b.stock(s.home[c.b])-a.stock(s.home[c.a]);
    c.u=tetherFace(a,d,c.u);c.v=tetherFace(b,d*(-1),c.v);
    if(tetherOccupied(s,c,index))return "Эти две точки уже соединены. Переместите точку А или Б";
   }
   for(int k=0;k<s.jointCount;k++){
    auto other=s.joints[k];
    if(k==index||!linksPair(other,c.a,c.b))continue;
    if(c.kind==WELD||other.kind==WELD)
     return "Обычный стык нельзя сочетать с другим крепежом";
    if(surfaceJoint(c.kind)&&surfaceJoint(other.kind))
     return "На грани уже есть сплошной слой. Выберите его стрелками";
    if(pointJoint(c.kind)&&pointJoint(other.kind)&&c.u==other.u&&c.v==other.v)
     return "Точка занята. Измените U или V";
   }
   if(index>=0){
    auto prev=s.joints[index];
    if(prev.a==c.a&&prev.kind==c.kind&&prev.u==c.u&&prev.v==c.v&&prev.axis==c.axis&&prev.limit==c.limit&&prev.stop==c.stop&&
       prev.pointA==c.pointA&&prev.pointB==c.pointB)
     return "Параметры уже совпадают";
   }
  }
  markSelection(s);
  if(remove){
   --s.jointCount;
   for(int k=index;k<s.jointCount;k++)s.joints[k]=s.joints[k+1];
  }else s.joints[index<0?s.jointCount++:index]=c;
  s.preset=3;dirty=true;return nullptr;
 }
 // Work on a draft: exceeding the connection budget must not leave a
 // partially welded assembly, or take an undo slot.
 int connectSelected(Scene& s,bool detach=false){
  if(!selection.active||(!detach&&!(limitKN>=.01f&&limitKN<=1.e8f)))return 0;
  int n=0,affected=0;bool changed=false;
  for(int i=0;i<s.n;i++)firstJoint[i]=-1;
  for(int k=0;k<s.jointCount;k++){
   auto c=s.joints[k];
   if(selected(s,c.a)&&selected(s,c.b)){
    affected++;
    if(detach){changed=true;continue;}
    if(c.limit!=limitKN){c.limit=limitKN;changed=true;}
   }
   int i=minv(c.a,c.b);
   nextJoint[n]=firstJoint[i];firstJoint[i]=n;
   draftJoints[n++]=c;
  }
  if(!detach&&!sweep.pairs(s,[&](int a,int b){
   if(!selected(s,a)||!selected(s,b))return true;
   V point;
   if(!jointContact(s,a,b,point))return true;
   for(int k=firstJoint[a];k!=-1;k=nextJoint[k]){
    auto c=draftJoints[k];if(maxv(c.a,c.b)==b)return true;
   }
   if(n==MAX_CONNECTIONS)return false;
   draftJoints[n++]={a,b,limitKN};changed=true;affected++;return true;
  }))return -1;
  if(changed){
   markSelection(s);
   s.jointCount=n;for(int k=0;k<n;k++)s.joints[k]=draftJoints[k];
   s.preset=3;dirty=true;
  }
  return affected;
 }
