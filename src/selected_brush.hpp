// Part of MapEditor. Both kinds of bucket use the same physical contacts.
// Selection brushes restrict the search to the group, part brushes to
// rectangular stock, including the individual walls of a profile.
 int brushRoot(int i){
  while(indices[i]!=i){indices[i]=indices[indices[i]];i=indices[i];}
  return i;
 }
 int brushComponent(const Scene& s,int hit,bool partsOnly){
  auto matches=[&](int i){
   if(partsOnly?s.form[i]!=CUBOID:!selected(s,i))return false;
   if(!inSlice(s,i)||s.recipe[i]!=s.recipe[hit])return false;
   Surface a=s.surface[i],b=s.surface[hit];
   if(a.kind!=b.kind)return false;
   return !strict||(a.bond==b.bond&&a.hardness==b.hardness&&a.friction==b.friction&&
     a.restitution==b.restitution&&ab(s.density(i)-s.density(hit))<=.000001f*s.density(hit));
  };
  auto join=[&](int a,int b){
   a=brushRoot(a);b=brushRoot(b);
   if(a!=b)indices[maxv(a,b)]=minv(a,b);
  };
  bool physical=false;
  for(int i=0;i<s.n;i++){
   indices[i]=matches(i)?i:-1;
   if(indices[i]>=0&&(s.form[i]==CUBOID||s.shifted(i)))physical=true;
  }
  // Keep the lattice seam only if both cubes still share the original
  // spacing in their own frames, including after a rigid group turn.
  for(int i=0;i<s.n;i++)if(indices[i]>=0&&s.form[i]==BLOCK&&!s.diameter[i]){
   Cell c=gridCell(s.home[i],s.phase);
   for(int k=0;k<3;k++){
    int j=ownerAt({c.x+(k==0),c.y+(k==1),c.z+(k==2)});
    if(j<0||indices[j]<0||s.form[j]!=BLOCK||s.diameter[j])continue;
    V delta=(s.home[j]+s.shift[j])-(s.home[i]+s.shift[i]);
    V step=directionOf(k+1)*pitch;
    if(len(delta-rotate(s.rotation(i),step))<fitTolerance&&
       len(delta-rotate(s.rotation(j),step))<fitTolerance)join(i,j);
   }
  }
  if(physical)sweep.pairs(s,[&](int a,int b){
   if(indices[a]<0||indices[b]<0||brushRoot(a)==brushRoot(b))return true;
   // Compare actual faces, including the individual walls of a profile.
   // Coincident edges, points and empty space in a tube do not connect.
   Paint x=s.paint(a),y=s.paint(b);
   x.part=y.part=0;
   V contact;
   if(x.form==BLOCK&&y.form==BLOCK){
    // Two cubes can share a face without being eligible for a weld.
    ProfileBox u={s.home[a]+x.shift,s.halfSize(a)},v={s.home[b]+y.shift,s.halfSize(b)};
    if(orientedContact(u,{x.rotation(),BLOCK},v,{y.rotation(),BLOCK},contact)>0)join(a,b);
   }else if(faceCentroid(s.home[a],x,s.home[b],y,contact))join(a,b);
   return true;
  });
  return brushRoot(hit);
 }
 bool paintMaterial(Scene& s,int i,bool keepSelection){
  Paint ink=repaint(s,i,true);
  if(samePaint(ink,s.paint(i)))return false;
  if(!strokeChanged){
   if(keepSelection)markSelection(s);else history.mark(s);
  }
  s.set(i,ink);strokeChanged=dirty=true;s.preset=3;
  return true;
 }
 // A negative hit is reserved for the explicit group action. The pointer
 // path must dispatch a real object ID. Each stroke has one undo entry.
 bool brushSelection(Scene& s,int operation,int hit=-1){
  if(!selection.active||hit< -1||hit>=s.n)return false;
  if(hit>=0&&(!selected(s,hit)||!inSlice(s,hit)))return false;
  if(operation==ERASE){
   if(hit<0)return editSelected(s,true);
   if(!strokeChanged)markSelection(s);
   if(!explicitSet)for(int i=0;i<s.n;i++)picked[i]=selected(s,i);
   int ref=reference;
   erase(s,hit);
   selectMatching(s,[&](int i){return picked[i]!=0;});
   if(ref!=hit+1)reference=ref==s.n+1?hit+1:ref;
   strokeChanged=dirty=true;s.preset=3;return true;
  }
  if(operation!=COAT&&operation!=FILL)return false;
  int root=operation==FILL&&hit>=0?brushComponent(s,hit,false):-1;
  bool changed=false;
  bool single=operation==COAT&&hit>=0;
  for(int i=single?hit:0;i<(single?hit+1:s.n);i++){
   if(root>=0){if(indices[i]<0||brushRoot(i)!=root)continue;}
   else if(!selected(s,i))continue;
   changed|=paintMaterial(s,i,true);
  }
  return changed;
 }

 // Preview is keyed by body ID, not by occupied grid cells. A scene change
 // or cancelled gesture invalidates the seed. Always recheck on a click.
 int partSeed,partCount,partLevel,partSize;
 bool partStrict;
 byte partMask[MAX_N];
 bool partBrush()const{return construction&&tool>=COAT&&tool<=FILL;}
 bool partTarget(int i)const{
  return partCount&&(tool==FILL?partMask[i]!=0:partSeed==-i-1);
 }
 bool previewPart(const Scene& s,int hit,bool refresh=false){
  if(!partBrush()||hit<0||hit>=s.n||s.form[hit]!=CUBOID||!inSlice(s,hit)){
   partCount=partSeed=0;return false;
  }
  if(tool==FILL){
   int cut=slice?level:-1;
   if(refresh||partSeed!=hit+1||partStrict!=strict||partLevel!=cut){
    int root=brushComponent(s,hit,true);
    partSize=0;
    for(int i=0;i<s.n;i++){
     partMask[i]=indices[i]>=0&&brushRoot(i)==root;
     partSize+=partMask[i];
    }
    partStrict=strict;partLevel=cut;partSeed=hit+1;
   }
   partCount=partSize;
  }else{
   // Negative seeds distinguish a single body from a cached component.
   partCount=1;partSeed=-hit-1;
  }
  return true;
 }
 int brushPart(Scene& s,int hit){
  if(!previewPart(s,hit,true))return 0;
  int changed=0;
  if(tool==ERASE){
   history.mark(s);erase(s,hit);
   dirty=true;s.preset=3;changed=1;
  }else if(tool==COAT)changed=paintMaterial(s,hit,false);
  else for(int i=0;i<s.n;i++)if(partMask[i])changed+=paintMaterial(s,i,false);
  partCount=partSeed=0;
  return changed;
 }
 // Only paint repeats while dragging. The eraser must never delete
 // the object revealed by the preceding click in the same gesture.
 int stepPartBrush(Scene& s,int hit,bool click,bool hold){
  if(click){groupStroke=tool==COAT;strokeChanged=false;}
  int changed=0;
  if(click||(groupStroke&&hold))changed=brushPart(s,hit);
  else if(!hold)previewPart(s,hit);
  if(!hold)groupStroke=strokeChanged=false;
  return changed;
 }
