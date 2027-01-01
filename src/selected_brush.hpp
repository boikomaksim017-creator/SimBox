// Part of MapEditor. Use the existing sweep scratch space to find the
// connected component once per bucket click, never on hover.
 int brushRoot(int i){
  while(indices[i]!=i){indices[i]=indices[indices[i]];i=indices[i];}
  return i;
 }
 int selectedComponent(const Scene& s,int hit){
  auto matches=[&](int i){
   if(!selected(s,i)||!inSlice(s,i)||s.recipe[i]!=s.recipe[hit])return false;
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
  // Lattice cubes have a small intentional seam. Keep that adjacency
  // when a whole row was moved by the same displacement.
  for(int i=0;i<s.n;i++)if(indices[i]>=0&&s.form[i]==BLOCK){
   Cell c=gridCell(s.home[i],s.phase);
   for(int k=0;k<3;k++){
    int j=ownerAt({c.x+(k==0),c.y+(k==1),c.z+(k==2)});
    if(j>=0&&indices[j]>=0&&s.form[j]==BLOCK&&len(s.shift[i]-s.shift[j])<fitTolerance)join(i,j);
   }
  }
  if(physical)sweep.pairs(s,[&](int a,int b){
   if(indices[a]<0||indices[b]<0||brushRoot(a)==brushRoot(b))return true;
   // Compare actual faces, including the individual walls of a profile.
   // Coincident edges, points and empty space in a tube do not connect.
   Paint x=s.paint(a),y=s.paint(b);
   x.part=y.part=0;
   if(x.form==BLOCK){x.form=CUBOID;x.span=V{1,1,1}*blockSide;}
   V contact;
   if(faceCentroid(s.home[a],x,s.home[b],y,contact))join(a,b);
   return true;
  });
  return brushRoot(hit);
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
  int root=operation==FILL&&hit>=0?selectedComponent(s,hit):-1;
  float rho=brush.kg/paintVolume(brush,s.dims.edge);
  bool changed=false;
  bool single=operation==COAT&&hit>=0;
  for(int i=single?hit:0;i<(single?hit+1:s.n);i++){
   if(root>=0){if(indices[i]<0||brushRoot(i)!=root)continue;}
   else if(!selected(s,i))continue;
   Paint ink=s.paint(i);
   ink.surface=brush.surface;ink.recipe=brush.recipe;
   ink.kg=clamp(rho*paintVolume(ink,s.dims.edge),.000001f,1.e9f);
   if(samePaint(ink,s.paint(i)))continue;
   if(!strokeChanged)markSelection(s);
   s.set(i,ink);strokeChanged=dirty=changed=true;s.preset=3;
  }
  return changed;
 }
