#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/map_file.hpp"
#include <cassert>
static MapEditor m;
static Scene s,loaded;
static MapFile file;
static Options opt;
static bool draw(int tool,Cell a,Cell b){
 m.cancel();m.tool=tool;m.preview(s,a,b);return m.apply(s);
}
int main(){
 m.defaults();opt.defaults();
 for(int preset=0;preset<3;preset++){
  s.make(preset);s.demo();m.reset(s);assert(file.encode(s,opt));
  file.unpack(loaded,opt);
  for(int i=0;i<s.n;i++){
   assert(m.at(gridCell(s.home[i],s.phase))==i);
   assert(len(loaded.home[i]-s.home[i])<.00001f);
  }
 }
 s.make(3);m.reset(s);m.normal=1;m.height=3;
 assert(draw(FRAME,{-3,0,-3},{3,0,3}));assert(s.n==72);
 m.height=1;assert(draw(BOX,{-3,3,-3},{3,3,3}));assert(s.n==121);
 m.brush=palette[2].paint;
 assert(draw(LINE,{-2,4,0},{2,4,0}));assert(s.n==126);
 m.brush=palette[4].paint;m.brush.surface.bond=.22f;
 assert(draw(FILL,{},{0,4,0}));assert(m.amount==5);
 assert(s.surface[m.at({0,3,0})].kind==1);
 m.fullHeight=false;m.select({-2,4,0},{2,4,0});
 assert(!m.translate(s,{0,-1,0}));assert(m.at({0,4,0})>=0);
 assert(m.translate(s,{1,0,0})&&m.at({-2,4,0})<0&&m.at({3,4,0})>=0);
 assert(m.translate(s,{-1,0,0}));
 assert(m.copy(s)&&m.copied==5);
 m.select({-2,3,0},{2,4,0});m.brush=palette[3].paint;
 assert(m.editSelected(s,false,true));
 Paint glass=s.paint(m.at({0,4,0})),brick=s.paint(m.at({0,3,0}));
 assert(glass.surface.kind==4&&glass.kg==50&&brick.surface.kind==1&&brick.kg==36);
 assert(glass.surface.bond==3.8f&&brick.surface.bond==3.8f);
 assert(m.undo(s,false,opt));m.select({-2,4,0},{2,4,0});
m.turns=1;
 assert(draw(STAMP,{},{10,0,0}));assert(s.n==131);
 assert(s.surface[m.at({10,0,-2})].bond==.22f);
 assert(m.editSelected(s,true)&&s.n==126);
 assert(m.undo(s,false,opt)&&s.n==131);assert(m.undo(s,true,opt)&&s.n==126);
 m.mirrorX=true;m.radius=1;
 assert(draw(BRUSH,{7,0,7},{7,0,7}));assert(s.n==136);
 assert(!draw(BRUSH,{39,0,0},{39,0,0})&&m.overflow&&s.n==136);
 assert(draw(ERASE,{7,0,7},{7,0,7})&&s.n==126);
 assert(!m.undo(s,true,opt));
 opt.gravity=3.7f;opt.iterations=4;opt.nodes=true;opt.quality=2;opt.detail.depth=4;opt.detail.minCM=3.75f;opt.detail.grid=0;
 s.events[s.count++]={{2,2,2},{},12,2,.75f,0,0,0};
 file.quick(99);assert(!file.exists());assert(file.encode(s,opt)&&file.write());
 Options playback;playback.defaults();playback.threads=3;
 assert(file.read());file.unpack(loaded,playback);
 assert(loaded.n==s.n&&loaded.count==1&&loaded.events[0].delay==.75f);
 assert(playback.nodes&&playback.quality==2);
 assert(playback.detail.depth==4&&playback.detail.minCM==3.75f&&!playback.detail.grid);
 file.data.detail.limit=100001;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.read());
 file.data.quality=3;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.read());
 assert(playback.gravity==3.7f&&playback.iterations==4&&playback.threads==3);
 for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i)));
 assert(!file.verify(file.size()-1));
 file.data.blocks[0].cell.y=-1;file.data.checksum=file.checksum();
 assert(!file.verify(file.size()));
 assert(file.read());file.data.blocks[0].cell=file.data.blocks[1].cell;
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 assert(file.read());file.data.blocks[1].paint.kg=300;assert(!file.verify(file.size()));
 assert(file.read());file.data.blocks[1].paint.surface.kind=100;
 file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 // Exercise previous disk layouts including a shot and a C4.
 assert(file.read());s.events[s.count++]={{2,2,7},{0,0,-1},0,5,.25f,18,44,1,.84f};
 assert(file.encode(s,opt)&&file.write()&&file.read());file.unpack(loaded,playback);
 assert(loaded.events[1].diameter==.84f);
 file.data.events[1].diameter=0;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 opt.air={0,1,6,45,2.4f};
 assert(file.encode(s,opt)&&file.write()&&file.read());file.unpack(loaded,playback);
 assert(playback.air.vacuum&&!playback.air.fog&&playback.air.start==6&&playback.air.end==45&&playback.air.density==2.4f);
 file.data.air.end=5;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 opt.impact={1,4,9600,1};
 assert(file.encode(s,opt)&&file.write()&&file.read());file.unpack(loaded,playback);
 assert(playback.adaptive()&&playback.impact.byDensity&&playback.impact.target()==9600);
 file.data.impact.profile=5;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 file.data.impact={1,4,0,1};file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 // The v8 header ended immediately before the new millimetre field.
 assert(file.encode(s,opt));
 {
  auto* raw=(byte*)&file.data;u32 bytes=file.size()-4;
  for(u32 j=MapFile::header-4;j<bytes;j++)raw[j]=raw[j+4];
  file.data.version=8;file.data.checksum=2166136261u;
  for(u32 j=12;j<bytes;j++)file.data.checksum=(file.data.checksum^raw[j])*16777619u;
  FILE* out=fopen("SimBox-Map-99.sbx","wb");assert(out&&fwrite(raw,1,bytes,out)==bytes);assert(!fclose(out));
  assert(file.read());file.unpack(loaded,playback);
  assert(!playback.local()&&playback.adaptive()&&playback.spatialMM==40&&loaded.n==s.n);
  for(int j=0;j<s.n;j++)assert(samePaint(loaded.paint(j),s.paint(j)));
 }
 Options detailed=opt;detailed.spatialMM=27;detailed.impact.enabled=2;
 assert(file.encode(s,detailed)&&file.data.version==9&&file.write()&&file.read());
 file.unpack(loaded,playback);
 assert(playback.local()&&playback.spatialMM==27&&playback.impact.customHz==9600);
 file.data.spatialMM=0;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 file.data.spatialMM=40;file.data.impact.enabled=3;file.data.checksum=file.checksum();assert(!file.verify(file.size()));
 for(int version=1;version<=7;version++){
  assert(file.encode(s,opt));
  u32 at=version==1?68:version==2?76:version>=5?128:120,stride=version<4?48:version==4?52:56,record=version>=5?40:36;
  auto* raw=(byte*)&file.data;u32 start=at+stride*MAX_SHOTS+(version==7?36:version==6?20:0),bytes=start+record*s.n;
  for(int k=0;k<MAX_SHOTS;k++)for(int j=0;j<int(stride);j++)raw[at+stride*k+j]=raw[128+sizeof(Event)*k+j];
  if(version>=6)memcpy(raw+128+56*MAX_SHOTS,&opt.air,20);
  if(version==7)memcpy(raw+128+56*MAX_SHOTS+20,&opt.impact,16);
  for(int i=0;i<s.n;i++)for(int j=0;j<int(record);j++)raw[start+record*i+j]=raw[MapFile::header+sizeof(MapFile::Record)*i+j];
  file.data.version=version;file.data.checksum=2166136261u;
  for(u32 i=12;i<bytes;i++)file.data.checksum=(file.data.checksum^raw[i])*16777619u;
  FILE* out=fopen("SimBox-Map-99.sbx","wb");assert(out&&fwrite(raw,1,bytes,out)==bytes);assert(!fclose(out));
  assert(file.read());file.unpack(loaded,playback);
  assert(playback.adaptive()==(version==7)&&playback.impact.byDensity==(version==7));
  assert(playback.air==(version>=6?opt.air:Atmosphere::standard()));
  assert(playback.nodes==(version>1)&&playback.quality==(version==1?1:2)&&playback.gravity==3.7f);
  assert(playback.detail.depth==(version>=3?4:0)&&loaded.n==s.n&&loaded.events[0].delay==.75f);
  assert(loaded.events[1].diameter==(version>=4?.84f:defaultDiameter)&&loaded.events[1].speed==44);
  for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i)));
 }
 remove("SimBox-Map-99.sbx");
 s.make(3);m.reset(s);m.mirrorX=false;m.radius=0;m.height=2;
 assert(draw(BOX,{-32,0,-32},{31,0,31}));assert(s.n==defaultBlocks);
 assert(!draw(BRUSH,{0,8,0},{0,8,0}));assert(s.n==defaultBlocks&&m.overflow);
 s.limits.blocks=MAX_N;m.height=6;
 assert(draw(BOX,{-32,2,-32},{31,2,31}));assert(s.n==MAX_N);
 assert(!draw(BRUSH,{0,8,0},{0,8,0})&&m.overflow&&s.n==MAX_N);
 assert(file.encode(s,opt));file.unpack(loaded,playback);assert(loaded.n==MAX_N&&loaded.limits.blocks==MAX_N);
 s.make(3);m.reset(s);m.normal=1;m.height=1;m.brush=palette[1].paint;
 assert(draw(FRAME,{-3,0,-3},{3,0,3}));assert(s.n==24);
 m.fillMode=EMPTY_FILL;m.brush=palette[2].paint;
 assert(draw(FILL,{},{0,0,0})&&s.n==49&&m.amount==25);
 assert(m.undo(s,false,opt)&&s.n==24);
 assert(draw(ERASE,{0,0,3},{0,0,3}));
 assert(!draw(FILL,{},{})&&m.openContour&&s.n==23);
 s.make(3);m.reset(s);m.height=2;
 assert(draw(BOX,{0,0,0},{2,0,2}));m.brush=palette[4].paint;
 s.surface[m.at({0,1,0})].bond=3;
 m.fillMode=FACE_FILL;m.strict=true;
 assert(draw(FILL,{},{1,1,1})&&m.amount==8);
 assert(m.undo(s,false,opt));m.strict=false;
 assert(draw(FILL,{},{1,1,1})&&m.amount==9);
 assert(!draw(FILL,{},{1,1,1}));
 assert(m.undo(s,false,opt));m.fillMode=VOLUME_FILL;
 assert(draw(FILL,{},{1,1,1})&&m.amount==18);
 assert(m.undo(s,false,opt));m.slice=true;
 assert(draw(FILL,{},{1,0,1})&&m.amount==9);
 opt.defaults();s.make(3);s.limits={3,5000,450,4};
 s.recipes.count=1;s.recipes.items[0]={"Керамика",palette[1].paint.surface,2160,0xbada55};
 for(int f=0;f<3;f++){
  s.add(float(f),0,0);s.set(f,{s.recipes.get(1).surface,0,f,1});s.fromDensity(f);
  assert(ab(s.density(f)-2160)<.01f);
 }
 s.add(3,0,0);assert(s.n==3);
 s.events[0]={{0,2,7},{0,0,-1},0,0,0,18,400,1,3.8f};
 s.recipes.bind(s.events[0],1);s.count=1;
 assert(file.encode(s,opt));file.unpack(loaded,opt);
 assert(loaded.limits.blocks==3&&loaded.limits.speed==450&&loaded.limits.diameter==4);
 assert(loaded.recipes.count==1&&loaded.recipes.get(1).color==0xbada55);
 assert(loaded.events[0].ball.recipe==1&&ab(loaded.events[0].density()-2160)<.01f);
 for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i)));
 // Adjacent materials can both use the brick fracture law.
 m.reset(s);m.normal=1;m.slice=false;m.fillMode=VOLUME_FILL;m.strict=false;
 s.recipe[2]=0;m.brush=palette[3].paint;m.tool=FILL;
 m.preview(s,{},{0,0,0});assert(m.amount==2);s.recipe[2]=1;
 s.events[0].ball.recipe=2;assert(!file.encode(s,opt));
 s.events[0].ball.recipe=1;s.recipe[1]=2;assert(!file.encode(s,opt));
 s.recipe[1]=1;s.limits.blocks=2;assert(!file.encode(s,opt));
 s.limits.blocks=3;s.recipes.items[0].rho=0;assert(!file.encode(s,opt));
 opt.defaults();s.make(3);m.reset(s);m.normal=2;m.faceSide=1;m.onSurface=true;m.orientation=0;
 for(int x=0;x<3;x++)for(int z=-1;z<=0;z++)for(int y=0;y<4;y++)m.put(s,{x,y,z},palette[0].paint);
 m.chooseObject(4);m.depth=2;m.preview(s,{},{0,0,0});assert(m.apply(s)&&s.n==8);
 assert(m.undo(s,false,opt)&&s.n==24);
 m.chooseObject(1);m.depth=2;m.preview(s,{},{0,1,0});assert(m.apply(s)&&s.n==18);
 for(int x=0;x<3;x++)for(int y=1;y<=2;y++){
  int i=m.at({x,y,0});assert(i>=0&&(s.part[i]&15)==WINDOW_PANE&&m.at({x,y,-1})<0);
  assert(ab(s.density(i)-2500)<.1f&&s.kg[i]<60);
 }
 assert(file.encode(s,opt)&&file.data.version==10);file.unpack(loaded,opt);
 for(int i=0;i<s.n;i++)assert(samePaint(loaded.paint(i),s.paint(i)));
 m.chooseObject(3);m.orientation=1;m.preview(s,{},{4,0,0});assert(m.apply(s));
 assert((s.part[m.at({4,3,1})]&15)==DOOR_LEAF);
 m.chooseObject(2);m.preview(s,{},{0,63,0});assert(m.overflow&&!m.apply(s));
 for(int i=5;i<=9;i++){m.chooseObject(i);m.preview(s,{},{i,0,0});assert(m.apply(s));}
 puts("Windows, door, rotated grid, openings, furniture, undo and SBX10 PASS");
 printf("Fill modes: identical 8, plane 9, volume 18, closed 25, leak rejected\n");
 printf("Map editor: brush, box, fill, stamp, undo, .sbx round trip, invalid data, %d block limit PASS\n",MAX_N);
}
