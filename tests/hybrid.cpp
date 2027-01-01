#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/simulation.hpp"
#include "../src/map_file.hpp"
#include <cassert>

static Scene s;
static Options o;
static Simulation sim;
static MapFile file;

static int part(int x,int y,int kind,V size,V center,int material){
 int i=s.n;s.add(x,y,0);
 Paint p=palette[material].paint;p.form=CUBOID;p.span=size;
 p.member.kind=kind;if(kind)p.member.align(kind==COLUMN?2:1);
 p.shift=center-solidCenter(s.home[i],p);
 s.set(i,p);s.fromDensity(i);
 return i;
}

static void console(int x,bool reinforced){
 float cx=x*pitch;
 int base=s.n;s.add(x,0,0);s.fromDensity(base);
 int post=part(x,1,COLUMN,{.56f,3,.56f},{cx,2.096f,0},0);
 int beam=part(x+1,5,BEAM,{2.4f,.4f,.4f},{cx+1.48f,3.396f,0},2);
 int load=part(x+3,8,PLAIN,{.5f,.5f,.5f},{cx+1.9f,5,0},1);
 s.name[base]={"Основание"};s.name[post]={"Стойка"};
 s.name[beam]=reinforced?ObjectName{"Клей и два болта"}:ObjectName{"Только клей"};
 s.name[load]={"Груз 225 кг"};
 s.joints[s.jointCount++]={base,post,2000};
 s.joints[s.jointCount++]={post,beam,90,GLUE,2,50,50};
 if(reinforced){
  s.joints[s.jointCount++]={post,beam,300,BOLT,2,50,15};
  s.joints[s.jointCount++]={post,beam,300,BOLT,2,50,85};
 }
}

static void bake(){
 assert(sim.begin(s,o));
 while(sim.busy)assert(sim.step());
}

int main(){
 s.make(3);o.defaults();o.duration=2;o.iterations=o.sub=4;
 console(-6,false);console(2,true);
 assert(file.encode(s,o)&&file.data.version==18);
 if(getenv("SIMBOX_PACKAGE_EXAMPLES")){
  const char* name="Hybrid.sbx";int i=0;
  do{file.path[i]=PathChar(name[i]);}while(name[i++]);
  assert(!file.exists()&&file.write()&&file.read());
 }
 file.unpack(s,o);
 assert(s.jointCount==6&&s.kg[3]==225&&s.kg[7]==225);
 sim.detect();bake();
 // Both beds hold the dead weight and tear at impact. Only the bolted
 // cantilever stays in place and supports its weight through playback.
 auto& c=sim.connections;
 assert(c.broken==2&&c.brokenAt[1]>.45&&c.brokenAt[1]<.6);
 assert(c.brokenAt[3]>.45&&c.brokenAt[3]<.6);
 assert(c.brokenAt[4]<0&&c.brokenAt[5]<0&&c.peak[4]>0&&c.peak[5]>0);
 assert(sim.now[2].p.y<1&&sim.now[3].p.y<1.5f);
 assert(sim.now[6].p.y>3.25f&&sim.now[7].p.y>3.5f);
 assert(sim.cache.massAt(.25,o.rate).failed==0&&sim.cache.massAt(1,o.rate).failed==2);
 printf("Hybrid: glue failed at %.4f and %.4f s, bolt peaks %.3f and %.3f kN\n",
        c.brokenAt[1],c.brokenAt[3],c.peak[4],c.peak[5]);
 // Repeat with just the two bolts removed. Both beams should now fall.
 s.jointCount-=2;bake();
 assert(c.broken==2&&c.brokenAt[1]>0&&c.brokenAt[3]>0);
 assert(sim.now[2].p.y<1&&sim.now[6].p.y<1);
 sim.stop();
 puts("Glue with and without two bolts on the same face PASS");
}
