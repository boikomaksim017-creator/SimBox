#pragma once
// Five storeys, six window bays along the facade, a shared stairwell and
// walkable slab edges. Each address is emitted once, including glazing.
inline void Scene::apartments(){
 recipes.count=3;
 recipes.items[0]={"Фасад",palette[0].paint.surface,2400,0xe6d6bc};
 recipes.items[1]={"Панель",palette[0].paint.surface,2400,0xa05f45};
 recipes.items[2]={"Цоколь",palette[0].paint.surface,2400,0x535e6c};
 // Reinforced panels, balcony anchors and framed glazing carry the
 // full density-based self weight, including the cantilevered slabs.
 for(int i=0;i<recipes.count;i++)recipes.items[i].surface={0,6,3,.58f,.24f};
 for(int y=0;y<=29;y++)for(int x=-15;x<=15;x++)for(int z=-6;z<=9;z++){
  int ax=x<0?-x:x;
  bool front=z==6,back=z==-6,side=ax==15,core=ax<=2;
  bool balcony=ax>=8&&ax<=11;
  int level=y%5,kind=-1,skin=0;
  if(y>=26){
   if(y==26&&z<=6&&(front||back||side)){kind=0;skin=3;}
   if(ax<=2&&z>=-2&&z<=2&&(ax==2||z==-2||z==2||y==29)){kind=0;skin=y==29?3:1;}
   if(y<28&&z==-3&&(ax==9||ax==10))kind=3;
  }else if(z>6){
   if(balcony&&y>=5){
    if(level==0&&y<25)kind=0;
    if(level==1&&(z==9||ax==8||ax==11)){kind=0;skin=2;}
    if(level==2&&(z==9||ax==8||ax==11))kind=3;
   }
   if(ax<=2&&z<=8&&y==4){kind=0;skin=3;}
   if(ax<=1&&z<=8&&y==0)kind=6;
  }else if(!y){kind=6;}
  else if(front||back){
   kind=0;skin=level==0||y==1?3:core?2:1;
   if(core){
    if(front&&y<4&&ax<=1)kind=ax==0?3:2;
    else if(ax<=1&&(level==2||level==3)&&y>4)kind=4;
   }else if((ax==4||ax==5||ax==9||ax==10||ax==13||ax==14)&&
            (level==2||level==3||(front&&ax==9&&y>5&&level==1)))kind=4;
   if(kind!=0)skin=0;
  }else if(side){kind=0;skin=level==0?3:z<-2?2:1;}
  else if(level==0){
   if(!core||z< -2||z>2||y==25)kind=0;
  }else if(ax==3||ax==12){
   if(z!=0||level==4)kind=0;
  }else if(z==0&&ax>3&&ax!=7&&ax!=13)kind=1;
  else if(core){
   int along=(y/5)%2?-z:z;
   // Overlap successive treads by one cell so there is a face joint
   // even across the stairwell doors at z=0.
   if(along==level-2||along==level-3)kind=0;
  }
  if(kind<0)continue;
  add(float(x),float(y),float(z));
  set(n-1,palette[kind].paint);
  auto& mat=surface[n-1];
  if(skin)mat=recipes.get(skin).surface;
  else{
   mat.bond=kind==4?2.f:6.f;
   mat.hardness=kind==4?1.f:3.f;
  }
  recipe[n-1]=skin;fromDensity(n-1);
 }
}
