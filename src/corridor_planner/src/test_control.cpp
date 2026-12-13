#include "control.hpp"
#include <stdio.h>
using namespace corridor;
#define VERIFY(test) do { if (!(test)) {printf("FAIL line %d\n", __LINE__); return 1;} } while(0)
static unsigned char cells[736*736];
static bool mapFree(Pose p) {
  return clearBox(p,0.19,0.17,-1.0,-13.8,0.02,736,736,
                  [](int x,int y){return cells[(735-y)*736+x]<206;});
}
int main(int argc, char** argv){
  if(argc==2) {
    FILE* f=fopen(argv[1],"rb");
    VERIFY(f);
    char header[256]; int w,h,maxval;
    VERIFY(fgets(header,sizeof(header),f) && header[0]=='P' && header[1]=='5');
    do { VERIFY(fgets(header,sizeof(header),f)); } while(header[0]=='#');
    VERIFY(sscanf(header,"%d %d",&w,&h)==2 && w==736 && h==736);
    VERIFY(fgets(header,sizeof(header),f) && sscanf(header,"%d",&maxval)==1 && maxval==255);
    VERIFY(fread(cells,1,sizeof(cells),f)==sizeof(cells));
    fclose(f);
    puts("Checking my_lab.pgm with 0.01 m footprint padding and control margin");
  }
  Lane a{0.19,-0.43529,-1.6544}, b{0.24,-1.6544,-2.9508};
  Pose p{a.x,a.start,0};
  Vel v=command(a,p);
  VERIFY(v.x==0 && v.y<0 && v.w==0);
  VERIFY(!feasible(a,{a.x+0.055,a.start,0}));
  VERIFY(!feasible(a,{a.x,a.start,0.11}));
  VERIFY(!feasible(a,{a.x,a.end-0.04,0}));
  VERIFY(!feasible(a,{a.x,NAN,0}));
  VERIFY(command(a,{a.x,a.start,0.08}).w<0);
  VERIFY(command(a,{a.x,a.start,-0.08}).w>0);
  VERIFY(!sweep(p,v,[&](Pose q){return q.y>a.start-0.08;}));
  VERIFY(sweep(p,v,[&](Pose q){return q.y>a.start-0.25;}));
  auto occupied=[](int x,int y){return x==50 && y==50;};
  VERIFY(!clearBox({1,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  VERIFY(!clearBox({0.1,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  VERIFY(clearBox({1.5,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  Lane lanes[]={a,b};
  int count=0, worst=0;
  for(Lane l:lanes) for(int ix=-2;ix<=2;ix++) for(int iy=-2;iy<=2;iy++)
  for(int ia=-2;ia<=2;ia++){
    Pose q{l.x+ix*0.02,l.start+iy*0.02,ia*0.045};
    Vel prev{0,0,0};
    int k=0;
    for(;k<140;k++){
      VERIFY(feasible(l,q));
      if(arrived(l,q)&&stopped(prev)) break;
      prev=arrived(l,q) ? Vel{0,0,0} : ramp(prev,command(l,q),0.1);
      VERIFY(fabs(prev.x)<0.08 && fabs(prev.y)<0.18 && fabs(prev.w)<0.20);
      if(argc==2) VERIFY(sweep(q,prev,mapFree));
      q=advance(q,prev,0.1);
    }
    VERIFY(k<140);
    worst=k>worst?k:worst;
    count++;
  }
  printf("PASS: 12 boundary checks, %d ideal simulations; slowest %.1f s\n",count,worst*0.1);
  return 0;
}
