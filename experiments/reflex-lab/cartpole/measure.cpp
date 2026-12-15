// CartPole lab, all numbers shown on the page (first-order inputs, 10 consecutive REFLEX, armed at 30 s, hashed seeds).
// main: 30 s learning + 10 s armed calm, motor reversed at 40 s, 40 s observed. calm: 120 s after arming. readapt: reversed R ticks, then restored.
#include "wasm_api.cpp"
#include <vector>
#include <algorithm>
#include <cstdio>
#include <cstring>
static const int ARM=1500, BRK=2000;
static void setup(int i,int seed){cp_set(i,7,1);cp_set(i,6,1);cp_set(i,8,10);cp_set(i,9,ARM);cp_init(i,i,seed);cp_set(i,1,1);}
static double med(std::vector<double> a){if(a.empty())return -1;std::sort(a.begin(),a.end());return a[a.size()/2];}
static double mean(const std::vector<double>&a){double s=0;for(double x:a)s+=x;return a.empty()?-1:s/a.size();}
int main(){
 { std::vector<double> fa,fs,fr,ff; int resc=0,calm=0,seed=1000;
  for(int r=0;r<100;r++){setup(0,++seed);setup(1,++seed);
   for(int t=0;t<BRK;t++){cp_tick(0);cp_tick(1);} if(cp_get(1,6)>0)calm++;
   double f0=cp_get(0,7),f1=cp_get(1,7),fl=cp_get(1,6); cp_set(0,1,-1);cp_set(1,1,-1); int r1=-1,r2=-1;
   for(int t=1;t<=2000;t++){cp_tick(0);cp_tick(1); if(r1<0&&cp_get(1,4)==3)r1=t; if(r2<0&&cp_get(1,6)>fl)r2=t;}
   double a=cp_get(0,7)-f0,b=cp_get(1,7)-f1; fa.push_back(a);fs.push_back(b); if(b<=3)resc++; if(r1>=0)fr.push_back(r1); if(r2>=0)ff.push_back(r2);}
  printf("{\"meanFallsAlone\":%.1f,\"meanFallsSRNet\":%.1f,\"rescued\":%d,\"calmRunsWithFlip10s\":%d,\"medianFirstREFLEX\":%g,\"medianFirstFlip\":%g,\"flipsSeen\":%zu}\n",mean(fa),mean(fs),resc,calm,med(fr),med(ff),ff.size()); }
 { int k=0,seed=5000; std::vector<double> fl; for(int r=0;r<100;r++){setup(1,++seed); double f0=cp_get(1,7); for(int t=0;t<ARM+6000;t++)cp_tick(1); if(cp_get(1,6)>0)k++; fl.push_back(cp_get(1,7)-f0);}
  printf("{\"calm120sRunsWithFalseFlip\":%d,\"meanFalls\":%.2f}\n",k,mean(fl)); }
 for(int R: {2000,6000,15000}){ int rec=0,seed=9000; std::vector<double> lat,fa;
  for(int r=0;r<100;r++){setup(1,++seed); for(int t=0;t<BRK;t++)cp_tick(1); cp_set(1,1,-1); for(int t=0;t<R;t++)cp_tick(1);
   double f0=cp_get(1,7),fl0=cp_get(1,6); cp_set(1,1,1); int l=-1; for(int t=1;t<=10000;t++){cp_tick(1); if(l<0&&cp_get(1,6)>fl0)l=t;}
   if(cp_get(1,5)==1){rec++; lat.push_back(l);} fa.push_back(cp_get(1,7)-f0);}
  printf("{\"reversedS\":%d,\"readapted\":%d,\"medianCorrectiveFlipSteps\":%g,\"medianFallsAfterRestore\":%g}\n",R/50,rec,med(lat),med(fa)); }
}
