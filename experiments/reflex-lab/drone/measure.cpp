// Drone lab, all numbers shown on the page. 100 gust runs (arm 30 s, gust at 40 s, end 70 s), 100 calm runs (120 s after arming),
// 100 slow-storm runs (3 m/s per second). Hashed seeds. Usage: ./measure
#include "src/demo_core.hpp"
#include <cstdio>
#include <vector>
#include <algorithm>
static DroneDemo D;
static double med(std::vector<double> a){ if(a.empty())return -1; std::sort(a.begin(),a.end()); return a[a.size()/2]; }
struct R { int intact=0, byReflex=0, early=0, lost=0, zone=0, hard=0, reflex=0; std::vector<double> delay, ivz, ivh, landvz; };
static R run(bool sr, double ramp){ R o; const int ST=2000, END=3500;
 for(int r=0;r<100;r++){ D.init(sr,1000+r); double U=19+5*D.d.rnd();
  for(int t=0;t<END && !D.d.ground;t++){ if(t==ST){D.storm(U); D.d.ramp=ramp;} D.tick(); }
  const bool down=D.d.contact, hard=down&&!D.lost&&D.hard_touch(), ok=down&&!D.lost&&!hard;
  if(ok){o.intact++; o.landvz.push_back(D.d.touch_vz);} if(D.lost){ if(D.out_zone)o.zone++; else o.lost++; if(down){o.ivz.push_back(D.d.touch_vz); o.ivh.push_back(D.d.touch_vh);} } if(hard)o.hard++;
  if(D.reflex_tick>=ST){o.reflex++; o.delay.push_back((D.reflex_tick-ST)*.02); if(ok)o.byReflex++;} else if(D.reflex_tick>=0)o.early++; }
 return o; }
int main(){ for(int w=0;w<2;w++){ R o=run(w,50);
  printf("{\"srnet\":%d,\"intact\":%d,\"byReflex\":%d,\"falseBeforeGust\":%d,\"lossOfControl\":%d,\"leftZone\":%d,\"hard\":%d,\"reflexAfterGust\":%d,\"medianDelay\":%.2f,\"lostImpactVz\":%.1f,\"lostImpactVh\":%.1f,\"landVzMedian\":%.2f,\"landVzMax\":%.2f}\n",
   w,o.intact,o.byReflex,o.early,o.lost,o.zone,o.hard,o.reflex,med(o.delay),med(o.ivz),med(o.ivh),med(o.landvz),o.landvz.empty()?-1:*std::max_element(o.landvz.begin(),o.landvz.end())); }
 R s=run(true,3); R p=run(false,3);
 printf("{\"slowStorm\":1,\"srnetReflex\":%d,\"medianDelay\":%.2f,\"srnetIntact\":%d,\"pilotIntact\":%d}\n",s.reflex,med(s.delay),s.intact,p.intact);
 int fl=0; for(int r=0;r<100;r++){ D.init(true,90000+r); for(int t=0;t<D.warmup+6000;t++)D.tick(); if(D.reflex_tick>=0)fl++; }
 printf("{\"falseLandings120sCalm\":%d}\n",fl); }
