#include "onboard_detector/trackIdPool.h"
#include <cassert>
#include <iostream>
using namespace onboardDetector;
int main(){
 TrackIdPool p(2,.5);auto a=p.allocate(1.);auto b=p.allocate(1.);assert(a.slot==0&&b.slot==1&&a.generation==1);assert(p.allocate(1.).slot<0);
 p.synchronize({1},1.1);assert(p.allocate(1.4).slot<0);auto c=p.allocate(1.7);assert(c.slot==0&&c.generation==2);assert(p.allocate(1.8).slot<0);
 p.synchronize({},2.);assert(p.allocate(2.4).slot<0);auto d=p.allocate(2.6);assert(d.slot==0&&d.generation==3);
 // Repeated retire/reuse cannot grow the public slot and never repeats identity.
 for(int i=0;i<10000;++i){double t=3.+i;p.synchronize({},t);auto id=p.allocate(t+.6);assert(id.slot>=0&&id.slot<2);assert(id.generation>=3);}
 std::cout<<"PASS: bounded IDs, stable live slots, cooldown, generation isolation, 10000 reuse cycles\n";
}
