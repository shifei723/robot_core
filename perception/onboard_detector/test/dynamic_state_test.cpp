#include "onboard_detector/dynamicState.h"
#include <stdexcept>
#include <iostream>
using namespace onboardDetector;
void check(bool b,const char* s){if(!b)throw std::runtime_error(s);}
int main(){
 DynamicStateConfig c;c.validate();DynamicState d;
 check(!d.update(1,true,false,true,false,true,c),"missing semantic must not start");
 check(d.update(1.1,true,true,true,false,true,c),"confirmed start");
 for(double t:{1.2,1.3,1.4,1.5})check(d.update(t,true,false,true,false,false,c)&&d.semantic_grace,"grace continuity");
 check(d.update(1.55,true,true,true,false,false,c),"semantic reacquisition needs no startup");
 // Sustained stationary observations retire even while semantic detections persist.
 for(double t:{1.6,1.8,2.0})check(d.update(t,true,true,false,true,false,c),"stop confirmation too early");
 check(!d.update(2.21,true,true,false,true,false,c),"stationary not retired");
 check(!d.update(2.3,true,true,false,true,true,c),"stale startup hits restarted stationary target");
 DynamicState lost;check(lost.update(3,true,true,true,false,true,c),"start");
 check(!lost.update(3.51,true,false,true,false,false,c),"semantic loss unbounded");
 DynamicState ambiguous;ambiguous.update(4,true,true,true,false,true,c);
 check(!ambiguous.update(4.61,true,true,false,false,false,c),"no motion evidence held forever");
 DynamicState irregular;irregular.update(5,true,true,true,false,true,c);
 check(irregular.update(5.49,true,false,true,false,false,c),"time-based grace");
 check(!irregular.update(5.51,true,false,true,false,false,c),"grace depends on frame count");
 check(!irregular.update(2,true,false,true,false,false,c),"clock reset retained active state");
 DynamicState newId;check(!newId.update(8,true,false,true,false,false,c),"state leaked across ID");
 DynamicState swing;for(int k=0;k<30;++k)check(!swing.update(10+k*.1,true,true,false,true,false,c),"stationary arm swing starts dynamic");
 std::cout<<"PASS semantic gap, recovery, stationary confirmation, timeout, irregular timing and ID isolation\n";
}
