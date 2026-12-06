#include "onboard_detector/personAssociation.h"
#include <stdexcept>
#include <iostream>
using namespace onboardDetector;
void check(bool b){if(!b)throw std::runtime_error("person association invariant failed");}
int main(){
 // The newest semantic frame can be too far in the future for delayed depth.
 check(nearestSemanticIndex({1.,1.1,1.2,1.3},1.105)==1);
 check(nearestSemanticIndex({1.3},1.105)==-1);
 check(nearestSemanticIndex({.8},1.105)==-1);
 check(nearestSemanticIndex({},1.105)==-1);
 // Same torso can be observed at a different visible height; original 3D
 // centre gating could drop this otherwise spatially consistent observation.
 check(personAssociationScore({0,0},{.05,0},{0,0},.1,.8,1.2,.6,.65,1.5).has_value());
 // Reversal: constant-velocity prediction overshoots but real anchor remains close.
 check(personAssociationScore({-.2,0},{.8,0},{0,0},.2,.8,1.,1.5,1.,1.5).has_value());
 check(!personAssociationScore({2,0},{0,0},{0,0},.2,.8,1.,1.5,1.,1.5));
 check(!personAssociationScore({0,0},{0,0},{0,0},.81,.8,1.,1.5,1.,1.5));
 check(!personAssociationScore({0,0},{0,0},{0,0},.1,.8,3.,.3,.5,.3));
 // Distinct people at different locations must prefer their own anchors.
 auto own=personAssociationScore({.05,0},{0,0},{0,0},.1,.8,1.,1.5,1.,1.5);
 auto other=personAssociationScore({.05,0},{.7,0},{.7,0},.1,.8,1.,1.5,1.,1.5);
 check(own.has_value()&&!other.has_value());
 check(!canResumeRecentIdentity(-1,3,.8,true,true));
 check(!canResumeRecentIdentity(2,3,.8,true,true));
 check(!canResumeRecentIdentity(2.5,3,.8,false,true));
 check(!canResumeRecentIdentity(2.5,3,.8,true,false));
 check(canResumeRecentIdentity(2.5,3,.8,true,true));
 std::cout<<"PASS bounded reversal/partial visibility, distant/expired separation, no semantic-only startup\n";
}
