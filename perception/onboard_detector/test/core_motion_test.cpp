#include "onboard_detector/coreMotion.h"
#include <iostream>
#include <stdexcept>
using namespace onboardDetector;
static void check(bool b,const char* m){if(!b) throw std::runtime_error(m);}
static std::vector<Eigen::Vector3d> cloud(double center,double armExtent) {
    std::vector<Eigen::Vector3d> p;
    for(int z=0;z<30;++z) for(int x=-5;x<=5;++x)
        p.emplace_back(center+x*.02,2.,z*.055);
    // Two visible swinging arms: enough points to influence 5/95% outer bounds.
    for(int k=0;k<90;++k){p.emplace_back(center-armExtent,2.,.7+(k%10)*.025);p.emplace_back(center+armExtent,2.,.7+(k%10)*.025);}
    return p;
}
static double quantile(const std::vector<Eigen::Vector3d>& p,double q){std::vector<double>x;for(auto& v:p)x.push_back(v.x());std::sort(x.begin(),x.end());return x[size_t(q*(x.size()-1))];}
static void scenario(const char* name,double speed,bool expanding,bool oscillating,bool expectCore,bool expectOld){
    std::vector<CoreMotionSample>s;std::vector<double> low,high;
    for(int k=0;k<9;++k){double t=.1*k;auto p=cloud(speed*t+(oscillating?.02*std::sin(2*3.141592653589793*t/.4):0.),.25+(expanding?.55*t:.08*std::sin(t*8)));
        s.push_back({t,coreCenterXY(p,{0,0}),true});low.push_back(quantile(p,.05));high.push_back(quantile(p,.95));}
    double l=0,h=0,d=0;for(int k=0;k<9;++k){double t=.1*k-.4;l+=t*low[k];h+=t*high[k];d+=t*t;}
    l/=d;h/=d;double old=(l*h>0)?std::min(std::abs(l),std::abs(h)):0.;
    bool legacy=old*.8>=.05 && old>=.1 && speed>=.1;
    auto evidence=fitCoreMotion(s);bool core=evidence.accepted({speed,0},.1);
    check(legacy==expectOld,"unexpected legacy result");check(core==expectCore,"unexpected core result");
    std::cout<<name<<",legacy="<<legacy<<",core="<<core<<",speed="<<evidence.velocity.norm()<<",rms="<<evidence.residual<<"\n";
}
int main(){
    scenario("rigid_translation",.3,false,false,true,true);
    scenario("walking_with_shape_change",.3,true,false,true,false);
    scenario("stationary_arm_swing",0,true,false,false,false);
    scenario("stationary_core_jitter",0,true,true,false,false);
    std::vector<CoreMotionSample> s;for(int k=0;k<9;++k)s.push_back({k*.1,{.3*k*.1,0},true});
    check(!fitCoreMotion(s).accepted({-.3,0},.1),"opposite KF must reject");
    for(auto& p:s)p.observed=false;
    check(!fitCoreMotion(s).valid,"coast must not supply evidence");
    s={{0,{0,0},true},{0,{1,0},true},{0,{2,0},true},{0,{3,0},true},{0,{4,0},true}};
    check(!fitCoreMotion(s).valid,"duplicate timestamps must reject");
    s.clear();for(int k=0;k<9;++k)s.push_back({k*.1,{(k%2)*.25,0},true});
    check(!fitCoreMotion(s).accepted({.3,0},.1),"alternating centre jumps must reject");
    std::cout<<"PASS core motion regression\n";
}
