#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
#include <limits>
namespace onboardDetector {
inline int nearestSemanticIndex(const std::vector<double>& stamps,double depth,
                                 double past=.15,double future=.05) {
    int best=-1;double error=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<stamps.size();++i) {
        const double age=depth-stamps[i];
        if(!std::isfinite(age)||age>past+1e-9||age<-future-1e-9)continue;
        if(std::abs(age)<error){error=std::abs(age);best=static_cast<int>(i);}
    }
    return best;
}

// Only pairs with genuine person-foreground evidence enter this bounded route.
// A predicted centre may overshoot at reversal; the last real centre is a second
// anchor, never an unbounded nearest-neighbour or a substitute for observation.
inline std::optional<double> personAssociationScore(
    const Eigen::Vector2d& current,const Eigen::Vector2d& predicted,
    const Eigen::Vector2d& lastReal,double age,double retention,
    double z,double height,double previousZ,double previousHeight) {
    if(!current.allFinite()||!predicted.allFinite()||!lastReal.allFinite()||
       !std::isfinite(age)||age<0||age>retention||height<=0||previousHeight<=0)return {};
    const double overlap=std::max(0.,std::min(z+height/2,previousZ+previousHeight/2)-std::max(z-height/2,previousZ-previousHeight/2));
    const double vertical=overlap/std::min(height,previousHeight);
    if(!std::isfinite(vertical)||vertical<.10)return {};
    const double gate=std::clamp(.30+1.5*age,.45,.85);
    const double anchorGate=std::clamp(.25+1.8*age,.40,.85);
    const double dp=(current-predicted).norm(),da=(current-lastReal).norm();
    if(dp>gate&&da>anchorGate)return {};
    return 2.+.45*std::exp(-dp*dp/(gate*gate))+.35*std::exp(-da*da/(anchorGate*anchorGate))+.15*vertical;
}
inline bool canResumeRecentIdentity(double lastMotion,double now,double retention,
                                     bool semantic,bool realMotion) {
    return semantic&&realMotion&&std::isfinite(now)&&std::isfinite(lastMotion)&&
           lastMotion>=0&&now>=lastMotion&&now-lastMotion<=retention;
}
}
